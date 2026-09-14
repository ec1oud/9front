#include <u.h>
#include <libc.h>
#include <draw.h>
#include <memdraw.h>
#include <memlayer.h>

typedef struct Seg	Seg;
typedef struct Fill	Fill;

struct Seg
{
	Point	p0;
	Point	p1;
	long	num;
	long	den;
	long	dz;
	long	dzrem;
	long	z;
	long	zerr;
	long	d;
};

/*
 * Clear to leave out a stage, so that what it costs can be measured on
 * one binary: _memnoemit stops the cells being accumulated at all,
 * _memnodraw accumulates them but does not draw.  The same idea as
 * _memfastblend, and how the three-way split of what antialiasing
 * costs was arrived at.
 */
int	_memnoemit;
int	_memnodraw;

struct Fill
{
	Memimage	*dst;
	Memimage	*src;
	Point		sp;
	int		op;
	int		iy;		/* row the current span is on */

	/* the rest is antialiasing only */
	Memimage	*cim;		/* GREY8 coverage, nband rows of it */
	int		nband;		/* rows it holds */
	int		bandy;		/* which row cim's first row is */
	int		bandn;		/* rows of it in use */
	int		bandlox, bandhix;	/* their union, in cim's x */
	long		*cell;		/* w+2: an edge reaches one past */
	int		x0;		/* cell[0] is the pixel at dst x0 */
	int		w;
	int		wind;		/* the fill rule */
	int		cy;		/* row the cells are accumulating */
	int		lox;		/* dirty range within them */
	int		hix;
	int		fixshift;
	long		xlo;		/* their left edge, in fixed point */
	long		xw;		/* and their width */
};

static	void	zsort(Seg**, Seg**);
static	int	ycompare(void*, void*);
static	int	xcompare(void*, void*);
static	int	zcompare(void*, void*);
static	void	xscan(Fill*, Seg**, Seg*, int, int, int, int);
static	void	yscan(Memimage*, Seg**, Seg*, int, int, Memimage*, Point, int, int);
static	void	cellscan(Fill*, Seg**, Seg*, int, int);
static	void	bandflush(Fill*);

static void
fillemit(Fill *f, long left, long right)
{
	Rectangle r;
	Point p;

	r.min.x = left;
	r.min.y = f->iy;
	r.max.x = right;
	r.max.y = f->iy+1;
	p = f->sp;
	p.x += left;
	p.y += f->iy;
	memdraw(f->dst, r, f->src, p, memopaque, p, f->op);
}

static void
fillpoint(Memimage *dst, int x, int y, Memimage *src, Point p, int op)
{
	Rectangle r;

	r.min.x = x;
	r.min.y = y;
	r.max.x = x+1;
	r.max.y = y+1;
	p.x += x;
	p.y += y;
	memdraw(dst, r, src, p, memopaque, p, op);
}

void
memfillpoly(Memimage *dst, Point *vert, int nvert, int w, Memimage *src, Point sp, int aa, int op)
{
	Point *v, s;
	int i;

	if(aa && nvert > 0){
		/*
		 * The engine is happier at the fixed point a line uses:
		 * at memfillpoly's own the coverage of an edge pixel could
		 * only come out 0, a half or 1.
		 */
		v = malloc(nvert*sizeof(Point));
		if(v != nil){
			for(i = 0; i < nvert; i++)
				v[i] = mulpt(vert[i], ICOSSCALE);
			s = mulpt(sp, ICOSSCALE);
			i = _memfillpolyaa(dst, v, &nvert, 1, w, src, s, 10, op);
			free(v);
			if(i)
				return;
		}
	}
	_memfillpolysc(dst, vert, nvert, w, src, sp, 0, 0, op);
}

void
_memfillpolysc(Memimage *dst, Point *vert, int nvert, int w, Memimage *src, Point sp, int detail, int fixshift, int op)
{
	Seg **seg, *segtab;
	Point p0;
	Fill f;
	int i;

	if(nvert <= 0)
		return;

	seg = malloc((nvert+2)*sizeof(Seg*));
	if(seg == nil)
		return;
	segtab = malloc((nvert+1)*sizeof(Seg));
	if(segtab == nil) {
		free(seg);
		return;
	}

	sp.x = (sp.x - vert[0].x) >> fixshift;
	sp.y = (sp.y - vert[0].y) >> fixshift;
	p0 = vert[nvert-1];
	if(!fixshift) {
		p0.x <<= 1;
		p0.y <<= 1;
	}
	for(i = 0; i < nvert; i++) {
		segtab[i].p0 = p0;
		p0 = vert[i];
		if(!fixshift) {
			p0.x <<= 1;
			p0.y <<= 1;
		}
		segtab[i].p1 = p0;
		segtab[i].d = 1;
	}
	if(!fixshift)
		fixshift = 1;

	f.dst = dst;
	f.src = src;
	f.sp = sp;
	f.op = op;
	f.iy = 0;
	xscan(&f, seg, segtab, nvert, w, detail, fixshift);
	if(detail)
		yscan(dst, seg, segtab, nvert, w, src, sp, fixshift, op);

	free(seg);
	free(segtab);
}

/*
 * Floor division and the matching non-negative remainder, done in
 * vlong: num<<fixshift does not fit in a long once the polygon is
 * more than a couple of thousand pixels tall.
 */
static long
fdivmod(vlong num, long den, long *rem)		/* den > 0 */
{
	vlong q;

	q = num/den;
	*rem = (long)(num - q*den);
	if(*rem < 0){
		q--;
		*rem += den;
	}
	return (long)q;
}

static long
smuldivmod(long x, long y, long z, long *mod)
{
	vlong vx;

	if(x == 0 || y == 0){
		*mod = 0;
		return 0;
	}
	vx = x;
	vx *= y;
	*mod = vx % z;
	if(*mod < 0)
		*mod += z;	/* z is always >0 */
	if((vx < 0) == (z < 0))
		return vx/z;
	return -((-vx)/z);
}

/*
 * How many more rows can reuse the active edge list exactly as it
 * stands: nothing in it expires, nothing new starts, and no two of
 * them cross.  Only then does it have to be rebuilt and re-sorted.
 *
 * Antialiasing scans sixteen sub-rows to the pixel row, and on any
 * shape bigger than a few pixels none of those three things happens
 * within a row, so all but the first of the sixteen can skip the
 * bookkeeping and just step.
 *
 * The step adds dz and carries at most one more, so an edge can gain
 * on the one after it by dz-dz'+1 a row; that is the bound used here,
 * and two straight edges in order at both ends of a run are in order
 * throughout it.
 */
static long
coherent(Seg **seg, Seg **ep, Seg **next, long y, long maxy, int fixshift)
{
	Seg **p;
	long n, k, step;

	step = 1 << fixshift;
	n = (maxy - y)/step;
	for(p = seg; p < ep; p++){
		k = (p[0]->p1.y - y)/step;	/* until it expires */
		if(k < n)
			n = k;
	}
	if(*next != nil){
		k = (next[0]->p0.y - y)/step;	/* until the next one starts */
		if(k < n)
			n = k;
	}
	for(p = seg; p+1 < ep; p++){
		k = p[0]->dz - p[1]->dz + 1;
		if(k <= 0)
			continue;		/* it can never catch up */
		k = (p[1]->z - p[0]->z)/k;
		if(k < n)
			n = k;
	}
	return n > 0? n: 0;
}

static void
xscan(Fill *f, Seg **seg, Seg *segtab, int nseg, int wind, int detail, int fixshift)
{
	long y, maxy, x, x2, xerr, xden, onehalf;
	Seg **ep, **next, **p, **q, *s;
	long n, i, iy, cnt, ix, ix2, minx, maxx, run;
	Rectangle clipr;
	Point pt;

	clipr = f->dst->clipr;

	for(i=0, s=segtab, p=seg; i<nseg; i++, s++) {
		*p = s;
		if(s->p0.y == s->p1.y)
			continue;
		if(s->p0.y > s->p1.y) {
			pt = s->p0;
			s->p0 = s->p1;
			s->p1 = pt;
			s->d = -s->d;
		}
		s->num = s->p1.x - s->p0.x;
		s->den = s->p1.y - s->p0.y;
		s->dz = fdivmod((vlong)s->num << fixshift, s->den, &s->dzrem);
		p++;
	}
	n = p-seg;
	if(n == 0)
		return;
	*p = 0;
	qsort(seg, n, sizeof(Seg*), ycompare);

	onehalf = 0;
	if(fixshift)
		onehalf = 1 << (fixshift-1);

	minx = clipr.min.x;
	maxx = clipr.max.x;

	y = seg[0]->p0.y;
	if(y < (clipr.min.y << fixshift))
		y = clipr.min.y << fixshift;
	iy = (y + onehalf) >> fixshift;
	y = (iy << fixshift) + onehalf;
	maxy = clipr.max.y << fixshift;

	ep = next = seg;
	run = 0;

	while(y<maxy) {
		if(run > 0) {
			/* nothing can have changed: step and go */
			run--;
			for(p = seg; p < ep; p++) {
				s = *p;
				s->z += s->dz;
				s->zerr += s->dzrem;
				if(s->zerr >= s->den) {
					s->z++;
					s->zerr -= s->den;
				}
			}
			goto emit;
		}
		for(q = p = seg; p < ep; p++) {
			s = *p;
			if(s->p1.y < y)
				continue;
			s->z += s->dz;
			s->zerr += s->dzrem;
			if(s->zerr >= s->den) {
				s->z++;
				s->zerr -= s->den;
				if(s->zerr < 0 || s->zerr >= s->den)
					print("bad ratzerr1: %ld den %ld dzrem %ld\n", s->zerr, s->den, s->dzrem);
			}
			*q++ = s;
		}

		for(p = next; *p; p++) {
			s = *p;
			if(s->p0.y >= y)
				break;
			if(s->p1.y < y)
				continue;
			s->z = s->p0.x;
			s->z += smuldivmod(y - s->p0.y, s->num, s->den, &s->zerr);
			if(s->zerr < 0 || s->zerr >= s->den)
				print("bad ratzerr2: %ld den %ld ratdzrem %ld\n", s->zerr, s->den, s->dzrem);
			*q++ = s;
		}
		ep = q;
		next = p;

		if(ep == seg) {
			if(*next == 0)
				break;
			iy = (next[0]->p0.y + onehalf) >> fixshift;
			y = (iy << fixshift) + onehalf;
			continue;
		}

		zsort(seg, ep);
		run = coherent(seg, ep, next, y, maxy, fixshift);

	emit:
		for(p = seg; p < ep; p++) {
			cnt = 0;
			x = p[0]->z;
			xerr = p[0]->zerr;
			xden = p[0]->den;
			ix = (x + onehalf) >> fixshift;
			if(ix >= maxx)
				break;
			if(ix < minx)
				ix = minx;
			cnt += p[0]->d;
			p++;
			for(;;) {
				if(p == ep) {
					print("xscan: fill to infinity");
					return;
				}
				cnt += p[0]->d;
				if((cnt&wind) == 0)
					break;
				p++;
			}
			x2 = p[0]->z;
			ix2 = (x2 + onehalf) >> fixshift;
			if(ix2 <= minx)
				continue;
			if(ix2 > maxx)
				ix2 = maxx;
			if(ix == ix2 && detail) {
				if(xerr*p[0]->den + p[0]->zerr*xden > p[0]->den*xden)
					x++;
				ix = (x + x2) >> (fixshift+1);
				ix2 = ix+1;
			}
			f->iy = iy;
			fillemit(f, ix, ix2);
		}
		y += (1<<fixshift);
		iy++;
	}
}

static void
yscan(Memimage *dst, Seg **seg, Seg *segtab, int nseg, int wind, Memimage *src, Point sp, int fixshift, int op)
{
	long x, maxx, y, y2, yerr, yden, onehalf;
	Seg **ep, **next, **p, **q, *s;
	int n, i, ix, cnt, iy, iy2, miny, maxy;
	Point pt;

	for(i=0, s=segtab, p=seg; i<nseg; i++, s++) {
		*p = s;
		if(s->p0.x == s->p1.x)
			continue;
		if(s->p0.x > s->p1.x) {
			pt = s->p0;
			s->p0 = s->p1;
			s->p1 = pt;
			s->d = -s->d;
		}
		s->num = s->p1.y - s->p0.y;
		s->den = s->p1.x - s->p0.x;
		s->dz = fdivmod((vlong)s->num << fixshift, s->den, &s->dzrem);
		p++;
	}
	n = p-seg;
	if(n == 0)
		return;
	*p = 0;
	qsort(seg, n, sizeof(Seg*), xcompare);

	onehalf = 0;
	if(fixshift)
		onehalf = 1 << (fixshift-1);

	miny = dst->clipr.min.y;
	maxy = dst->clipr.max.y;

	x = seg[0]->p0.x;
	if(x < (dst->clipr.min.x << fixshift))
		x = dst->clipr.min.x << fixshift;
	ix = (x + onehalf) >> fixshift;
	x = (ix << fixshift) + onehalf;
	maxx = dst->clipr.max.x << fixshift;

	ep = next = seg;

	while(x<maxx) {
		for(q = p = seg; p < ep; p++) {
			s = *p;
			if(s->p1.x < x)
				continue;
			s->z += s->dz;
			s->zerr += s->dzrem;
			if(s->zerr >= s->den) {
				s->z++;
				s->zerr -= s->den;
				if(s->zerr < 0 || s->zerr >= s->den)
					print("bad ratzerr1: %ld den %ld ratdzrem %ld\n", s->zerr, s->den, s->dzrem);
			}
			*q++ = s;
		}

		for(p = next; *p; p++) {
			s = *p;
			if(s->p0.x >= x)
				break;
			if(s->p1.x < x)
				continue;
			s->z = s->p0.y;
			s->z += smuldivmod(x - s->p0.x, s->num, s->den, &s->zerr);
			if(s->zerr < 0 || s->zerr >= s->den)
				print("bad ratzerr2: %ld den %ld ratdzrem %ld\n", s->zerr, s->den, s->dzrem);
			*q++ = s;
		}
		ep = q;
		next = p;

		if(ep == seg) {
			if(*next == 0)
				break;
			ix = (next[0]->p0.x + onehalf) >> fixshift;
			x = (ix << fixshift) + onehalf;
			continue;
		}

		zsort(seg, ep);

		for(p = seg; p < ep; p++) {
			cnt = 0;
			y = p[0]->z;
			yerr = p[0]->zerr;
			yden = p[0]->den;
			iy = (y + onehalf) >> fixshift;
			if(iy >= maxy)
				break;
			if(iy < miny)
				iy = miny;
			cnt += p[0]->d;
			p++;
			for(;;) {
				if(p == ep) {
					print("yscan: fill to infinity");
					return;
				}
				cnt += p[0]->d;
				if((cnt&wind) == 0)
					break;
				p++;
			}
			y2 = p[0]->z;
			iy2 = (y2 + onehalf) >> fixshift;
			if(iy2 <= miny)
				continue;
			if(iy2 > maxy)
				iy2 = maxy;
			if(iy == iy2) {
				if(yerr*p[0]->den + p[0]->zerr*yden > p[0]->den*yden)
					y++;
				iy = (y + y2) >> (fixshift+1);
				fillpoint(dst, ix, iy, src, sp, op);
			}
		}
		x += (1<<fixshift);
		ix++;
	}
}

static void
zsort(Seg **seg, Seg **ep)
{
	int done;
	Seg **q, **p, *s;

	if(ep-seg < 20) {
		/* bubble sort by z - they should be almost sorted already */
		q = ep;
		do {
			done = 1;
			q--;
			for(p = seg; p < q; p++) {
				if(p[0]->z > p[1]->z) {
					s = p[0];
					p[0] = p[1];
					p[1] = s;
					done = 0;
				}
			}
		} while(!done);
	} else {
		q = ep-1;
		for(p = seg; p < q; p++) {
			if(p[0]->z > p[1]->z) {
				qsort(seg, ep-seg, sizeof(Seg*), zcompare);
				break;
			}
		}
	}
}

static int
ycompare(void *a, void *b)
{
	Seg **s0, **s1;
	long y0, y1;

	s0 = a;
	s1 = b;
	y0 = (*s0)->p0.y;
	y1 = (*s1)->p0.y;

	if(y0 < y1)
		return -1;
	if(y0 == y1)
		return 0;
	return 1;
}

static int
xcompare(void *a, void *b)
{
	Seg **s0, **s1;
	long x0, x1;

	s0 = a;
	s1 = b;
	x0 = (*s0)->p0.x;
	x1 = (*s1)->p0.x;

	if(x0 < x1)
		return -1;
	if(x0 == x1)
		return 0;
	return 1;
}

static int
zcompare(void *a, void *b)
{
	Seg **s0, **s1;
	long z0, z1;

	s0 = a;
	s1 = b;
	z0 = (*s0)->z;
	z1 = (*s1)->z;

	if(z0 < z1)
		return -1;
	if(z0 == z1)
		return 0;
	return 1;
}

/*
 * Draw the rows gathered in cim, in one call.  A draw costs about a
 * microsecond and a half of setting up whatever its size -- clipping,
 * the source colour, choosing a sub-drawing routine -- and for the
 * twenty-odd pixels in one row of a stroke that is most of the work.
 * A shape's rows are contiguous and do not overlap each other, so
 * gathering them changes nothing about what is drawn.
 */
static void
bandflush(Fill *f)
{
	Rectangle r;
	Point p;

	if(_memnodraw){
		f->bandn = 0;
		return;
	}
	if(f->bandn > 0 && f->bandlox < f->bandhix){
		r.min.x = f->x0 + f->bandlox;
		r.min.y = f->bandy;
		r.max.x = f->x0 + f->bandhix;
		r.max.y = f->bandy + f->bandn;
		p = f->sp;
		p.x += r.min.x;
		p.y += r.min.y;
		memdraw(f->dst, r, f->src, p, f->cim, Pt(f->bandlox, 0),
			f->op);
	}
	f->bandn = 0;
}

/*
 * Antialiasing, by accumulating cells.  Each edge deposits into every
 * pixel of every row it crosses the exact signed area it cuts off
 * there, and the signed height it carries past it; a running sum along
 * the row then hands each pixel its winding number and its fractional
 * coverage in the same number.  One pass over the edges, exact
 * coverage, and no supersampling.
 *
 * Within one pixel row an edge is a straight segment, so the area it
 * cuts off a pixel is a trapezoid, which is the mean of its two x
 * positions measured against the pixel's right edge.  Depositing
 * d*(2*one - fx) at that pixel and d*fx at the next -- d being the
 * height crossed and fx the sum of the two x fractions -- makes the
 * running sum come out as the area inside the pixel and the whole
 * height beyond it.  So a wholly covered pixel accumulates
 * Full = 2*one*one, and both fill rules read straight off the sum:
 * nonzero takes its absolute value, alternate folds it about Full.
 *
 * A row of coverage becomes a GREY8 mask and is drawn through in one
 * memdraw, as the supersampling scanner's did, so there is still no
 * compositing code here.
 */

/*
 * The area and height an edge cuts off pixel x.  It reaches the pixel
 * after it too, which is why there are w+2 cells and not w.
 *
 * One edge leaves at most 2*one*one in a cell, so a long holds the
 * contributions of a thousand edges crossing the same pixel on the
 * same row; a figure that degenerate would overflow.
 */
static void
celldrop(Fill *f, long x, long dy, long fx)
{
	if(x < f->lox)
		f->lox = x;
	if(x+1 >= f->hix)
		f->hix = x+2;
	f->cell[x] += dy*((2<<f->fixshift) - fx);
	f->cell[x+1] += dy*fx;
}

/*
 * A segment of an edge that stays within one pixel row and within the
 * cells, from xa at the top to xb at the bottom, crossing dy of
 * height in the direction dir.  It is monotonic in x, so it is cut at
 * each pixel boundary it passes and each piece gets the share of the
 * height its share of the width earns -- by a remainder DDA, so that
 * the pieces add up to exactly dy.
 */
static void
cellrow(Fill *f, long xa, long xb, long dy, int dir)
{
	long one, fx1, fx2, ex1, ex2, dx, first, d, lift, rem, mod, p, dyall;
	int incr;

	one = 1 << f->fixshift;
	dyall = dy;
	ex1 = xa >> f->fixshift;
	ex2 = xb >> f->fixshift;
	fx1 = xa - (ex1 << f->fixshift);
	fx2 = xb - (ex2 << f->fixshift);

	if(ex1 == ex2){
		celldrop(f, ex1, dir*dy, fx1 + fx2);
		return;
	}
	if(xb > xa){
		first = one;
		incr = 1;
		dx = xb - xa;
	}else{
		first = 0;
		incr = -1;
		dx = xa - xb;
	}

	p = dy*(first - fx1)*incr;		/* out to the first boundary */
	d = p/dx;
	mod = p%dx;
	celldrop(f, ex1, dir*d, fx1 + first);
	dy -= d;
	ex1 += incr;

	if(ex1 != ex2){
		p = dyall*one;			/* a whole pixel of width */
		lift = p/dx;
		rem = p%dx;
		while(ex1 != ex2){
			d = lift;
			mod += rem;
			if(mod >= dx){
				mod -= dx;
				d++;
			}
			celldrop(f, ex1, dir*d, one);
			dy -= d;
			ex1 += incr;
		}
	}
	celldrop(f, ex2, dir*dy, fx2 + one - first);
}

/*
 * The same, clipped in x.  An edge outside the cells keeps its height
 * and loses its area, at whichever end it went out; an edge that
 * straddles is cut where it crosses and its outside piece treated
 * that way.  The height has to be kept even where nothing can come of
 * it, because the running sum along a row relies on the heights of a
 * closed contour cancelling out, and it is what says how far right
 * the sum has to be carried: a shape whose right side is a thousand
 * pixels off the image still covers every pixel of it.
 */
static void
cellclip(Fill *f, long xa, long xb, long dy, int dir)
{
	long d, dx;

	if(xa <= 0 && xb <= 0){
		celldrop(f, 0, dir*dy, 0);
		return;
	}
	if(xa >= f->xw && xb >= f->xw){
		celldrop(f, f->w, dir*dy, 0);
		return;
	}
	/*
	 * A nearly horizontal edge can run out of both ends of one row,
	 * so the width has to be taken again after the first cut, and
	 * the product needs a vlong: x reaches far outside the image
	 * while the height of a row never exceeds one pixel.
	 */
	if(xa < 0 || xb < 0){
		dx = xa < xb? xb - xa: xa - xb;
		d = (vlong)dy*(xa < 0? -xa: -xb)/dx;
		celldrop(f, 0, dir*d, 0);
		dy -= d;
		if(xa < 0)
			xa = 0;
		else
			xb = 0;
	}
	if(xa > f->xw || xb > f->xw){
		dx = xa < xb? xb - xa: xa - xb;
		d = (vlong)dy*((xa > f->xw? xa: xb) - f->xw)/dx;
		celldrop(f, f->w, dir*d, 0);
		dy -= d;
		if(xa > f->xw)
			xa = f->xw;
		else
			xb = f->xw;
	}
	if(dy > 0)
		cellrow(f, xa, xb, dy, dir);
}

/*
 * What the edge s leaves in the pixel row [ytop, ybot).  z is its x
 * where the row begins and zn where it ends, stepped by the same DDA
 * the aliased scanner uses; a row the edge starts or stops inside
 * needs no division, because the point it starts or stops at is one
 * end of the edge and is already known exactly.
 */
static void
celledge(Fill *f, Seg *s, long ytop, long ybot, long z, long zn)
{
	long y0, y1, xa, xb;

	if(_memnoemit)
		return;
	y0 = ytop;
	xa = z;
	if(s->p0.y > y0){
		y0 = s->p0.y;
		xa = s->p0.x - f->xlo;
	}
	y1 = ybot;
	xb = zn;
	if(s->p1.y < y1){
		y1 = s->p1.y;
		xb = s->p1.x - f->xlo;
	}
	if(y0 < y1)
		cellclip(f, xa, xb, y1 - y0, s->d);
}

/*
 * Turn this row of cells into the band's next row of mask.  Rows
 * arrive in order but not always one after another, so the band is
 * zeroed when it starts and a row nothing touched stays zero.
 *
 * The running sum is the signed coverage: Full for each time the
 * winding wraps, and the fraction of the pixel the edges left over.
 * It comes back to zero by the end of the row, every contour being
 * closed, so the cells are all left clear for the next row.
 */
static void
cellflush(Fill *f)
{
	long i, n, end, full, sh, acc, c;
	long *cell;
	uchar *b;

	if(f->lox >= f->hix)
		return;
	if(f->lox < 0)
		f->lox = 0;
	end = f->hix;			/* the cells reach two past the mask */
	if(end > f->w+2)
		end = f->w+2;
	if(f->hix > f->w)
		f->hix = f->w;
	if(f->lox >= f->hix){		/* all of it off the right edge */
		while(f->lox < end)
			f->cell[f->lox++] = 0;
		f->lox = f->w;
		f->hix = 0;
		return;
	}
	if(f->bandn > 0
	&& (f->cy < f->bandy || f->cy - f->bandy >= f->nband))
		bandflush(f);
	if(f->bandn == 0){
		memset(byteaddr(f->cim, ZP), 0,
			f->cim->width*sizeof(ulong)*f->nband);
		f->bandy = f->cy;
		f->bandlox = f->w;
		f->bandhix = 0;
	}
	f->bandn = f->cy - f->bandy + 1;
	if(f->lox < f->bandlox)
		f->bandlox = f->lox;
	if(f->hix > f->bandhix)
		f->bandhix = f->hix;
	sh = 2*f->fixshift + 1;
	full = 1 << sh;
	cell = f->cell + f->lox;
	b = byteaddr(f->cim, Pt(f->lox, f->cy - f->bandy));
	n = f->hix - f->lox;
	acc = 0;
	for(i = 0; i < n; i++){
		acc += cell[i];
		cell[i] = 0;
		c = acc;
		if(f->wind == 1){		/* alternate */
			c &= 2*full - 1;
			if(c > full)
				c = 2*full - c;
		}else{				/* nonzero */
			if(c < 0)
				c = -c;
			if(c > full)
				c = full;
		}
		b[i] = (c*255 + full/2) >> sh;
	}
	while(i < end - f->lox){
		cell[i] = 0;
		i++;
	}
	f->lox = f->w;
	f->hix = 0;
}

/*
 * The scan.  Nothing here has to be sorted in x and no spans are
 * paired up: a cell takes its edges' contributions in any order, so
 * the active list is only ever a set, and an edge that lives and dies
 * between two rows still lays down the sliver of ink it owns -- which
 * a supersampling scanner, whose sub-rows can miss it entirely,
 * cannot.
 */
static void
cellscan(Fill *f, Seg **seg, Seg *segtab, int nseg, int fixshift)
{
	Seg **ep, **next, **p, **q, *s;
	long i, n, iy, maxy, one, ytop, ybot, z;
	Point pt;

	one = 1 << fixshift;
	for(i = 0, s = segtab, p = seg; i < nseg; i++, s++){
		*p = s;
		if(s->p0.y == s->p1.y)		/* no height, no ink */
			continue;
		if(s->p0.y > s->p1.y){
			pt = s->p0;
			s->p0 = s->p1;
			s->p1 = pt;
			s->d = -s->d;
		}
		s->num = s->p1.x - s->p0.x;
		s->den = s->p1.y - s->p0.y;
		s->dz = fdivmod((vlong)s->num << fixshift, s->den, &s->dzrem);
		p++;
	}
	n = p-seg;
	if(n == 0)
		return;
	*p = 0;
	qsort(seg, n, sizeof(Seg*), ycompare);

	iy = seg[0]->p0.y >> fixshift;
	if(iy < f->dst->clipr.min.y)
		iy = f->dst->clipr.min.y;
	maxy = f->dst->clipr.max.y;
	ep = next = seg;

	while(iy < maxy){
		ytop = iy << fixshift;
		ybot = ytop + one;
		for(q = p = seg; p < ep; p++)	/* keep what is still alive */
			if(p[0]->p1.y > ytop)
				*q++ = *p;
		for(p = next; *p; p++){		/* start what reaches this row */
			s = *p;
			if(s->p0.y >= ybot)
				break;
			if(s->p1.y <= ytop)
				continue;
			s->z = s->p0.x - f->xlo + fdivmod(
				(vlong)(ytop - s->p0.y)*s->num, s->den,
				&s->zerr);
			*q++ = s;
		}
		ep = q;
		next = p;
		if(ep == seg){
			if(*next == 0)
				break;
			iy = next[0]->p0.y >> fixshift;
			continue;
		}
		for(p = seg; p < ep; p++){
			s = *p;
			z = s->z;
			s->z += s->dz;
			s->zerr += s->dzrem;
			if(s->zerr >= s->den){
				s->z++;
				s->zerr -= s->den;
			}
			celledge(f, s, ytop, ybot, z, s->z);
		}
		f->cy = iy;
		cellflush(f);
		iy++;
	}
}

/*
 * Which of three things an operator comes to, so that a coverage mask
 * can express it.
 *
 * Handing the mask to memdraw as the source's alpha is right for
 * SoverD and wrong for the rest: it gives the edge pixels the answer
 * that is correct by the book -- a half-covered pixel is composited
 * with a half-transparent source -- and wrong on a screen, where what
 * is wanted is the operator's own answer laid over the destination by
 * how much of the pixel the shape covers.
 *
 * That is cheap to arrange, because when both the source and the
 * destination are opaque the "source only" and "destination only"
 * regions of every Porter-Duff operator are empty, and each operator
 * comes to painting the source, painting zero, or leaving the pixel
 * alone -- whatever is underneath.  So each is an ordinary SoverD
 * blend of a colour that does not depend on the destination, which is
 * exactly what the antialiased path already does well.
 *
 * With alpha in either image the answer does depend on the
 * destination, and there is nothing for it but to draw aliased.
 */
int
_memaaop(Memimage *dst, Memimage *src, int op)
{
	if(dst->depth < 8 || dst->chan == CMAP8)
		return Aanone;
	if((src->flags | dst->flags) & Falpha)
		return Aanone;
	switch(op){
	case S: case SinD: case SatopD: case SoverD:
		return Aasrc;
	case Clear: case SoutD: case DoutS: case SxorD:
		return Aazero;
	default:		/* D, DinS, DoverS, DatopS: the destination */
		return Aanothing;
	}
}

int
_memaaok(Memimage *dst, Memimage *src, int op)
{
	return _memaaop(dst, src, op) != Aanone;
}

/*
 * Fill ncont closed contours, vert holding them end to end and cont[i]
 * counting the vertices of each, with coordinates carrying fixshift
 * fraction bits.  Contours wound the same way and a wind of ~0 give
 * their union, which is how a stroke of many segments is drawn without
 * the overlaps blending twice.
 *
 * Returns 0 having drawn nothing if it will not do the job, so that
 * the caller can fall back on the aliased path.
 */
int
_memfillpolyaa(Memimage *dst, Point *vert, int *cont, int ncont, int wind, Memimage *src, Point sp, int fixshift, int op)
{
	Seg **seg, *segtab;
	Point p0;
	Rectangle r;
	Fill f;
	long xmin, xmax;
	int i, j, k, n, nvert;

	/*
	 * The cells hold 2*one*one to a pixel and the fill rule reads
	 * the winding straight off them, so only the two rules memdraw
	 * documents are understood here; anything else falls back.
	 */
	if(ncont <= 0 || fixshift < 1 || 2*fixshift + 1 > 24)
		return 0;
	if(wind != ~0 && wind != 1)
		return 0;
	switch(_memaaop(dst, src, op)){
	case Aanone:
		return 0;
	case Aanothing:
		return 1;		/* the destination, which it already is */
	case Aazero:
		src = memblack;		/* zero, and opaque where it covers */
		/* fall through */
	default:
		op = SoverD;
		break;
	}
	nvert = 0;
	for(i = 0; i < ncont; i++){
		if(cont[i] < 0)
			return 0;
		nvert += cont[i];
	}
	if(nvert <= 0)
		return 1;
	/*
	 * The scan converter keeps coordinates in a long.  Anything this
	 * far outside the image is better off drawn by the aliased code
	 * than wrapped around.
	 */
	for(i = 0; i < nvert; i++)
		if(vert[i].y > (1<<26) || vert[i].y < -(1<<26)
		|| vert[i].x > (1<<26) || vert[i].x < -(1<<26))
			return 0;

	r = dst->clipr;
	if(rectclip(&r, dst->r) == 0)
		return 1;

	if((seg = malloc((nvert+2)*sizeof(Seg*))) == nil)
		return 0;
	if((segtab = malloc((nvert+1)*sizeof(Seg))) == nil){
		free(seg);
		return 0;
	}

	xmin = 0x7FFFFFFF;
	xmax = -0x7FFFFFFF;
	k = 0;
	for(i = 0; i < ncont; i++){
		n = cont[i];
		if(n <= 0)
			continue;
		p0 = vert[k+n-1];
		for(j = 0; j < n; j++){
			segtab[k+j].p0 = p0;
			p0 = vert[k+j];
			if(p0.x < xmin)
				xmin = p0.x;
			if(p0.x > xmax)
				xmax = p0.x;
			segtab[k+j].p1 = p0;
			segtab[k+j].d = 1;
		}
		k += n;
	}

	xmin = (xmin >> fixshift) - 1;
	xmax = (xmax >> fixshift) + 2;
	if(xmin < r.min.x)
		xmin = r.min.x;
	if(xmax > r.max.x)
		xmax = r.max.x;
	if(xmin >= xmax){
		free(seg);
		free(segtab);
		return 1;
	}

	memset(&f, 0, sizeof f);
	f.dst = dst;
	f.src = src;
	f.sp.x = (sp.x - vert[0].x) >> fixshift;
	f.sp.y = (sp.y - vert[0].y) >> fixshift;
	f.op = op;
	f.x0 = xmin;
	f.w = xmax - xmin;
	f.wind = wind;
	f.fixshift = fixshift;
	f.xlo = (long)xmin << fixshift;
	f.xw = (long)f.w << fixshift;
	f.lox = f.w;
	f.hix = 0;
	f.cy = r.min.y - 1;
	f.cell = mallocz((f.w+2)*sizeof(long), 1);
	/* as many rows as fit in a couple of pages, to bound the buffer */
	f.nband = 8192/f.w;
	if(f.nband < 1)
		f.nband = 1;
	else if(f.nband > 32)
		f.nband = 32;
	f.cim = allocmemimage(Rect(0, 0, f.w, f.nband), GREY8);
	if(f.cell == nil || f.cim == nil){
		free(f.cell);
		if(f.cim != nil)
			freememimage(f.cim);
		free(seg);
		free(segtab);
		return 0;
	}

	cellscan(&f, seg, segtab, nvert, fixshift);
	bandflush(&f);

	freememimage(f.cim);
	free(f.cell);
	free(seg);
	free(segtab);
	return 1;
}
