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
 * What xscan does with a span.  With ysup zero the span arrives as
 * the pixels [x, x2) of row iy, as it always did; with ysup set it
 * arrives in fixed point, unrounded, and iy is the pixel row that the
 * sub-row it came from belongs to.
 */
typedef void Emitfn(Fill*, long, long);

enum {
	Ysup	= 4,			/* sub-rows a pixel row is cut into */
	Ysub	= 1<<Ysup,
};

/*
 * Clear to leave out a stage, so that what it costs can be measured on
 * one binary: _memnoemit stops the coverage being accumulated at all,
 * _memnodraw accumulates it but does not draw.  The same idea as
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
	ushort		*cov;		/* w+1 of them; a span may end on w */
	schar		*run;		/* where whole-pixel runs start and end */
	int		x0;		/* cov[0] is the pixel at dst x0 */
	int		w;
	int		cy;		/* row cov is accumulating */
	int		lox;		/* dirty range within cov */
	int		hix;
	int		fixshift;
	int		ysup;
	long		xlo;		/* clip, in fixed point */
	long		xhi;
};

static	void	zsort(Seg**, Seg**);
static	int	ycompare(void*, void*);
static	int	xcompare(void*, void*);
static	int	zcompare(void*, void*);
static	void	xscan(Fill*, Seg**, Seg*, int, int, int, int, int, Emitfn*);
static	void	yscan(Memimage*, Seg**, Seg*, int, int, Memimage*, Point, int, int);
static	int	rowemit(Fill*, Seg**, Seg**, int, long, int, Emitfn*);
static	void	covemit(Fill*, long, long);
static	void	covflush(Fill*);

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
	xscan(&f, seg, segtab, nvert, w, detail, fixshift, 0, fillemit);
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

/*
 * A whole pixel row at once, for a run the active edge list is
 * coherent across.  Which edges pair up into spans follows from the
 * order of the list and the direction of each edge, and a run is
 * exactly the stretch over which neither changes, so the winding is
 * walked once here instead of once for each of the sixteen sub-rows.
 * The two edges of a pair are then stepped together, and the ones
 * between them -- crossings inside a span, which no span end falls on
 * -- stepped alongside.
 *
 * The spans handed to emit are the same spans in a different order:
 * all the sub-rows of one span before the next span, rather than all
 * the spans of one sub-row before the next sub-row.  They all fall in
 * the one pixel row, so the coverage being accumulated is the same.
 */
static int
rowemit(Fill *f, Seg **seg, Seg **ep, int wind, long iy, int ysub, Emitfn *emit)
{
	Seg **p, **q, **r, *sl, *sr;
	long x, x2;
	int cnt, k;

	f->iy = iy;
	for(p = seg; p < ep; p = q+1) {
		cnt = p[0]->d;
		q = p;
		do {
			if(++q == ep) {
				print("xscan: fill to infinity");
				return 0;
			}
			cnt += q[0]->d;
		} while((cnt&wind) != 0);

		for(r = p+1; r < q; r++) {
			sl = *r;
			for(k = 0; k < ysub; k++) {
				sl->z += sl->dz;
				sl->zerr += sl->dzrem;
				if(sl->zerr >= sl->den) {
					sl->z++;
					sl->zerr -= sl->den;
				}
			}
		}

		sl = p[0];
		sr = q[0];
		for(k = 0; k < ysub; k++) {
			sl->z += sl->dz;
			sl->zerr += sl->dzrem;
			if(sl->zerr >= sl->den) {
				sl->z++;
				sl->zerr -= sl->den;
			}
			sr->z += sr->dz;
			sr->zerr += sr->dzrem;
			if(sr->zerr >= sr->den) {
				sr->z++;
				sr->zerr -= sr->den;
			}
			x = sl->z;
			x2 = sr->z;
			/*
			 * The list is sorted, so a span starting past the
			 * right clip means every later one does too; testing
			 * each is the same answer as the per-sub-row scan's
			 * giving up on the row.
			 */
			if(x >= f->xhi || x2 <= f->xlo)
				continue;
			if(x < f->xlo)
				x = f->xlo;
			if(x2 > f->xhi)
				x2 = f->xhi;
			(*emit)(f, x, x2);
		}
	}
	return 1;
}

static void
xscan(Fill *f, Seg **seg, Seg *segtab, int nseg, int wind, int detail, int fixshift, int ysup, Emitfn *emit)
{
	long y, maxy, x, x2, xerr, xden, onehalf;
	Seg **ep, **next, **p, **q, *s;
	long n, i, iy, cnt, ix, ix2, minx, maxx, run, nsub;
	int ysub;
	Rectangle clipr;
	Point pt;

	clipr = f->dst->clipr;
	ysub = ysup? 1<<ysup: 0;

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
	if(y < (clipr.min.y << (fixshift+ysup)))
		y = clipr.min.y << (fixshift+ysup);
	iy = (y + onehalf) >> fixshift;
	y = (iy << fixshift) + onehalf;
	maxy = clipr.max.y << (fixshift+ysup);

	ep = next = seg;
	run = 0;

	while(y<maxy) {
		/*
		 * As much of this pixel row as the run reaches: all of
		 * those sub-rows need only stepping, and the run bounds
		 * itself by the bottom of the clip, so they are all in it.
		 */
		if(ysub != 0 && run > 1) {
			nsub = ysub - (iy & (ysub-1));	/* left in this row */
			if(nsub > run)
				nsub = run;
			if(nsub > 1) {
				if(rowemit(f, seg, ep, wind, iy>>ysup, nsub,
					emit) == 0)
					return;
				run -= nsub;
				y += nsub << fixshift;
				iy += nsub;
				continue;
			}
		}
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
			if(ysup){
				if(x >= f->xhi)
					break;
			}else{
				ix = (x + onehalf) >> fixshift;
				if(ix >= maxx)
					break;
				if(ix < minx)
					ix = minx;
			}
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
			if(ysup){
				if(x2 <= f->xlo)
					continue;
				if(x < f->xlo)
					x = f->xlo;
				if(x2 > f->xhi)
					x2 = f->xhi;
				f->iy = iy >> ysup;
				(*emit)(f, x, x2);
				continue;
			}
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
			(*emit)(f, ix, ix2);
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
 * Antialiasing.  The polygon is scanned at Ysub sub-rows to the pixel
 * row, and each span contributes to the two pixels its ends fall in
 * the fraction of them it actually covers, so a pixel's coverage is
 * exact horizontally and quantised to Ysub vertically.  A pixel row of
 * coverage is accumulated, turned into a GREY8 mask and drawn through
 * in one memdraw -- the same thing an antialiased font does, and the
 * reason no compositing code is needed here.
 *
 * The mask is a single row, so the memory is O(width) however big the
 * polygon is, and the number of memdraw calls is no more than the
 * aliased code's one per span.
 *
 * The pixels between a span's two ends are wholly covered, and there
 * are sixteen spans to a pixel row, so adding a whole pixel's worth to
 * each of them was where a filled shape's time went.  Instead run[]
 * counts the spans that begin and end at each pixel, so that a run
 * costs one increment and one decrement however long it is, and
 * covflush recovers how many of them cover a pixel with a running sum
 * along the row it has to walk anyway.  Those are the same additions
 * in a different order, so the mask comes out unchanged.
 */
static void
covemit(Fill *f, long x, long x2)
{
	long i, j, lo, hi, one;

	if(_memnoemit)
		return;
	if(f->iy != f->cy){
		covflush(f);
		f->cy = f->iy;
	}
	one = 1 << f->fixshift;
	lo = x - f->xlo;
	hi = x2 - f->xlo;
	i = lo >> f->fixshift;
	j = hi >> f->fixshift;
	if(i < f->lox)
		f->lox = i;
	if(j >= f->hix)
		f->hix = j+1;
	if(i == j){
		f->cov[i] += hi - lo;
		return;
	}
	f->cov[i] += one - (lo & (one-1));
	f->cov[j] += hi & (one-1);
	f->run[i+1]++;
	f->run[j]--;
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
 * Turn this row's coverage into the band's next row of mask.  Rows
 * arrive in order but not always one after another, so the band is
 * zeroed when it starts and a row nothing touched stays zero.
 *
 * nrun is how many spans cover the pixel, which is the running sum of
 * run[]; a whole pixel's worth of coverage for each of them is what
 * covemit left for here to add.  Every increment run[] holds is
 * matched by a decrement at or before the last pixel any span reached,
 * so the sum comes back to zero by the end of the row and both arrays
 * are left clear for the next one.
 */
static void
covflush(Fill *f)
{
	long i, n, sh, one, nrun, end;
	ushort *cov;
	schar *run;
	uchar *b;

	if(f->lox >= f->hix)
		return;
	if(f->lox < 0)
		f->lox = 0;
	end = f->hix;			/* a span may end on w, the mask stops at it */
	if(f->hix > f->w)
		f->hix = f->w;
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
	one = 1 << f->fixshift;
	sh = f->ysup + f->fixshift;
	n = f->hix - f->lox;
	cov = f->cov + f->lox;
	run = f->run + f->lox;
	b = byteaddr(f->cim, Pt(f->lox, f->cy - f->bandy));
	nrun = 0;
	for(i = 0; i < n; i++){
		nrun += run[i];
		run[i] = 0;
		b[i] = ((cov[i] + nrun*one)*255 + (1<<(sh-1))) >> sh;
		cov[i] = 0;
	}
	while(i < end - f->lox){		/* the pixel past the mask */
		run[i] = 0;
		cov[i] = 0;
		i++;
	}
	f->lox = f->w;
	f->hix = 0;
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

	if(ncont <= 0 || fixshift < 1 || fixshift + Ysup > 15)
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
	 * y is about to be multiplied by Ysub, and the scan converter
	 * keeps it in a long.  Anything this far outside the image is
	 * better off drawn by the aliased code than wrapped around.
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
		p0.y <<= Ysup;
		for(j = 0; j < n; j++){
			segtab[k+j].p0 = p0;
			p0 = vert[k+j];
			if(p0.x < xmin)
				xmin = p0.x;
			if(p0.x > xmax)
				xmax = p0.x;
			p0.y <<= Ysup;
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
	f.fixshift = fixshift;
	f.ysup = Ysup;
	f.xlo = (long)xmin << fixshift;
	f.xhi = (long)xmax << fixshift;
	f.lox = f.w;
	f.hix = 0;
	f.cy = r.min.y - 1;
	/* cov and run in one allocation; a byte array needs no alignment */
	f.cov = mallocz((f.w+1)*(sizeof(ushort)+1), 1);
	f.run = f.cov != nil? (schar*)(f.cov + f.w+1): nil;
	/* as many rows as fit in a couple of pages, to bound the buffer */
	f.nband = 8192/f.w;
	if(f.nband < 1)
		f.nband = 1;
	else if(f.nband > 32)
		f.nband = 32;
	f.cim = allocmemimage(Rect(0, 0, f.w, f.nband), GREY8);
	if(f.cov == nil || f.cim == nil){
		free(f.cov);
		if(f.cim != nil)
			freememimage(f.cim);
		free(seg);
		free(segtab);
		return 0;
	}

	xscan(&f, seg, segtab, nvert, wind, 0, fixshift, Ysup, covemit);
	covflush(&f);
	bandflush(&f);

	freememimage(f.cim);
	free(f.cov);
	free(seg);
	free(segtab);
	return 1;
}
