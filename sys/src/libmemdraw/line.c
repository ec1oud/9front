#include <u.h>
#include <libc.h>
#include <draw.h>
#include <memdraw.h>
#include <memlayer.h>

enum
{
	Arrow1 = 8,
	Arrow2 = 10,
	Arrow3 = 3,
};

static Memimage*
membrush(int radius)
{
	static Memimage *brush;
	static int brushradius;

	if(brush==nil || brushradius!=radius){
		freememimage(brush);
		brush = allocmemimage(Rect(0, 0, 2*radius+1, 2*radius+1), memopaque->chan);
		if(brush != nil){
			memfillcolor(brush, DTransparent);	/* zeros */
			memellipse(brush, Pt(radius, radius), radius, radius, -1, memopaque, Pt(radius, radius), 0, S);
		}
		brushradius = radius;
	}
	return brush;
}

static void
discend(Point p, int radius, Memimage *dst, Memimage *src, Point dsrc, int op)
{
	Memimage *disc;
	Rectangle r;

	disc = membrush(radius);
	if(disc != nil){
		r.min.x = p.x - radius;
		r.min.y = p.y - radius;
		r.max.x = p.x + radius+1;
		r.max.y = p.y + radius+1;
		memdraw(dst, r, src, addpt(r.min, dsrc), disc, ZP, op);
	}
}

static void
arrowend(Point tip, Point *pp, int end, int sin, int cos, int radius)
{
	int x1, x2, x3;

	/* before rotation */
	if(end == Endarrow){
		x1 = Arrow1;
		x2 = Arrow2;
		x3 = Arrow3;
	}else{
		x1 = (end>>5) & 0x1FF;	/* distance along line from end of line to tip */
		x2 = (end>>14) & 0x1FF;	/* distance along line from barb to tip */
		x3 = (end>>23) & 0x1FF;	/* distance perpendicular from edge of line to barb */
	}

	/* comments follow track of right-facing arrowhead */
	pp->x = tip.x+((2*radius+1)*sin/2-x1*cos);		/* upper side of shaft */
	pp->y = tip.y-((2*radius+1)*cos/2+x1*sin);
	pp++;
	pp->x = tip.x+((2*radius+2*x3+1)*sin/2-x2*cos);		/* upper barb */
	pp->y = tip.y-((2*radius+2*x3+1)*cos/2+x2*sin);
	pp++;
	pp->x = tip.x;
	pp->y = tip.y;
	pp++;
	pp->x = tip.x+(-(2*radius+2*x3+1)*sin/2-x2*cos);	/* lower barb */
	pp->y = tip.y-(-(2*radius+2*x3+1)*cos/2+x2*sin);
	pp++;
	pp->x = tip.x+(-(2*radius+1)*sin/2-x1*cos);		/* lower side of shaft */
	pp->y = tip.y+((2*radius+1)*cos/2-x1*sin);
}

/*
 * Antialiasing.  Every quad, joint and cap of a stroke goes into one
 * set of contours, all wound the same way, so that filling them once
 * with a non-zero winding rule gives their union.  Drawn one at a time
 * they would each blend against what the last one left, and the stroke
 * would bead darkly at every joint -- which on a flattened bezier is
 * every few pixels.
 */
int
_memaasides(int radius)
{
	static int tab[] = {
		1, 8,  3, 12,  8, 24,  20, 36,
		50, 60,  100, 90,  250, 180,
	};
	int i;

	for(i = 0; i < nelem(tab); i += 2)
		if(radius <= tab[i])
			return tab[i+1];
	return 360;
}

/*
 * A regular polygon through the disc of radius (2*radius+1)/2 about c,
 * which is the half-width the quads use, so cap and shaft meet exactly.
 * icossin's points are ICOSSCALE long, so the scaling is the same
 * expression the quads use for their perpendicular offset.
 */
static int
discpoly(Point *pp, Point c, int radius)
{
	int i, k, step, ic, is;

	k = _memaasides(radius);
	step = 360/k;
	for(i = 0; i < k; i++){
		icossin(i*step, &ic, &is);
		pp[i].x = c.x + ic*(2*radius+1)/2;
		pp[i].y = c.y + is*(2*radius+1)/2;
	}
	return k;
}

/*
 * Wind a contour the way dir says.  A union is only a union if its
 * contours agree; one wound the other way subtracts, and punches a
 * hole at a joint -- or, for an ellipse, is exactly how the hole in
 * the middle of a stroked one is asked for.
 */
void
_memaawind(Point *v, int n, int dir)
{
	vlong a;
	Point t;
	int i, j;

	a = 0;
	for(i = 0, j = n-1; i < n; j = i++)
		a += (vlong)(v[j].x - v[0].x)*(v[i].y - v[0].y)
		   - (vlong)(v[i].x - v[0].x)*(v[j].y - v[0].y);
	if(a == 0 || (a > 0) == (dir > 0))
		return;
	for(i = 0, j = n-1; i < j; i++, j--){
		t = v[i];
		v[i] = v[j];
		v[j] = t;
	}
}

/*
 * Is the turn at a joint slight enough that the two quads already
 * cover it, so that its disc can be left out?
 *
 * Each quad runs half a pixel past its endpoint, so the two outer
 * edges cross -- leaving no notch to fill -- when the miter point is
 * within that half pixel, which is (2*radius+1)*|sin| <= 1 + cos.
 * The union then comes to a miter rather than a round, at most
 * sqrt(w*w + 1/4) - w further out, a sixteenth of a pixel for a wide
 * stroke.  For a thin one that test allows a quarter turn, where a
 * miter is a different shape and not just a fatter one, so also
 * insist the turn itself be slight.
 *
 * Worth doing because a flattened bezier turns by a fraction of a
 * degree at every one of its joints, and the discs are three quarters
 * of the geometry the scan converter then has to walk.
 */
static int
flatjoint(int c0, int s0, int c1, int s1, int radius)
{
	vlong cross, dot, m;

	dot = (vlong)c0*c1 + (vlong)s0*s1;
	if(dot <= 0)			/* a right angle or worse */
		return 0;
	cross = (vlong)c0*s1 - (vlong)s0*c1;
	if(cross < 0)
		cross = -cross;
	m = 2*radius + 1;
	if(m < 4)
		m = 4;			/* tan(turn/2) <= 1/4 regardless */
	return m*cross <= (vlong)ICOSSCALE*ICOSSCALE + dot;
}

static Point
pixcentre(Point p)
{
	p.x = ICOSSCALE*p.x + ICOSSCALE/2;
	p.y = ICOSSCALE*p.y + ICOSSCALE/2;
	return p;
}

int
_memstrokeaa(Memimage *dst, Point *vert, int nvert, int end0, int end1, int radius, Memimage *src, Point sp, Rectangle clipr, int op)
{
	Point *pts, *pp, *quad0, *quad1, q, d, a0[5], a1[5];
	Rectangle oclipr;
	uchar *skipj;
	int *cont, ncont, i, n, k, cos, sin, dx, dy, ok, nseg;
	int pcos, psin, havprev;

	if(nvert < 2 || radius < 0 || radius > 4096)
		return 0;
	k = _memaasides(radius);
	n = 4*(nvert-1) + k*nvert + 16;
	pts = malloc(n*sizeof(Point));
	/* the joints to leave out ride along on the contour lengths */
	cont = malloc((2*nvert + 4)*sizeof(int) + nvert);
	if(pts == nil || cont == nil){
		free(pts);
		free(cont);
		return 0;
	}
	skipj = (uchar*)(cont + 2*nvert + 4);
	memset(skipj, 0, nvert);

	/* the caps first: an arrowhead decides where its segment's quad ends */
	memset(a0, 0, sizeof a0);
	memset(a1, 0, sizeof a1);
	if((end0 & 0x1F) == Endarrow){
		icossin2(vert[1].x-vert[0].x, vert[1].y-vert[0].y, &cos, &sin);
		q = pixcentre(vert[0]);
		q.x -= cos/2;
		q.y -= sin/2;
		arrowend(q, a0, end0, -sin, -cos, radius);
	}
	if((end1 & 0x1F) == Endarrow){
		icossin2(vert[nvert-1].x-vert[nvert-2].x, vert[nvert-1].y-vert[nvert-2].y, &cos, &sin);
		q = pixcentre(vert[nvert-1]);
		q.x += cos/2;
		q.y += sin/2;
		arrowend(q, a1, end1, sin, cos, radius);
	}

	pp = pts;
	ncont = 0;
	nseg = 0;
	quad0 = nil;
	quad1 = nil;
	havprev = 0;
	pcos = psin = 0;
	for(i = 1; i < nvert; i++){
		if(eqpt(vert[i-1], vert[i]))
			continue;
		icossin2(vert[i].x-vert[i-1].x, vert[i].y-vert[i-1].y, &cos, &sin);
		if(havprev && flatjoint(pcos, psin, cos, sin, radius))
			skipj[i-1] = 1;
		pcos = cos;
		psin = sin;
		havprev = 1;
		dx = (sin*(2*radius+1))/2;
		dy = (cos*(2*radius+1))/2;
		q = pixcentre(vert[i-1]);
		q.x -= cos/2;
		q.y -= sin/2;
		pp[0].x = q.x-dx;
		pp[0].y = q.y+dy;
		pp[1].x = q.x+dx;
		pp[1].y = q.y-dy;
		q = pixcentre(vert[i]);
		q.x += cos/2;
		q.y += sin/2;
		pp[2].x = q.x+dx;
		pp[2].y = q.y-dy;
		pp[3].x = q.x-dx;
		pp[3].y = q.y+dy;
		if(quad0 == nil)
			quad0 = pp;
		quad1 = pp;
		cont[ncont++] = 4;
		pp += 4;
		nseg++;
	}
	if(nseg == 0){
		free(pts);
		free(cont);
		return 0;
	}

	/*
	 * An arrowhead's tip is the end of the line, so the shaft has to
	 * stop short of it: its corners become the arrow's two shaft
	 * points, exactly as the aliased code does with pp[1] = pp[4].
	 */
	if((end0 & 0x1F) == Endarrow){
		quad0[0] = a0[0];
		quad0[1] = a0[4];
		_memaawind(a0, 5, 1);
		memmove(pp, a0, 5*sizeof(Point));
		cont[ncont++] = 5;
		pp += 5;
	}
	if((end1 & 0x1F) == Endarrow){
		quad1[2] = a1[0];
		quad1[3] = a1[4];
		_memaawind(a1, 5, 1);
		memmove(pp, a1, 5*sizeof(Point));
		cont[ncont++] = 5;
		pp += 5;
	}
	/* after any arrowhead has moved their corners */
	for(i = 0, quad0 = pts; i < nseg; i++, quad0 += 4)
		_memaawind(quad0, 4, 1);

	/* round caps, and a joint is a round cap in the middle */
	if((end0 & 0x1F) == Enddisc){
		n = discpoly(pp, pixcentre(vert[0]), radius);
		_memaawind(pp, n, 1);
		cont[ncont++] = n;
		pp += n;
	}
	if((end1 & 0x1F) == Enddisc){
		n = discpoly(pp, pixcentre(vert[nvert-1]), radius);
		_memaawind(pp, n, 1);
		cont[ncont++] = n;
		pp += n;
	}
	for(i = 1; i < nvert-1; i++){
		if(skipj[i])
			continue;
		n = discpoly(pp, pixcentre(vert[i]), radius);
		_memaawind(pp, n, 1);
		cont[ncont++] = n;
		pp += n;
	}

	d = subpt(sp, vert[0]);
	oclipr = dst->clipr;
	dst->clipr = clipr;
	ok = _memfillpolyaa(dst, pts, cont, ncont, ~0, src,
		addpt(pts[0], mulpt(d, ICOSSCALE)), 10, op);
	dst->clipr = oclipr;

	free(pts);
	free(cont);
	return ok;
}

/*
 * NOTE: Clipping is a little peculiar.  We can't use Sutherland-Cohen
 * clipping because lines are wide.  But this is probably just fine:
 * we do all math with the original p0 and p1, but clip when deciding
 * what pixels to draw.  This means the layer code can call this routine,
 * using clipr to define the region being written, and get the same set
 * of pixels regardless of the dicing.
 */
void
_memimageline(Memimage *dst, Point p0, Point p1, int end0, int end1, int radius, Memimage *src, Point sp, Rectangle clipr, int aa, int op)
{
	int hor;
	int sin, cos, dx, dy, t;
	Rectangle oclipr, r;
	Point q, pts[10], *pp, d, v[2];

	if(radius < 0)
		return;
	if(rectclip(&clipr, dst->r) == 0)
		return;
	if(rectclip(&clipr, dst->clipr) == 0)
		return;
	d = subpt(sp, p0);
	if(rectclip(&clipr, rectsubpt(src->clipr, d)) == 0)
		return;
	if((src->flags&Frepl)==0 && rectclip(&clipr, rectsubpt(src->r, d))==0)
		return;
	if(aa && _memaaok(dst, src, op)){
		v[0] = p0;
		v[1] = p1;
		if(_memstrokeaa(dst, v, 2, end0, end1, radius, src, sp, clipr, op))
			return;
	}
	hor = (abs(p1.x-p0.x) > abs(p1.y-p0.y));
	if((hor && p0.x>p1.x) || (!hor && p0.y>p1.y)){
		q = p0;
		p0 = p1;
		p1 = q;
		t = end0;
		end0 = end1;
		end1 = t;
	}

	/* handle purely vertical or horizontal lines */
	if(p0.x == p1.x || p0.y == p1.y){
		r.min = p0;
		r.max = addpt(p1, Pt(1, 1));
		if(p0.x == p1.x){
			r.min.x -= radius;
			r.max.x += radius;
			cos = 0; sin = ICOSSCALE;
		}
		else{
			r.min.y -= radius;
			r.max.y += radius;
			cos = ICOSSCALE; sin = 0;
		}
		oclipr = dst->clipr;
		dst->clipr = clipr;
		switch(end0 & 0x1F){
		case Enddisc:
			discend(p0, radius, dst, src, d, op);
			break;
		case Endarrow:
			q.x = ICOSSCALE*p0.x+ICOSSCALE/2-cos/2;
			q.y = ICOSSCALE*p0.y+ICOSSCALE/2-sin/2;
			arrowend(q, pts, end0, -sin, -cos, radius);
			_memfillpolysc(dst, pts, 5, ~0, src, addpt(pts[0], mulpt(d, ICOSSCALE)), 1, 10, op);
			if(cos)
				r.min.x = pts[0].x >> 10;
			else
				r.min.y = pts[0].y >> 10;
			break;
		}
		switch(end1 & 0x1F){
		case Enddisc:
			discend(p1, radius, dst, src, d, op);
			break;
		case Endarrow:
			q.x = ICOSSCALE*p1.x+ICOSSCALE/2+cos/2;
			q.y = ICOSSCALE*p1.y+ICOSSCALE/2+sin/2;
			arrowend(q, pts, end1, sin, cos, radius);
			_memfillpolysc(dst, pts, 5, ~0, src, addpt(pts[0], mulpt(d, ICOSSCALE)), 1, 10, op);
			if(cos)
				r.max.x = pts[0].x >> 10;
			else
				r.max.y = pts[0].y >> 10;
			break;
		}
		sp = addpt(r.min, d);
		memimagedraw(dst, r, src, sp, memopaque, sp, op);
		dst->clipr = oclipr;
		return;
	}

	/* draw thick line using polygon fill */
	icossin2(p1.x-p0.x, p1.y-p0.y, &cos, &sin);
	dx = (sin*(2*radius+1))/2;
	dy = (cos*(2*radius+1))/2;
	pp = pts;
	oclipr = dst->clipr;
	dst->clipr = clipr;
	q.x = ICOSSCALE*p0.x+ICOSSCALE/2-cos/2;
	q.y = ICOSSCALE*p0.y+ICOSSCALE/2-sin/2;
	switch(end0 & 0x1F){
	case Enddisc:
		discend(p0, radius, dst, src, d, op);
		/* fall through */
	case Endsquare:
	default:
		pp->x = q.x-dx;
		pp->y = q.y+dy;
		pp++;
		pp->x = q.x+dx;
		pp->y = q.y-dy;
		pp++;
		break;
	case Endarrow:
		arrowend(q, pp, end0, -sin, -cos, radius);
		_memfillpolysc(dst, pts, 5, ~0, src, addpt(pts[0], mulpt(d, ICOSSCALE)), 1, 10, op);
		pp[1] = pp[4];
		pp += 2;
	}
	q.x = ICOSSCALE*p1.x+ICOSSCALE/2+cos/2;
	q.y = ICOSSCALE*p1.y+ICOSSCALE/2+sin/2;
	switch(end1 & 0x1F){
	case Enddisc:
		discend(p1, radius, dst, src, d, op);
		/* fall through */
	case Endsquare:
	default:
		pp->x = q.x+dx;
		pp->y = q.y-dy;
		pp++;
		pp->x = q.x-dx;
		pp->y = q.y+dy;
		pp++;
		break;
	case Endarrow:
		arrowend(q, pp, end1, sin, cos, radius);
		_memfillpolysc(dst, pp, 5, ~0, src, addpt(pp[0], mulpt(d, ICOSSCALE)), 1, 10, op);
		pp[1] = pp[4];
		pp += 2;
	}
	_memfillpolysc(dst, pts, pp-pts, ~0, src, addpt(pts[0], mulpt(d, ICOSSCALE)), 0, 10, op);
	dst->clipr = oclipr;
	return;
}

void
memimageline(Memimage *dst, Point p0, Point p1, int end0, int end1, int radius, Memimage *src, Point sp, int aa, int op)
{
	_memimageline(dst, p0, p1, end0, end1, radius, src, sp, dst->clipr, aa, op);
}

/*
 * Simple-minded conservative code to compute bounding box of line.
 * Result is probably a little larger than it needs to be.
 */
static void
addbbox(Rectangle *r, Point p)
{
	if(r->min.x > p.x)
		r->min.x = p.x;
	if(r->min.y > p.y)
		r->min.y = p.y;
	if(r->max.x < p.x+1)
		r->max.x = p.x+1;
	if(r->max.y < p.y+1)
		r->max.y = p.y+1;
}

int
memlineendsize(int end)
{
	int x3;

	if((end&0x3F) != Endarrow)
		return 0;
	if(end == Endarrow)
		x3 = Arrow3;
	else
		x3 = (end>>23) & 0x1FF;
	return x3;
}

static int
lmax(int a, int b)
{
	if(a > b)
		return a;
	return b;
}

Rectangle
memlinebbox(Point p0, Point p1, int end0, int end1, int radius)
{
	Rectangle r, r1;
	int extra;

	r.min.x = 10000000;
	r.min.y = 10000000;
	r.max.x = -10000000;
	r.max.y = -10000000;
	extra = lmax(memlineendsize(end0), memlineendsize(end1));
	/*
	 * One more than the geometry needs: the ends reach half a pixel
	 * past p0 and p1, and antialiasing spills a pixel further.
	 */
	r1 = insetrect(canonrect(Rpt(p0, p1)), -(radius+extra+1));
	addbbox(&r, r1.min);
	addbbox(&r, r1.max);
	return r;
}
