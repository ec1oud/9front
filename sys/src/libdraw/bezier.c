#include <u.h>
#include <libc.h>
#include <draw.h>

#define	PINC	32		/* realloc granularity */

typedef struct Plist Plist;
struct Plist
{
	Point *p;
	int np;			/* -1 if malloc/realloc failed */
};

static void
appendpt(Plist *l, Point p)
{
	if(l->np == -1)
		return;
	if(l->np == 0)
		l->p = malloc(PINC*sizeof(Point));
	else if(l->np%PINC == 0)
		l->p = realloc(l->p, (l->np+PINC)*sizeof(Point));
	if(l->p == 0){
		l->np = -1;
		return;
	}
	l->p[l->np++] = p;
}

static int
normsq(Point p)
{
	return p.x*p.x+p.y*p.y;
}

static long
isqrt(vlong n)
{
	vlong r, s;

	if(n <= 0)
		return 0;
	for(r = n, s = (r+1)/2; s < r; s = (r + n/r)/2)
		r = s;
	return r;
}

/* the curve at t = i/n, rounded rather than truncated */
static Point
bezpt(Point p0, Point p1, Point p2, Point p3, int i, int n)
{
	vlong t, u, a, b, c, d, den;
	Point p;

	t = i;
	u = n - i;
	a = u*u*u;
	b = 3*u*u*t;
	c = 3*u*t*t;
	d = t*t*t;
	den = (vlong)n*n*n;
	p.x = (a*p0.x + b*p1.x + c*p2.x + d*p3.x + den/2)/den;
	p.y = (a*p0.y + b*p1.y + c*p2.y + d*p3.y + den/2)/den;
	return p;
}

/*
 * Convert cubic Bezier curve control points to polyline
 * vertices.  Leaves the last vertex off, so you can continue
 * with another curve.
 *
 * Evaluate the curve at n uniform values of its parameter, rather
 * than halving it until the control points lie near the chord.  The
 * old test bounded the *control points* of each piece, which are not
 * on the curve, and then emitted them as the vertices -- so a vertex
 * could be a whole pixel off the curve it was meant to trace, and
 * mostly was.  Halving is also the wrong shape of test: it overshoots
 * on an easy curve and undershoots on a hard one, because it measures
 * the control points rather than the curve.
 *
 * A cubic's deviation from n equal chords is at most 3M/4n^2, M being
 * the larger of |P0-2P1+P2| and |P1-2P2+P3|, so n follows from the
 * tolerance: n = sqrt(6M) for an eighth of a pixel, which is as fine
 * as is worth asking for while the vertices are still integers.
 */
static void
bpts(Plist *l, Point p0, Point p1, Point p2, Point p3)
{
	Point m;
	vlong m1, m2;
	int i, n;

	m = addpt(subpt(p0, mulpt(p1, 2)), p2);
	m1 = (vlong)m.x*m.x + (vlong)m.y*m.y;
	m = addpt(subpt(p1, mulpt(p2, 2)), p3);
	m2 = (vlong)m.x*m.x + (vlong)m.y*m.y;
	if(m2 > m1)
		m1 = m2;
	n = isqrt(6*isqrt(m1)) + 1;
	if(n > 1000)
		n = 1000;		/* nothing sane needs more */
	for(i = 0; i < n; i++)
		appendpt(l, bezpt(p0, p1, p2, p3, i, n));
}

static void
_bezierpts(Plist *l, Point p0, Point p1, Point p2, Point p3)
{
	bpts(l, p0, p1, p2, p3);
	appendpt(l, p3);
}

int
bezierpts(Point p0, Point p1, Point p2, Point p3, Point **pp)
{
	Plist l;
	l.p = nil;
	l.np = 0;
	_bezierpts(&l, p0, p1, p2, p3);
	*pp = l.p;
	return l.np;
}

static void
_bezsplinepts(Plist *l, Point *pt, int npt)
{
	Point *p, *ep;
	Point a, b, c, d;
	int periodic;

	if(npt<3)
		return;
	ep = &pt[npt-3];
	periodic = eqpt(pt[0], ep[2]);
	if(periodic){
		a = divpt(addpt(ep[1], pt[0]), 2);
		b = divpt(addpt(ep[1], mulpt(pt[0], 5)), 6);
		c = divpt(addpt(mulpt(pt[0], 5), pt[1]), 6);
		d = divpt(addpt(pt[0], pt[1]), 2);
		bpts(l, a, b, c, d);
	}
	for(p=pt; p<=ep; p++){
		if(p==pt && !periodic){
			a = p[0];
			b = divpt(addpt(p[0], mulpt(p[1], 2)), 3);
		}
		else{
			a = divpt(addpt(p[0], p[1]), 2);
			b = divpt(addpt(p[0], mulpt(p[1], 5)), 6);
		}
		if(p==ep && !periodic){
			c = divpt(addpt(mulpt(p[1], 2), p[2]), 3);
			d = p[2];
		}
		else{
			c = divpt(addpt(mulpt(p[1], 5), p[2]), 6);
			d = divpt(addpt(p[1], p[2]), 2);
		}
		bpts(l, a, b, c, d);
	}
	appendpt(l, d);
}

int
bezsplinepts(Point *pt, int npt, Point **pp)
{
	Plist l;
	l.np = 0;
	l.p = nil;
	_bezsplinepts(&l, pt, npt);
	*pp  = l.p;
	return l.np;
}

int
bezier(Image *dst, Point p0, Point p1, Point p2, Point p3, int end0, int end1, int radius, Image *src, Point sp)
{
	return bezierop(dst, p0, p1, p2, p3, end0, end1, radius, src, sp, SoverD);
}

int
bezierop(Image *dst, Point p0, Point p1, Point p2, Point p3, int end0, int end1, int radius, Image *src, Point sp, Drawop op)
{
	Plist l;

	l.np = 0;
	_bezierpts(&l, p0, p1, p2, p3);
	if(l.np == -1)
		return 0;
	if(l.np != 0){
		polyop(dst, l.p, l.np, end0, end1, radius, src, addpt(subpt(sp, p0), l.p[0]), op);
		free(l.p);
	}
	return 1;
}

int
bezspline(Image *dst, Point *pt, int npt, int end0, int end1, int radius, Image *src, Point sp)
{
	return bezsplineop(dst, pt, npt, end0, end1, radius, src, sp, SoverD);
}

int
bezsplineop(Image *dst, Point *pt, int npt, int end0, int end1, int radius, Image *src, Point sp, Drawop op)
{
	Plist l;

	l.np = 0;
	_bezsplinepts(&l, pt, npt);
	if(l.np==-1)
		return 0;
	if(l.np != 0){
		polyop(dst, l.p, l.np, end0, end1, radius, src, addpt(subpt(sp, pt[0]), l.p[0]), op);
		free(l.p);
	}
	return 1;
}

int
fillbezier(Image *dst, Point p0, Point p1, Point p2, Point p3, int w, Image *src, Point sp)
{
	return fillbezierop(dst, p0, p1, p2, p3, w, src, sp, SoverD);
}

int
fillbezierop(Image *dst, Point p0, Point p1, Point p2, Point p3, int w, Image *src, Point sp, Drawop op)
{
	Plist l;

	l.np = 0;
	_bezierpts(&l, p0, p1, p2, p3);
	if(l.np == -1)
		return 0;
	if(l.np != 0){
		fillpolyop(dst, l.p, l.np, w, src, addpt(subpt(sp, p0), l.p[0]), op);
		free(l.p);
	}
	return 1;
}

int
fillbezspline(Image *dst, Point *pt, int npt, int w, Image *src, Point sp)
{
	return fillbezsplineop(dst, pt, npt, w, src, sp, SoverD);
}

int
fillbezsplineop(Image *dst, Point *pt, int npt, int w, Image *src, Point sp, Drawop op)
{
	Plist l;

	l.np = 0;
	_bezsplinepts(&l, pt, npt);
	if(l.np == -1)
		return 0;
	if(l.np > 0){
		fillpolyop(dst, l.p, l.np, w, src, addpt(subpt(sp, pt[0]), l.p[0]), op);
		free(l.p);
	}
	return 1;
}
