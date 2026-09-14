#include <u.h>
#include <libc.h>
#include <draw.h>
#include <memdraw.h>
#include <memlayer.h>

/*
 * elarc(dst,c,a,b,t,src,sp,alpha,phi)
 *   draws the part of an ellipse between rays at angles alpha and alpha+phi
 *   measured counterclockwise from the positive x axis. other
 *   arguments are as for ellipse(dst,c,a,b,t,src,sp)
 */

enum
{
	R, T, L, B	/* right, top, left, bottom */
};

static
Point corners[] = {
	{1,1},
	{-1,1},
	{-1,-1},
	{1,-1}
};

/*
 * make a "wedge" mask covering the desired angle and contained in
 * a surrounding square; draw a full ellipse; intersect that with the
 * wedge to make a mask through which to copy src to dst.
 */
void
memarc(Memimage *dst, Point c, int a, int b, int t, Memimage *src, Point sp, int alpha, int phi, int aa, int op)
{
	int i, w, beta, tmp, c1, c2, m, m1;
	ulong chan;
	Rectangle rect;
	Point p,	bnd[8];
	Memimage *wedge, *figure, *mask;

	if(phi == 0)
		return;
	if(phi <= -360 || phi >= 360){
		memellipse(dst, c, a, b, t, src, sp, aa, op);
		return;
	}
	alpha %= 360;
	alpha = -alpha;		/* compensate for upside-down coords */
	phi = -phi;
	beta = alpha + phi;
	if(phi < 0){
		tmp = alpha;
		alpha = beta;
		beta = tmp;
		phi = -phi;
	}
	while(alpha < 0)
		alpha += 360;
	while(beta < 0)
		beta += 360;
	c1 = alpha/90 & 3;	/* number of nearest corner */
	c2 = beta/90 & 3;
		/*
		 * icossin returns point at radius ICOSSCALE.
		 * multiplying by m1 moves it outside the ellipse
		*/

	if(a < 0)
		a = -a;
	if(b < 0)
		b = -b;
	w = t;
	if(w < 0)
		w = 0;

	/*
	 * Antialiased, an arc is one closed contour and needs none of
	 * the masking below; see _memarcaa.  It declines for radii too
	 * big to polygonalise, and for an operator that cannot be
	 * antialiased at all.
	 */
	if(aa && _memaaok(dst, src, op)
	&& _memarcaa(dst, c, a, b, t, src, sp, alpha, beta, phi, op))
		return;

	rect = Rect(-a-w, -b-w, a+w+1, b+w+1);
	m = rect.max.x;	/* inradius of bounding square */
	if(m < rect.max.y)
		m = rect.max.y;
	m1 = (m+ICOSSCALE-1) >> 10;
	m = m1 << 10;		/* assure m1*cossin is inside */
	i = 0;
	bnd[i++] = Pt(0,0);
	icossin(alpha, &p.x, &p.y);
	bnd[i++] = mulpt(p, m1);
	for(;;) {
		bnd[i++] = mulpt(corners[c1], m);
		if(c1==c2 && phi<180)
			break;
		c1 = (c1+1) & 3;
		phi -= 90;
	}
	icossin(beta, &p.x, &p.y);
	bnd[i++] = mulpt(p, m1);

	/*
	 * Antialiased, the wedge, the ring and their intersection are
	 * coverage rather than bits: S onto a greyscale image multiplies,
	 * so the intersection below stays an intersection, and the final
	 * draw goes through a GREY8 mask, which is the antialiased font
	 * path.  They are eight times the size, so only up to a point.
	 */
	chan = GREY1;
	if(aa && a <= 512 && b <= 512 && t <= 512)
		chan = GREY8;

	figure = nil;
	mask = nil;
	wedge = allocmemimage(rect, chan);
	if(wedge == nil)
		goto Return;
	memfillcolor(wedge, DTransparent);
	memfillpoly(wedge, bnd, i, ~0, memopaque, ZP, chan == GREY8, S);
	figure = allocmemimage(rect, chan);
	if(figure == nil)
		goto Return;
	memfillcolor(figure, DTransparent);
	memellipse(figure, ZP, a, b, t, memopaque, ZP, chan == GREY8, S);
	mask = allocmemimage(rect, chan);
	if(mask == nil)
		goto Return;
	memfillcolor(mask, DTransparent);
	memimagedraw(mask, rect, figure, rect.min, wedge, rect.min, S);
	/*
	 * An antialiased mask has to express the operator the same way
	 * _memfillpolyaa does, or an arc and a stroke drawn side by side
	 * with the same operator disagree about their edges.
	 */
	if(chan == GREY8)
		switch(_memaaop(dst, src, op)){
		case Aanothing:
			goto Return;
		case Aazero:
			src = memblack;
			/* fall through */
		case Aasrc:
			op = SoverD;
			break;
		}
	c = subpt(c, dst->r.min);
	memdraw(dst, dst->r, src, subpt(sp, c), mask, subpt(ZP, c), op);

    Return:
	freememimage(wedge);
	freememimage(figure);
	freememimage(mask);
}
