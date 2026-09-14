#include <u.h>
#include <libc.h>
#include <draw.h>
#include <memdraw.h>
#include <memlayer.h>

/*
 * ellipse(dst, c, a, b, t, src, sp)
 *   draws an ellipse centered at c with semiaxes a,b>=0
 *   and semithickness t>=0, or filled if t<0.  point sp
 *   in src maps to c in dst
 *
 *   very thick skinny ellipses are brushed with circles (slow)
 *   others are approximated by filling between 2 ellipses
 *   criterion for very thick when b<a: t/b > 0.5*x/(1-x)
 *   where x = b/a
 */

typedef struct Param	Param;
typedef struct State	State;

static	void	bellipse(int, State*, Param*);
static	void	erect(int, int, int, int, Param*);
static	void	eline(int, int, int, int, Param*);

struct Param {
	Memimage	*dst;
	Memimage	*src;
	Point			c;
	int			t;
	Point			sp;
	Memimage	*disc;
	int			op;
};

/*
 * denote residual error by e(x,y) = b^2*x^2 + a^2*y^2 - a^2*b^2
 * e(x,y) = 0 on ellipse, e(x,y) < 0 inside, e(x,y) > 0 outside
 */

struct State {
	int	a;
	int	x;
	vlong	a2;	/* a^2 */
	vlong	b2;	/* b^2 */
	vlong	b2x;	/* b^2 * x */
	vlong	a2y;	/* a^2 * y */
	vlong	c1;
	vlong	c2;	/* test criteria */
	vlong	ee;	/* ee = e(x+1/2,y-1/2) - (a^2+b^2)/4 */
	vlong	dxe;
	vlong	dye;
	vlong	d2xe;
	vlong	d2ye;
};

static
State*
newstate(State *s, int a, int b)
{
	s->x = 0;
	s->a = a;
	s->a2 = (vlong)(a*a);
	s->b2 = (vlong)(b*b);
	s->b2x = (vlong)0;
	s->a2y = s->a2*(vlong)b;
	s->c1 = -((s->a2>>2) + (vlong)(a&1) + s->b2);
	s->c2 = -((s->b2>>2) + (vlong)(b&1));
	s->ee = -s->a2y;
	s->dxe = (vlong)0;
	s->dye = s->ee<<1;
	s->d2xe = s->b2<<1;
	s->d2ye = s->a2<<1;
	return s;
}

/*
 * return x coord of rightmost pixel on next scan line
 */
static
int
step(State *s)
{
	while(s->x < s->a) {
		if(s->ee+s->b2x <= s->c1 ||	/* e(x+1,y-1/2) <= 0 */
		   s->ee+s->a2y <= s->c2) {	/* e(x+1/2,y) <= 0 (rare) */
			s->dxe += s->d2xe;	  
			s->ee += s->dxe;	  
			s->b2x += s->b2;
			s->x++;	  
			continue;
		}
		s->dye += s->d2ye;	  
		s->ee += s->dye;	  
		s->a2y -= s->a2;
		if(s->ee-s->a2y <= s->c2) {	/* e(x+1/2,y-1) <= 0 */
			s->dxe += s->d2xe;	  
			s->ee += s->dxe;	  
			s->b2x += s->b2;
			return s->x++;
		}
		break;
	}
	return s->x;	  
}

/*
 * Antialiasing.  The midpoint walker below has no sub-pixel state and
 * cannot be made to produce coverage, but an ellipse does not need a
 * rasteriser of its own: a regular polygon through it is one already.
 * Filled, that is one contour; stroked, it is the outer one and the
 * inner one wound the other way, which a non-zero winding rule turns
 * into the ring between them.
 *
 * Semiaxes are carried in half-pixels so that the half a pixel the
 * aliased code covers beyond a and b is not lost.  icossin's points
 * are ICOSSCALE long, so a*ic/2 is a*cos in the fixed point the
 * polygon filler is being given.
 *
 * A polygon *through* the ellipse lies inside it everywhere but at its
 * vertices, and encloses too little area by four thirds of the
 * sagitta: half a percent at the 36 sides a 20-pixel radius gets,
 * which is half a percent too little ink and a boundary a tenth of a
 * pixel inside where it belongs.  Pushing the vertices out by two
 * thirds of the sagitta is the correction, to first order, and it
 * costs no square root, which matters in the kernel.
 *
 * The sagitta is 1-cos(pi/k), and to the precision that matters that
 * is pi^2/2k^2; 323396 is that times 65536.  It does need the
 * sixteenth-bit scale: at ICOSSCALE the correction for 36 sides
 * rounds to 2 parts in 1024 where it wants 2.6, and a third of the
 * error comes straight back.
 */
static long
ellipseaxis(int a, int k)
{
	int fac;

	fac = 65536 + 2*(323396/(k*k))/3;
	return ((vlong)a*(ICOSSCALE/2)*fac) >> 16;	/* in 1/ICOSSCALE px */
}

static int
ellipsepoly(Point *pp, Point c, int a, int b, int k, int dir)
{
	int i, step, ic, is;
	long ax, bx;

	step = 360/k;
	ax = ellipseaxis(a, k);
	bx = ellipseaxis(b, k);
	for(i = 0; i < k; i++){
		icossin(i*step, &ic, &is);
		pp[i].x = c.x + ax*ic/ICOSSCALE;
		pp[i].y = c.y + bx*is/ICOSSCALE;
	}
	_memaawind(pp, k, dir);
	return k;
}

static int
ellipseaa(Memimage *dst, Point c, int a, int b, int t, Memimage *src, Point sp, int op)
{
	Point *pts, cfix;
	int cont[2], ncont, k, ao, bo, ai, bi, ok;

	if(a > 512 || b > 512 || t > 512)
		return 0;
	if(t < 0){
		ao = 2*a+1;
		bo = 2*b+1;
		ai = bi = 0;
	}else{
		ao = 2*(a+t)+1;
		bo = 2*(b+t)+1;
		ai = 2*(a-t)-1;
		bi = 2*(b-t)-1;
	}
	k = _memaasides(ao > bo? ao/2: bo/2);
	if((pts = malloc(2*k*sizeof(Point))) == nil)
		return 0;
	cfix.x = ICOSSCALE*c.x + ICOSSCALE/2;
	cfix.y = ICOSSCALE*c.y + ICOSSCALE/2;
	ncont = 0;
	cont[ncont++] = ellipsepoly(pts, cfix, ao, bo, k, 1);
	if(ai > 0 && bi > 0)
		cont[ncont++] = ellipsepoly(pts+k, cfix, ai, bi, k, -1);
	ok = _memfillpolyaa(dst, pts, cont, ncont, ~0, src,
		mulpt(sp, ICOSSCALE), 10, op);
	free(pts);
	return ok;
}

/*
 * Where the ray at polar angle theta meets the ellipse: the ellipse's
 * parameter there is not theta, because squashing a circle squashes
 * its angles, but tan t = (a/b) tan theta, so the parametric direction
 * is the direction of (b cos theta, a sin theta) -- which icossin2
 * gives without an arctangent.
 */
static void
raydir(int a, int b, int ic, int is, int *pc, int *ps)
{
	icossin2(b*ic, a*is, pc, ps);
}

/*
 * Is the ellipse point whose offset from the centre is (px, py) inside
 * the wedge between the rays at alpha and beta?  Two cross products:
 * counterclockwise of the first and clockwise of the second, or either
 * of those when the wedge is the reflex one.
 */
static int
inwedge(long px, long py, int ac, int as, int bc, int bs, int phi)
{
	long u, v;

	u = ac*py - as*px;
	v = bc*py - bs*px;
	if(phi <= 180)
		return u >= 0 && v <= 0;
	return u >= 0 || v <= 0;
}

static Point
arcpt(Point c, long ax, long by, int pc, int ps)
{
	Point p;

	p.x = c.x + ax*pc/ICOSSCALE;
	p.y = c.y + by*ps/ICOSSCALE;
	return p;
}

/*
 * Put the arc's boundary from the alpha ray to the beta ray into pp,
 * along the ellipse with corrected semiaxes (ax, by) and true ones
 * (a, b).  The vertices between the ends are the ones a whole ellipse
 * would have, so they keep the even spacing the sagitta correction
 * assumes; only the two at the ends are put where the rays fall.  The
 * ones inside the wedge are one contiguous run, the parameter being
 * monotonic in the angle, so the run is found once and followed.
 */
static int
arcside(Point *pp, Point c, int a, int b, long ax, long by, int k,
	int ac, int as, int bc, int bs, int phi)
{
	int i, j, step, np, start, pc, ps;

	step = 360/k;
	np = 0;
	raydir(a, b, ac, as, &pc, &ps);
	pp[np++] = arcpt(c, ax, by, pc, ps);

	/* where the run of vertices inside the wedge begins */
	start = -1;
	for(i = 0; i < k && start < 0; i++){
		icossin(i*step, &pc, &ps);
		if(!inwedge((long)a*pc, (long)b*ps, ac, as, bc, bs, phi))
			continue;
		icossin(((i+k-1)%k)*step, &pc, &ps);
		if(!inwedge((long)a*pc, (long)b*ps, ac, as, bc, bs, phi))
			start = i;
	}
	if(start < 0)
		start = 0;		/* all of them, or none */
	for(j = 0; j < k; j++){
		i = (start + j) % k;
		icossin(i*step, &pc, &ps);
		if(!inwedge((long)a*pc, (long)b*ps, ac, as, bc, bs, phi))
			break;
		pp[np++] = arcpt(c, ax, by, pc, ps);
	}
	raydir(a, b, bc, bs, &pc, &ps);
	pp[np++] = arcpt(c, ax, by, pc, ps);
	return np;
}

static void
reverse(Point *p, int n)
{
	Point t;
	int i;

	for(i = 0; i < n/2; i++){
		t = p[i];
		p[i] = p[n-1-i];
		p[n-1-i] = t;
	}
}

/*
 * An arc as one closed contour: out along the ray at alpha, round the
 * outer boundary, in along the ray at beta, and back round the inner
 * boundary -- or through the centre, for a filled sector.
 *
 * It used to be a mask: a wedge polygon and a whole ring, each drawn
 * into an image of the ellipse's bounding box, intersected by
 * multiplying their coverages, and composited through.  That cannot
 * get the two cuts right -- a pixel half covered by the ring and half
 * by the wedge is not a quarter covered by the arc -- and it cost
 * three images, three clears, two fills and two composites over the
 * whole box where this costs one polygon over the arc.
 */
int
_memarcaa(Memimage *dst, Point c, int a, int b, int t, Memimage *src,
	Point sp, int alpha, int beta, int phi, int op)
{
	Point *pts, cfix;
	int cont[1], k, ao, bo, ai, bi, ok, np, ac, as, bc, bs;
	long axo, byo, axi, byi;

	if(a > 512 || b > 512 || t > 512 || a <= 0 || b <= 0)
		return 0;
	if(t < 0){
		ao = 2*a+1;
		bo = 2*b+1;
		ai = bi = 0;
	}else{
		ao = 2*(a+t)+1;
		bo = 2*(b+t)+1;
		ai = 2*(a-t)-1;
		bi = 2*(b-t)-1;
	}
	k = _memaasides(ao > bo? ao/2: bo/2);
	if((pts = malloc((2*k + 8)*sizeof(Point))) == nil)
		return 0;
	axo = ellipseaxis(ao, k);
	byo = ellipseaxis(bo, k);
	axi = ellipseaxis(ai, k);
	byi = ellipseaxis(bi, k);
	cfix.x = ICOSSCALE*c.x + ICOSSCALE/2;
	cfix.y = ICOSSCALE*c.y + ICOSSCALE/2;
	icossin(alpha, &ac, &as);
	icossin(beta, &bc, &bs);

	np = arcside(pts, cfix, ao, bo, axo, byo, k, ac, as, bc, bs, phi);
	if(ai > 0 && bi > 0){
		/* the inner boundary closes the contour, so it runs back */
		ok = arcside(pts+np, cfix, ai, bi, axi, byi, k,
			ac, as, bc, bs, phi);
		reverse(pts+np, ok);
		np += ok;
	}else
		pts[np++] = cfix;
	cont[0] = np;
	_memaawind(pts, np, 1);
	ok = _memfillpolyaa(dst, pts, cont, 1, ~0, src,
		mulpt(sp, ICOSSCALE), 10, op);
	free(pts);
	return ok;
}

void
memellipse(Memimage *dst, Point c, int a, int b, int t, Memimage *src, Point sp, int aa, int op)
{
	State in, out;
	int y, inb, inx, outx, u;
	Param p;

	if(a < 0)
		a = -a;
	if(b < 0)
		b = -b;
	if(aa && _memaaok(dst, src, op) && ellipseaa(dst, c, a, b, t, src, sp, op))
		return;
	p.dst = dst;
	p.src = src;
	p.c = c;
	p.t = t;
	p.sp = subpt(sp, c);
	p.disc = nil;
	p.op = op;

	u = (t<<1)*(a-b);
	if((b<a && u>b*b) || (a<b && -u>a*a)) {
/*	if(b<a&&(t<<1)>b*b/a || a<b&&(t<<1)>a*a/b)	# very thick */
		bellipse(b, newstate(&in, a, b), &p);
		return;
	}

	if(t < 0) {
		inb = -1;
		newstate(&out, a, y = b);
	} else {	
		inb = b - t;
		newstate(&out, a+t, y = b+t);
	}
	if(t > 0)
		newstate(&in, a-t, inb);
	inx = 0;
	for( ; y>=0; y--) {
		outx = step(&out);
		if(y > inb) {
			erect(-outx, y, outx, y, &p);
			if(y != 0)
				erect(-outx, -y, outx, -y, &p);
			continue;
		}
		if(t > 0) {
			inx = step(&in);
			if(y == inb)
				inx = 0;
		} else if(inx > outx)
			inx = outx;
		erect(inx, y, outx, y, &p);
		if(y != 0)
			erect(inx, -y, outx, -y, &p);
		erect(-outx, y, -inx, y, &p);
		if(y != 0)
			erect(-outx, -y, -inx, -y, &p);
		inx = outx + 1;
	}
}

/*
 * a brushed ellipse
 */
static
void
bellipse(int y, State *s, Param *p)
{
	int t, ox, oy, x, nx;

	t = p->t;
	p->disc = allocmemimage(Rect(-t,-t,t+1,t+1), GREY1);
	if(p->disc == nil)
		return;
	memfillcolor(p->disc, DTransparent);
	memellipse(p->disc, ZP, t, t, -1, memopaque, ZP, 0, p->op);
	oy = y;
	ox = 0;
	nx = x = step(s);
	do {
		while(nx==x && y-->0)
			nx = step(s);
		y++;
		eline(-x,-oy,-ox, -y, p);
		eline(ox,-oy,  x, -y, p);
		eline(-x,  y,-ox, oy, p);
		eline(ox,  y,  x, oy, p);
		ox = x+1;
		x = nx;
		y--;
		oy = y;
	} while(oy > 0);
}

/*
 * a rectangle with closed (not half-open) coordinates expressed
 * relative to the center of the ellipse
 */
static
void
erect(int x0, int y0, int x1, int y1, Param *p)
{
	Rectangle r;

/*	print("R %d,%d %d,%d\n", x0, y0, x1, y1); */
	r = Rect(p->c.x+x0, p->c.y+y0, p->c.x+x1+1, p->c.y+y1+1);
	memdraw(p->dst, r, p->src, addpt(p->sp, r.min), memopaque, ZP, p->op);
}

/*
 * a brushed point similarly specified
 */
static
void
epoint(int x, int y, Param *p)
{
	Point p0;
	Rectangle r;

/*	print("P%d %d,%d\n", p->t, x, y); */
	p0 = Pt(p->c.x+x, p->c.y+y);
	r = Rpt(addpt(p0, p->disc->r.min), addpt(p0, p->disc->r.max));
	memdraw(p->dst, r, p->src, addpt(p->sp, r.min), p->disc, p->disc->r.min, p->op);
}

/* 
 * a brushed horizontal or vertical line similarly specified
 */
static
void
eline(int x0, int y0, int x1, int y1, Param *p)
{
/*	print("L%d %d,%d %d,%d\n", p->t, x0, y0, x1, y1); */
	if(x1 > x0+1)
		erect(x0+1, y0-p->t, x1-1, y1+p->t, p);
	else if(y1 > y0+1)
		erect(x0-p->t, y0+1, x1+p->t, y1-1, p);
	epoint(x0, y0, p);
	if(x1-x0 || y1-y0)
		epoint(x1, y1, p);
}
