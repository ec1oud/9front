/*
 * screen.c -- memimage/devdraw framebuffer console.
 *
 * A board's display driver programs the hardware and hands the
 * framebuffer and mode to screenfb(); screen.c owns the console, the
 * cached memimage and the copy into the framebuffer, written back
 * for the display.
 * The display hardware and its modes belong to the board driver
 * (k1/screenbpif3.c on the K1).
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"

#define	Image	IMAGE
#include <draw.h>
#include <memdraw.h>
#include <cursor.h>
#include "screen.h"

enum {
	Tabstop		= 4,
	Scroll		= 8,
};

Memimage *gscreen;
Screenops *screenops;

static uchar *fbraw;		/* framebuffer, cached */
static int fbstride;		/* its bytes per line */
static uvlong fbpa;		/* and its physical address */
static int fbw, fbh;		/* the mode the board programmed */

static Memimage *conscol;
static Memimage *back;
static Memsubfont *memdefont;

static Lock screenlock;

static Point	curpos;
static int	h, w;
static Rectangle window;

static void myscreenputs(char *s, int n);
static void screenputc(char *buf);
static void screenwin(void);
static void screeninit(void);

enum
{
	CMaccelerated,
	CMlinear,
};

static Cmdtab mousectlmsg[] =
{
	CMaccelerated,		"accelerated",		0,
	CMlinear,		"linear",		1,
};

void
mousectl(Cmdbuf *cb)
{
	Cmdtab *ct;

	ct = lookupcmd(cb, mousectlmsg, nelem(mousectlmsg));
	switch(ct->index){
	case CMaccelerated:
		mouseaccelerate(cb->nf == 1? 1: atoi(cb->f[1]));
		break;
	case CMlinear:
		mouseaccelerate(0);
		break;
	}
}

void
cursoron(void)
{
	swcursorhide(0);
	swcursordraw(mousexy());
}

void
cursoroff(void)
{
	swcursorhide(0);
}

void
setcursor(Cursor* curs)
{
	swcursorload(curs);
}

/*
 * Blanking would mean turning the display off, which is the board
 * driver's business; leave the picture up.
 */
void
blankscreen(int)
{
}

int
hwdraw(Memdrawparam *par)
{
	Memimage *dst, *src, *mask;
	uchar *scrd;

	if((dst = par->dst) == nil || dst->data == nil)
		return 0;
	if((src = par->src) && src->data == nil)
		src = nil;
	if((mask = par->mask) && mask->data == nil)
		mask = nil;

	scrd = gscreen->data->bdata;
	if(dst->data->bdata == scrd)
		swcursoravoid(par->r);
	if(src && src->data->bdata == scrd)
		swcursoravoid(par->sr);
	if(mask && mask->data->bdata == scrd)
		swcursoravoid(par->mr);

	return 0;
}

/*
 * Tilt turns the picture on a portrait monitor: the screen everyone draws
 * on is the rotated one, and flushmemscreen turns it back on the way to
 * the framebuffer, as the pc does.  Untilted, the flush is a straight
 * memmove and none of this is touched.
 */
static int tilt;
char *tiltstr[4] = {
	"none",
	"left",
	"inverted",
	"right",
};

static Point
tiltpt(int tilt, Point dim, Point p)
{
	switch(tilt&3){
	case 1:	return Pt(dim.y-p.y-1, p.x);
	case 2:	return Pt(dim.x-p.x-1, dim.y-p.y-1);
	case 3:	return Pt(p.y, dim.x-p.x-1);
	}
	return p;
}

static Rectangle
tiltrect(int tilt, Point dim, Rectangle r)
{
	switch(tilt&3){
	case 1:	return Rect(dim.y-r.max.y, r.min.x, dim.y-r.min.y, r.max.x);
	case 2:	return Rect(dim.x-r.max.x, dim.y-r.max.y, dim.x-r.min.x, dim.y-r.min.y);
	case 3:	return Rect(r.min.y, dim.x-r.max.x, r.max.y, dim.x-r.min.x);
	}
	return r;
}

static Point
tiltsize(int tilt, Point dim)
{
	return (tilt & 1) != 0 ? Pt(dim.y, dim.x) : dim;
}

int
screentilt(void)
{
	return tilt;
}

/*
 * Switch to a mode; called with drawlock held, or before there is one.
 * The board driver has already programmed the timing; this only sizes
 * the image everyone draws on.
 */
static char*
newscreen(int w, int h, int t)
{
	Memimage *new;

	new = allocmemimage(Rpt(ZP, tiltsize(t, Pt(w, h))), XRGB32);
	if(new == nil)
		return "no memory for screen";
	if(gscreen != nil)
		freememimage(gscreen);
	gscreen = new;
	tilt = t;
	if(screenputs == myscreenputs)
		screenwin();
	mouseresize();
	return nil;
}

char*
screenresize(int w, int h, int stride)
{
	char *e;
	int old;

	if(w <= 0 || h <= 0 || stride < w*4)
		return "bad mode";
	/*
	 * newscreen redraws the console and flushes it, so flushmemscreen
	 * must already use the new stride.  Put the old one back if the
	 * image could not be allocated.
	 */
	old = fbstride;
	fbstride = stride;
	if((e = newscreen(w, h, tilt)) != nil)
		fbstride = old;
	return e;
}

/*
 * Detailed timing descriptors, 18 bytes each.  base is the offset of
 * the first one in e; a slot whose pixel clock is zero is text.
 */
static int
dtdmodes(uchar *e, int base, int count, Mode *m, int max)
{
	uchar *d;
	int i, n, hblank, vblank;

	n = 0;
	for(i = 0; i < count && n < max; i++){
		d = e + base + 18*i;
		m[n].clock = (d[0] | d[1]<<8) * 10;
		if(m[n].clock == 0)
			continue;
		m[n].w = d[2] | (d[4] & 0xF0)<<4;
		hblank = d[3] | (d[4] & 0x0F)<<8;
		m[n].h = d[5] | (d[7] & 0xF0)<<4;
		vblank = d[6] | (d[7] & 0x0F)<<8;
		m[n].hfp = d[8] | (d[11] & 0xC0)<<2;
		m[n].hs = d[9] | (d[11] & 0x30)<<4;
		m[n].vfp = d[10]>>4 | (d[11] & 0x0C)<<2;
		m[n].vs = (d[10] & 0x0F) | (d[11] & 0x03)<<4;
		m[n].hbp = hblank - m[n].hfp - m[n].hs;
		m[n].vbp = vblank - m[n].vfp - m[n].vs;
		if(m[n].w <= 0 || m[n].h <= 0 || m[n].hbp < 0 || m[n].vbp < 0)
			continue;
		n++;
	}
	return n;
}

/*
 * The four detailed timings in the base block; the first is the
 * preferred mode.
 */
int
edidmodes(uchar *e, Mode *m, int max)
{
	if(e[0] != 0 || e[1] != 0xFF || e[7] != 0)
		return 0;
	return dtdmodes(e, 54, 4, m, max);
}

/*
 * The CEA-861 VICs this driver has PLL settings for.  4K@60 (VIC 97)
 * is normally advertised only as YCbCr 4:2:0; it is listed so a 4:4:4
 * attempt can be made with the same timing.
 */
typedef struct CeaVic CeaVic;
struct CeaVic
{
	int	vic;
	Mode	m;
};
static CeaVic ceavics[] = {
	{ 16,	{148500, 1920, 88, 44, 148, 1080, 4, 5, 36} },	/* 1080p60 */
	{ 31,	{148500, 1920, 528, 44, 148, 1080, 4, 5, 36} },	/* 1080p50 */
	{ 95,	{297000, 3840, 176, 88, 296, 2160, 8, 10, 72} },	/* 4K30 */
	{ 97,	{594000, 3840, 176, 88, 296, 2160, 8, 10, 72} },	/* 4K60 */
};

static int
samemode(Mode *a, Mode *b)
{
	return a->clock == b->clock && a->w == b->w && a->h == b->h
		&& a->hfp == b->hfp && a->hs == b->hs && a->hbp == b->hbp
		&& a->vfp == b->vfp && a->vs == b->vs && a->vbp == b->vbp;
}

static int
addmode(Mode *m, int n, int max, Mode *new)
{
	int i;

	for(i = 0; i < n; i++)
		if(samemode(&m[i], new))
			return n;
	if(n < max)
		m[n++] = *new;
	return n;
}

/*
 * The CEA extension's Video Data Block (tag 2) and YCbCr 4:2:0 Video
 * Data Block (extended tag 0x0E) carry short video descriptors.  Only
 * the VICs in ceavics[] are returned, plus any detailed timings in the
 * extension.  e points at the base block; n is the bytes available.
 */
int
edidcea(uchar *e, int n, Mode *m, int max)
{
	uchar *b, *end;
	int i, len, tag, vic, dtoff, count, nm;
	CeaVic *cm;

	if(n < 256 || e[0x80] != 0x02)
		return 0;
	dtoff = e[0x82];
	if(dtoff < 4 || dtoff > 127)
		return 0;
	nm = 0;
	end = e + 0x80 + dtoff;
	for(b = e + 0x84; b < end; ){
		tag = b[0] >> 5;
		len = b[0] & 0x1F;
		b++;
		if(b + len > end)
			break;
		if(tag == 2 || (tag == 7 && len >= 1 && b[0] == 0x0E)){
			for(i = tag == 2 ? 0 : 1; i < len; i++){
				vic = b[i] & 0x7F;
				for(cm = ceavics; cm < ceavics+nelem(ceavics); cm++)
					if(cm->vic == vic)
						nm = addmode(m, nm, max, &cm->m);
			}
		}
		b += len;
	}
	count = (128 - dtoff) / 18;
	if(count > 0 && nm < max)
		nm += dtdmodes(e + 0x80, dtoff, count, m + nm, max - nm);
	return nm;
}

/* none, left, inverted or right; called with drawlock held */
char*
screensettilt(char *name)
{
	int t;

	for(t = 0; t < nelem(tiltstr); t++)
		if(cistrcmp(name, tiltstr[t]) == 0)
			break;
	if(t == nelem(tiltstr))
		return "bad tilt";
	if(gscreen == nil)
		return "no screen";
	return newscreen(fbstride/4, tilt & 1? Dx(gscreen->r): Dy(gscreen->r), t);
}

/* a board's display driver hands its programmed framebuffer over here */
void
screenfb(uvlong pa, void *va, int w, int h, int stride)
{
	fbpa = pa;
	fbraw = va;
	fbw = w;
	fbh = h;
	fbstride = stride;
	screeninit();
}

static void
screeninit(void)
{
	int width, height, depth, stride;
	char *p;

	if(fbraw == nil){
		print("screeninit: no framebuffer\n");
		return;
	}

	width = fbw;
	height = fbh;
	depth = 32;
	stride = fbstride;

	memimageinit();

	if(gscreen == nil && (p = newscreen(width, height, tilt)) != nil){
		print("screeninit: %s\n", p);
		return;
	}
	if((p = getconf("tiltscreen")) != nil && (p = screensettilt(p)) != nil)
		print("screen: tiltscreen: %s\n", p);

	conf.monitor = 1;
	print("screen: %dx%dx%d stride %d at %#llux\n",
		width, height, depth, stride, fbpa);

	memdefont = getmemdefont();
	screenwin();
	myscreenputs(kmesg.buf, kmesg.n);
	screenputs = myscreenputs;
	swcursorinit();
}

void
flushmemscreen(Rectangle r)
{
	int n, spitch, dy;
	uchar *d, *d0, *s;

	if(gscreen == nil || fbraw == nil)
		return;
	if(!rectclip(&r, gscreen->r))
		return;

	if(tilt){
		Point size;
		Rectangle fr;
		ulong *sp, *dp;
		int incs, x;
		uchar *t0;

		size = gscreen->r.max;
		r = tiltrect(-tilt, size, r);
		fr = r;
		size = tiltsize(-tilt, size);
		sp = (ulong*)byteaddr(gscreen, tiltpt(tilt, size, r.min));
		incs = (ulong*)byteaddr(gscreen, tiltpt(tilt, size, Pt(r.min.x+1, r.min.y))) - sp;
		for(;;){
			dp = (ulong*)(fbraw + r.min.y*fbstride);
			for(x = r.min.x; x < r.max.x; x++, sp += incs)
				dp[x] = *sp;
			if(++r.min.y >= r.max.y)
				break;
			sp = (ulong*)byteaddr(gscreen, tiltpt(tilt, size, r.min));
		}
		t0 = fbraw + fr.min.y*fbstride + fr.min.x*sizeof(ulong);
		cachedwbse(t0, (Dy(fr)-1)*fbstride + Dx(fr)*sizeof(ulong));
		return;
	}

	/*
	 * The display does not snoop the caches: copy, then write back.
	 * Clean the whole rectangle once, not once per scanline; cacheop()
	 * disables interrupts and fences each time, which is costly at 4K.
	 */
	spitch = gscreen->width*sizeof(ulong);
	n = bytesperline(r, gscreen->depth);
	s = byteaddr(gscreen, r.min);
	d = fbraw + (r.min.y - gscreen->r.min.y)*fbstride
	    + (r.min.x - gscreen->r.min.x)*gscreen->depth/8;
	dy = Dy(r);
	if(n == spitch && fbstride == spitch){
		memmove(d, s, n*dy);
		cachedwbse(d, n*dy);
		return;
	}
	d0 = d;
	while(r.min.y++ < r.max.y){
		memmove(d, s, n);
		d += fbstride;
		s += spitch;
	}
	cachedwbse(d0, (dy-1)*fbstride + n);
}

Memdata*
attachscreen(Rectangle *r, ulong *chan, int *d, int *width, int *softscreen)
{
	if(gscreen == nil)
		return nil;

	*r = gscreen->r;
	*d = gscreen->depth;
	*chan = gscreen->chan;
	*width = gscreen->width;
	*softscreen = 1;

	gscreen->data->ref++;
	return gscreen->data;
}

void
getcolor(ulong p, ulong *pr, ulong *pg, ulong *pb)
{
	USED(p, pr, pg, pb);
}

int
setcolor(ulong p, ulong r, ulong g, ulong b)
{
	USED(p, r, g, b);
	return 0;
}

static void
myscreenputs(char *s, int n)
{
	int i;
	Rune r;
	char buf[4];

	if(!islo()) {
		/* don't deadlock trying to print in interrupt */
		if(!canlock(&screenlock))
			return;
	}
	else {
		while(!canlock(&screenlock))
			;
	}

	while(n > 0){
		i = chartorune(&r, s);
		if(i == 0){
			s++;
			--n;
			continue;
		}
		memmove(buf, s, i);
		buf[i] = 0;
		n -= i;
		s += i;
		screenputc(buf);
	}
	unlock(&screenlock);
}

static void
screenwin(void)
{
	char *greet;
	Memimage *orange;
	Point p, q;
	Rectangle r;

	back = memblack;
	conscol = memwhite;

	orange = allocmemimage(Rect(0, 0, 1, 1), RGB16);
	orange->flags |= Frepl;
	orange->clipr = gscreen->r;
	orange->data->bdata[0] = 0x40;		/* magic: colour? */
	orange->data->bdata[1] = 0xfd;		/* magic: colour? */

	w = memdefont->info[' '].width;
	h = memdefont->height;

	r = gscreen->r;
	memimagedraw(gscreen, r, memwhite, ZP, memopaque, ZP, S);
	window = insetrect(r, 4);
	memimagedraw(gscreen, window, memblack, ZP, memopaque, ZP, S);

	memimagedraw(gscreen, Rect(window.min.x, window.min.y,
		window.max.x, window.min.y + h + 5 + 6), orange, ZP, nil, ZP, S);

	freememimage(orange);
	window = insetrect(window, 5);

	greet = " Plan 9 Console ";
	p = addpt(window.min, Pt(10, 0));
	q = memsubfontwidth(memdefont, greet);
	USED(q);
	memimagestring(gscreen, p, conscol, ZP, memdefont, greet);
	flushmemscreen(r);
	window.min.y += h + 6;
	curpos = window.min;
	window.max.y = window.min.y + ((window.max.y - window.min.y) / h) * h;
}

static void
scroll(void)
{
	int o;
	Point p;
	Rectangle r;

	o = Scroll*h;
	r = Rpt(window.min, Pt(window.max.x, window.max.y-o));
	p = Pt(window.min.x, window.min.y+o);
	memimagedraw(gscreen, r, gscreen, p, nil, p, S);
	flushmemscreen(r);
	r = Rpt(Pt(window.min.x, window.max.y-o), window.max);
	memimagedraw(gscreen, r, back, ZP, nil, ZP, S);
	flushmemscreen(r);

	curpos.y -= o;
}

static void
screenputc(char *buf)
{
	int w;
	uint pos;
	Point p;
	Rectangle r;
	static int *xp;
	static int xbuf[256];

	if (xp < xbuf || xp >= &xbuf[nelem(xbuf)])
		xp = xbuf;

	switch (buf[0]) {
	case '\n':
		if (curpos.y + h >= window.max.y)
			scroll();
		curpos.y += h;
		screenputc("\r");
		break;
	case '\r':
		xp = xbuf;
		curpos.x = window.min.x;
		break;
	case '\t':
		p = memsubfontwidth(memdefont, " ");
		w = p.x;
		if (curpos.x >= window.max.x - Tabstop * w)
			screenputc("\n");

		pos = (curpos.x - window.min.x) / w;
		pos = Tabstop - pos % Tabstop;
		*xp++ = curpos.x;
		r = Rect(curpos.x, curpos.y, curpos.x + pos * w, curpos.y + h);
		memimagedraw(gscreen, r, back, back->r.min, nil, back->r.min, S);
		flushmemscreen(r);
		curpos.x += pos * w;
		break;
	case '\b':
		if (xp <= xbuf)
			break;
		xp--;
		r = Rect(*xp, curpos.y, curpos.x, curpos.y + h);
		memimagedraw(gscreen, r, back, back->r.min, nil, back->r.min, S);
		flushmemscreen(r);
		curpos.x = *xp;
		break;
	case '\0':
		break;
	default:
		p = memsubfontwidth(memdefont, buf);
		w = p.x;

		if (curpos.x >= window.max.x - w)
			screenputc("\n");

		*xp++ = curpos.x;
		r = Rect(curpos.x, curpos.y, curpos.x + w, curpos.y + h);
		memimagedraw(gscreen, r, back, back->r.min, nil, back->r.min, S);
		memimagestring(gscreen, curpos, conscol, ZP, memdefont, buf);
		flushmemscreen(r);
		curpos.x += w;
		break;
	}
}
