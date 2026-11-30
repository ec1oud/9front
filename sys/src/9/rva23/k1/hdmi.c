/*
 * Setting a display mode on the K1's HDMI output.
 *
 * Nothing here comes from documentation; the Saturn DPU and the HDMI
 * transmitter have none.  Every register and every rule below was found by
 * watching the running hardware through #P/dpu (dpu.c): snapshots of the
 * firmware's 1080p state, eighteen other programmed modes, and experiments
 * confirmed with a frame counter and a capture card.
 *
 * The DPU's register file is a shadow: writes sit there until 1 is written
 * to the commit register, which clears itself.  A mode is the output timing
 * block at +0x18000, the layer block the firmware scans out from at +0xd00,
 * the composer size at +0x4c00, and the transmitter's pixel PLL.  The PLL
 * is a 24 MHz fractional-N: the serial bit clock is ten times the pixel
 * clock at 8 bits per colour, multiplied up by 1, 2, 4 or 8 to keep the
 * VCO between about 1350 and 2700 MHz.  The three PLL words are the
 * fraction, the integer plus a VCO band code, and an output range code;
 * the model reproduces all twenty observed settings exactly.
 *
 * Sync polarity is not in any of these registers -- the timing words are
 * identical for modes with positive and negative sync -- and every monitor
 * tried accepted every mode regardless.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../screenmode.h"
#include "k1screen.h"

enum {
	SaturnPhys	= 0xC0440000ull,
	SaturnSize	= 0x2A000,
	HdmiPhys	= 0xC0400500ull,
	HdmiSize	= 0x200,

	/* saturn */
	Commit		= 0x056C,	/* write 1; clears itself */
	Pipectl		= 0x0560,	/* bit 0: pipeline enable */
	 Pipeon		= 1<<0,
	Layer		= 0x0D00,	/* the block the firmware uses */
	 Lbase		= 0xA0,
	 Lstride	= 0xB8,
	 Lsize		= 0xBC,		/* height<<16 | width */
	 Lmax		= 0xC4,		/* the same, less one each */
	Compctl		= 0x4C00,	/* width/16 << 12, bit 0 enable */
	 Compwshift	= 12,
	 Compwmask	= 0x1FF<<Compwshift,
	Compheight	= 0x4C04,
	Compwmax	= 0x4C4C,	/* (width-1)<<16 */
	Comphmax	= 0x4C50,
	Timing		= 0x18000,
	 Tsize0		= 0x00,		/* height<<16 | width, three copies */
	 Tsize1		= 0x04,
	 Tsize2		= 0x8C,
	 Thporch	= 0x80,		/* back<<16 | front */
	 Tvporch	= 0x84,
	 Tsync		= 0x88,		/* vsync<<16 | hsync, bit 12 of each half set */
	 Tsyncflag	= 0x10001000,

	/* hdmi */
	Pllfrac		= 0xE8,
	Pllint		= 0xEC,
	Pllrange	= 0xF0,

	Refkhz		= 24000,
	Maxclock	= 148500,	/* kHz; the manual's 1920x1080@60 ceiling */
};

static uchar *saturn;
static uchar *hdmi;

Mode hdmimode;			/* what is on the wire now; clock 0 if unknown */
static ulong frames;		/* frame interrupt count */
static Rendez framer;
static int blanked;

enum {
	Intenable	= 0x0910,	/* bit 1: frame interrupt */
	 Intframe	= 1<<1,
	Intstatus	= 0x0938,	/* write 1 to clear */
	Frameirq	= 139,		/* hdmi_dpu_onl2 (K1 UM 7, DTB port@c0440000) */
};

static ulong
rd(uchar *b, ulong off)
{
	return *(ulong*)(b + off);
}

static void
wr(uchar *b, ulong off, ulong v)
{
	*(ulong*)(b + off) = v;
	coherence();
	rd(b, off);
}

/*
 * The VCO band code, a lookup by frequency.  Above 1700 MHz the
 * observations pin the boundaries down well; below it there are only
 * three points, so modes are steered away from there where possible.
 */
static int
vcoband(int vcomhz)
{
	static int bound[] = { 1796, 2037, 2278, 2519 };
	int i;

	if(vcomhz < 1700)
		return 12 + (vcomhz - 1350)/130;
	for(i = 0; i < nelem(bound); i++)
		if(vcomhz < bound[i])
			return i;
	return 4;
}

/* the three PLL words for a pixel clock in kHz, 8 bits per colour */
static void
pllwords(int clock, ulong *frac, ulong *ival, ulong *range)
{
	vlong bitclk, vco, fr;
	int m, n, band, k, tmdsmhz;

	bitclk = (vlong)clock * 10;
	if(bitclk >= 1350000)
		m = 1;
	else if(bitclk >= 675000)
		m = 2;
	else if(bitclk >= 350000)
		m = 4;
	else
		m = 8;
	vco = bitclk * m;
	n = (vco + Refkhz/2) / Refkhz;
	fr = ((vco << 19) + Refkhz/2) / Refkhz - ((vlong)n << 19);
	*frac = 0x20200000 | (fr & 0x1FFFFF);
	band = vcoband(vco / 1000);
	*ival = 0x508D4000 | (band >> 3 & 1) << 20 | (band & 7) << 8 | n;
	tmdsmhz = clock / 1000;
	if(tmdsmhz >= 160)
		k = 0;
	else if(tmdsmhz >= 85)
		k = 1;
	else if(tmdsmhz >= 42)
		k = 2;
	else
		k = 3;
	*range = 0x801 | k << 5;
}

static int
mapped(void)
{
	if(saturn == nil){
		saturn = vmap(SaturnPhys, SaturnSize);
		hdmi = vmap(HdmiPhys, HdmiSize);
		if(saturn == nil || hdmi == nil)
			return 0;
	}
	return 1;
}

static void
frameintr(Ureg*, void*)
{
	ulong st;

	st = rd(saturn, Intstatus);
	wr(saturn, Intstatus, st);
	if(st & Intframe){
		frames++;
		wakeup(&framer);
	}
}

/* count frames; the interrupt enable is shadowed like everything else */
void
hdmiframeon(void)
{
	static int on;

	if(on || !mapped())
		return;
	on = 1;
	intrenable(Frameirq, frameintr, nil, BUSUNKNOWN, "hdmi");
	wr(saturn, Intenable, rd(saturn, Intenable) | Intframe);
	wr(saturn, Commit, 1);
}

ulong
hdmiframes(void)
{
	return frames;
}

static int
newframe(void *a)
{
	return frames != *(ulong*)a;
}

/* sleep until the next frame starts; a no-op without the interrupt */
void
hdmiwaitframe(void)
{
	ulong f;

	f = frames;
	tsleep(&framer, newframe, &f, 40);
}

/* stop or restart the pipeline; the transmitter drops the picture with it */
void
hdmiblank(int blank)
{
	ulong v;

	if(!mapped())
		return;
	v = rd(saturn, Pipectl);
	if(blank)
		v &= ~Pipeon;
	else
		v |= Pipeon;
	wr(saturn, Pipectl, v);
	wr(saturn, Commit, 1);
	blanked = blank;
}

int
hdmiblanked(void)
{
	return blanked;
}

/*
 * Program the mode with the framebuffer at fbaddr, width*4 bytes a line.
 * The pipeline is stopped around the change, and each step is committed
 * separately.
 */
int
hdmiclockok(int clock)
{
	return clock > 0 && clock <= Maxclock;
}

/*
 * The VCO prescaler is chosen by pllwords() but not stored, so recover
 * it from the TMDS range code and confirm the result against the frame
 * rate the timing registers imply.
 */
static int
pllclock(ulong frac, ulong ival, ulong range, int htotal, int vtotal,
	int *clockp)
{
	vlong vco, bitclk, fr, refresh;
	int i, mdiv, clock, k, found;

	/* the fraction is signed: pllwords() rounds the integer divider */
	fr = frac & 0x1FFFFF;
	if(fr & (1<<20))
		fr -= 1<<21;
	vco = (((vlong)(ival & 0xFF)) << 19) + fr;
	vco = (vco * Refkhz + (1<<18)) >> 19;
	k = (range>>5) & 3;
	found = 0;
	for(i = 0; i < 4; i++){
		mdiv = 1<<i;
		clock = vco / (10 * mdiv);
		if(clock <= 0)
			continue;
		bitclk = (vlong)clock * 10;
		if((bitclk >= 1350000 ? 1 : bitclk >= 675000 ? 2
		  : bitclk >= 350000 ? 4 : 8) != mdiv)
			continue;
		if((clock/1000 >= 160 ? 0 : clock/1000 >= 85 ? 1
		  : clock/1000 >= 42 ? 2 : 3) != k)
			continue;
		refresh = (vlong)clock * 1000 / ((vlong)htotal * vtotal);
		if(refresh < 20 || refresh > 200)
			continue;
		*clockp = clock;
		found++;
	}
	return found > 0 ? 0 : -1;
}

/*
 * Read the timing on the wire back out of the DPU and HDMI PLL, for
 * taking over a mode the firmware left running.
 */
int
hdmireadmode(Mode *m)
{
	ulong size, hporch, vporch, sync;
	int htotal, vtotal;

	if(!mapped())
		return -1;
	size = rd(saturn, Timing+Tsize0);
	hporch = rd(saturn, Timing+Thporch);
	vporch = rd(saturn, Timing+Tvporch);
	sync = rd(saturn, Timing+Tsync);

	m->w = size & 0xFFFF;
	m->h = size >> 16;
	m->hfp = hporch & 0xFFFF;
	m->hbp = hporch >> 16;
	m->vfp = vporch & 0xFFFF;
	m->vbp = vporch >> 16;
	m->hs = sync & 0xFFF;
	m->vs = (sync>>16) & 0xFFF;
	m->clock = 0;
	if(m->w <= 0 || m->h <= 0 || m->hs <= 0 || m->vs <= 0)
		return -1;

	htotal = m->w + m->hfp + m->hs + m->hbp;
	vtotal = m->h + m->vfp + m->vs + m->vbp;
	return pllclock(rd(hdmi, Pllfrac), rd(hdmi, Pllint),
		rd(hdmi, Pllrange), htotal, vtotal, &m->clock);
}

int
hdmisetmode(Mode *m, uvlong fbaddr)
{
	ulong frac, ival, range, v;

	if(!hdmiclockok(m->clock) || m->w <= 0 || m->h <= 0
	|| m->hfp < 0 || m->hs <= 0 || m->hbp < 0 || m->vfp < 0 || m->vs <= 0 || m->vbp < 0)
		return -1;
	if(!mapped())
		return -1;
	pllwords(m->clock, &frac, &ival, &range);

	v = rd(saturn, Pipectl);
	wr(saturn, Pipectl, v & ~Pipeon);
	wr(saturn, Commit, 1);
	delay(20);

	wr(hdmi, Pllfrac, frac);
	wr(hdmi, Pllint, ival);
	wr(hdmi, Pllrange, range);

	v = (ulong)m->h<<16 | m->w;
	wr(saturn, Timing+Tsize0, v);
	wr(saturn, Timing+Tsize1, v);
	wr(saturn, Timing+Tsize2, v);
	wr(saturn, Timing+Thporch, (ulong)m->hbp<<16 | m->hfp);
	wr(saturn, Timing+Tvporch, (ulong)m->vbp<<16 | m->vfp);
	wr(saturn, Timing+Tsync, Tsyncflag | (ulong)m->vs<<16 | m->hs);
	wr(saturn, Layer+Lbase, fbaddr);
	wr(saturn, Layer+Lstride, m->w*4);
	wr(saturn, Layer+Lsize, v);
	wr(saturn, Layer+Lmax, (ulong)(m->h-1)<<16 | (m->w-1));
	/*
	 * The composer wants the width again here, in units of 16 pixels.
	 * Left at the firmware's 120 with a 1024-pixel mode the picture came
	 * out stretched and repeated; left at 64 with a 1920-pixel mode only
	 * the top half of the screen appeared.
	 */
	wr(saturn, Compctl, (rd(saturn, Compctl) & ~Compwmask) | (m->w/16)<<Compwshift);
	wr(saturn, Compheight, m->h);
	wr(saturn, Compwmax, (ulong)(m->w-1)<<16);
	wr(saturn, Comphmax, m->h-1);
	wr(saturn, Commit, 1);
	delay(20);

	wr(saturn, Pipectl, rd(saturn, Pipectl) | Pipeon);
	wr(saturn, Commit, 1);
	blanked = 0;
	hdmimode = *m;
	print("hdmi: %dx%d %d kHz, pll %#lux %#lux %#lux\n",
		m->w, m->h, m->clock, frac, ival, range);
	return 0;
}
