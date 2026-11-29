/*
 * A window onto the K1's display hardware for finding out how it works.
 *
 * The Saturn DPU at 0xc0440000 and the HDMI transmitter at 0xc0400500 have
 * no register documentation (see screen.c), so the only way to learn to set
 * a mode or catch a frame interrupt is to watch and poke the live hardware.
 * This file exposes the two register windows as #P/dpu, one 32-bit register
 * per four bytes of file offset, and #P/dpuctl to choose the window, count
 * interrupts and lift the guard rails.  It is a debugging aid: nothing is
 * registered unless plan9.ini says *dpudebug=1, and userspace does the rest.
 *
 * Two things here have already cost reboots.  Reading either window while
 * its block is unclocked does not fault, it hangs the bus until the
 * watchdog fires; so the files only appear when the firmware left HDMI
 * running (the DTB framebuffer reservation) and the documented HDMI clock,
 * reset and power-island controls (K1 UM 9.2.4.2.30, 9.9.4.9.17) agree the
 * block is up.  And a half-programmed pixel PLL stops the pipeline until the
 * next reboot; so a few registers observed to be dangerous -- the layer block
 * the firmware is scanning out from, and the HDMI PLL -- refuse writes until
 * "unsafe on" is written to the ctl file.
 *
 * What has been learned is recorded below as it is confirmed, each entry
 * observed on the running hardware.
 *
 *	saturn +0x056c		commit: the register file is a shadow, and
 *				writing 1 here (it clears itself) makes the
 *				hardware take everything written since the last
 *				commit.  +0x0560 bit 0 is the pipeline enable.
 *	saturn +0x0910		interrupt enable; bit 1 is the frame interrupt
 *				(irq 139 at the frame rate), bit 4 fires once
 *				per commit.  Needs a commit to take effect.
 *	saturn +0x0938		interrupt status, write 1 to clear
 *	saturn +0xd00..+0xdff	layer block the firmware uses; +0xa0 scanout
 *				address, +0xb8 stride, +0xbc height<<16|width,
 *				+0xc4 the same less one (screen.c uses these)
 *	saturn +0x18000		output timing block: +0x00, +0x04 and +0x8c
 *				height<<16|width; +0x80 hbp<<16|hfp; +0x84
 *				vbp<<16|vfp; +0x88 vsync<<16|hsync with bit 12
 *				of each half set for 1080p (polarity?);
 *				+0x3c..+0x7c a dither matrix.  Nothing here
 *				takes effect until the commit above.
 *	saturn +0x180c8, +0x180cc	current raster position, line in the low
 *				half and pixel in the high half: a frame clock
 *				you can poll.
 *	saturn +0x0a54, +0x4e40, +0x0360	status words that react to a
 *				bad timing write; +0x0360 bit 0x20 stays set.
 *	hdmi +0x28, +0x34	0x1c208000 and 0x4d with 8 bits per colour;
 *				no timing lives in the hdmi window at all, the
 *				transmitter takes it from the DPU
 *	hdmi +0xe8/+0xec/+0xf0	PLL; a partial write hangs the pipeline
 *	irq 136			hdmi_irq[1], asserted continuously (the plic
 *				masks it as a storm)
 */
#include "u.h"
#include "../port/lib.h"
#include "../port/error.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "k1fns.h"
#include "io.h"

enum {
	Wdpu,
	Whdmi,
	Wfb,
	Nwin,

	SaturnPhys	= 0xC0440000ull,
	SaturnSize	= 0x40000,
	SaturnSafe	= 0x2A000,	/* as far as screen.c's probe has ever read */
	HdmiPhys	= 0xC0400500ull,
	HdmiSize	= 0x200,

	ApmuPhys	= 0xD4282800ull,
	ApmuSize	= 0x400,
	HdmiClkRes	= 0x1B8,	/* UM 9.2.4.2.30 */
	 MclkEn		= 1<<0,
	 MclkReset	= 1<<9,		/* 0 = held in reset */
	PwrHdmi		= 0x3F4,	/* UM 9.9.4.9.17 */
	 AutoOn		= 1<<0,		/* island requested on ... */
	 Isob		= 1<<1,		/* 1 = isolation off, island active */
	 HwMode		= 1<<4,		/* ... and hardware sequences it (what u-boot leaves) */

	Nirq		= 8,
	HpdPin		= 89,		/* HDMI_TX_PDP on the BPI-F3, function 1 */
};

typedef struct Win Win;
struct Win
{
	char	*name;
	uvlong	phys;
	ulong	size;		/* of the block */
	ulong	limit;		/* how far we let userspace go */
	uchar	*va;
};

typedef struct Irq Irq;
struct Irq
{
	int	irq;
	ulong	count;
	uvlong	last;		/* cycles at the last interrupt */
	uvlong	period;		/* cycles between the last two */
	long	ack;		/* register to write back to itself, or -1 */
	ulong	status;		/* what it read there on the last interrupt */
};

static Win win[Nwin] = {
	{ "dpu", SaturnPhys, SaturnSize, SaturnSafe },	/* Wdpu */
	{ "hdmi", HdmiPhys, HdmiSize, HdmiSize },	/* Whdmi */
	{ "fb", 0, 0, 0 },				/* Wfb: the firmware framebuffer reservation */
};
static int cur = Wdpu;
static int unsafe;
static Irq irqs[Nirq];
static ulong hdmiclk, hdmipwr;
static ulong firstirq[32];	/* +0x900..+0x97c as seen by the first interrupt */
static int gotfirst;
static Lock dpulock;

static ulong
rd(Win *w, ulong off)
{
	return *(ulong*)(w->va + off);
}

static void
wr(Win *w, ulong off, ulong v)
{
	*(ulong*)(w->va + off) = v;
	coherence();
	rd(w, off);		/* posted writes: make it land now */
}

/* registers that take the picture down if written blind */
static int
guarded(Win *w, ulong off)
{
	if(w == &win[Wdpu])
		return off >= 0xD00 && off < 0xE00;
	return off == 0xE8 || off == 0xEC || off == 0xF0;
}

static void
checkrange(Win *w, vlong off, long n)
{
	if(off < 0 || (off & 3) || (n & 3))
		error(Ebadarg);
	if(off + n > w->limit)
		error(Ebadarg);
}

static long
dpuread(Chan*, void *a, long n, vlong off)
{
	Win *w;
	uchar *p;
	ulong v;
	long i;

	w = &win[cur];
	if(off >= w->limit)
		return 0;
	if(off + n > w->limit)
		n = w->limit - off;
	checkrange(w, off, n);
	p = a;
	for(i = 0; i < n; i += 4){
		v = rd(w, off + i);
		memmove(p + i, &v, 4);
	}
	return n;
}

static long
dpuwrite(Chan*, void *a, long n, vlong off)
{
	Win *w;
	uchar *p;
	ulong v;
	long i;

	w = &win[cur];
	checkrange(w, off, n);
	if(!unsafe)
		for(i = 0; i < n; i += 4)
			if(guarded(w, off + i))
				error("guarded register; write 'unsafe on' to dpuctl first");
	p = a;
	for(i = 0; i < n; i += 4){
		memmove(&v, p + i, 4);
		wr(w, off + i, v);
	}
	return n;
}

static void
dpuintr(Ureg*, void *a)
{
	Irq *ip;
	uvlong t;

	int i;

	ip = a;
	cycles(&t);
	ip->period = t - ip->last;
	ip->last = t;
	ip->count++;
	if(!gotfirst){
		/* catch the status bits before anyone clears them */
		for(i = 0; i < nelem(firstirq); i++)
			firstirq[i] = rd(&win[Wdpu], 0x900 + 4*i);
		gotfirst = 1;
	}
	if(ip->ack >= 0){
		/* write-1-to-clear guess: hand the status bits straight back */
		ip->status = rd(&win[Wdpu], ip->ack);
		wr(&win[Wdpu], ip->ack, ip->status);
	}
}

static long
dpuctlread(Chan*, void *a, long n, vlong off)
{
	char *s, *e, buf[1024];
	Win *w;
	int i;

	w = &win[cur];
	s = buf;
	e = buf + sizeof buf;
	s = seprint(s, e, "window %s %#llux limit %#lux\n", w->name, w->phys, w->limit);
	s = seprint(s, e, "unsafe %s\n", unsafe? "on": "off");
	s = seprint(s, e, "hdmiclk %#lux hdmipwr %#lux\n", hdmiclk, hdmipwr);
	s = seprint(s, e, "hpd %d\n", k1gpioin(HpdPin));
	for(i = 86; i <= 89; i++)
		s = seprint(s, e, "gpio%d mfpr %#lux level %d\n", i, k1mfpr(i), k1gpioin(i));
	for(i = 0; i < Nirq; i++)
		if(irqs[i].irq != 0)
			s = seprint(s, e, "irq %d count %lud period %llud ack %ld status %#lux\n",
				irqs[i].irq, irqs[i].count, irqs[i].period,
				irqs[i].ack, irqs[i].status);
	if(gotfirst){
		s = seprint(s, e, "firstirq");
		for(i = 0; i < nelem(firstirq); i++)
			s = seprint(s, e, " %lux", firstirq[i]);
		s = seprint(s, e, "\n");
	}
	USED(s);
	return readstr(off, a, n, buf);
}

enum {
	CMwindow,
	CMlimit,
	CMunsafe,
	CMirq,
	CMhpd,
	CMddc,
};

static Cmdtab dpucmd[] = {
	CMwindow,	"window",	2,
	CMlimit,	"limit",	2,
	CMunsafe,	"unsafe",	2,
	CMirq,		"irq",		0,
	CMhpd,		"hpd",		2,
	CMddc,		"ddc",		1,
};

static long
dpuctlwrite(Chan*, void *a, long n, vlong)
{
	Cmdbuf *cb;
	Cmdtab *ct;
	Irq *ip;
	ulong v;
	int i, af;

	cb = parsecmd(a, n);
	if(waserror()){
		free(cb);
		nexterror();
	}
	ct = lookupcmd(cb, dpucmd, nelem(dpucmd));
	switch(ct->index){
	case CMwindow:
		for(i = 0; i < Nwin; i++)
			if(cistrcmp(cb->f[1], win[i].name) == 0)
				break;
		if(i == Nwin)
			error(Ebadarg);
		cur = i;
		break;
	case CMlimit:
		v = strtoul(cb->f[1], nil, 0);
		if(v == 0 || v > win[cur].size)
			error(Ebadarg);
		win[cur].limit = v & ~3;
		break;
	case CMunsafe:
		unsafe = cistrcmp(cb->f[1], "on") == 0;
		break;
	case CMirq:
		/*
		 * Count an interrupt source, optionally acknowledging it by
		 * writing a status register back to itself.  Without the ack
		 * the source storms and the PLIC code masks it for good.
		 */
		if(cb->nf < 2)
			error(Ebadarg);
		v = strtoul(cb->f[1], nil, 0);
		if(v == 0)
			error(Ebadarg);
		ip = nil;
		for(i = 0; i < Nirq; i++){
			if(irqs[i].irq == v)
				ip = &irqs[i];
		}
		if(ip != nil){
			/* already counting: just change the ack register */
			ip->ack = cb->nf > 2? strtol(cb->f[2], nil, 0): -1;
			break;
		}
		for(i = 0; i < Nirq; i++)
			if(irqs[i].irq == 0){
				ip = &irqs[i];
				break;
			}
		if(ip == nil)
			error("no free slot");
		ip->ack = cb->nf > 2? strtol(cb->f[2], nil, 0): -1;
		if(ip->ack >= 0 && (ip->ack & 3 || ip->ack >= win[Wdpu].size))
			error(Ebadarg);
		ip->irq = v;
		intrenable(v, dpuintr, ip, BUSUNKNOWN, "dpu");
		break;
	case CMddc:
		/*
		 * Wiggle the DDC pads by hand and say what the GPIO unit sees
		 * at each step; for finding out why the ddc bus is silent.
		 */
		for(i = 86; i <= 87; i++){
			k1gpiorelease(i);
			af = k1pinmux(i, 0);
			print("dpu: gpio%d af %d->0 mfpr %#lux level %d\n",
				i, af, k1mfpr(i), k1gpioin(i));
			k1gpioout(i, 0);
			microdelay(10);
			print("dpu: gpio%d driven low, level %d\n", i, k1gpioin(i));
			k1gpiorelease(i);
			microdelay(10);
			print("dpu: gpio%d released, level %d\n", i, k1gpioin(i));
			if(af >= 0)
				k1pinmux(i, af);
			print("dpu: gpio%d restored mfpr %#lux level %d\n", i, k1mfpr(i), k1gpioin(i));
		}
		break;
	case CMhpd:
		/*
		 * "hpd mux" reads the hot-plug pad through the GPIO unit by
		 * borrowing it from the HDMI block for a moment; the plain
		 * level in the ctl read does not switch the mux.
		 */
		if(cistrcmp(cb->f[1], "mux") != 0)
			error(Ebadarg);
		k1gpiorelease(HpdPin);
		af = k1pinmux(HpdPin, 0);
		microdelay(10);
		v = k1gpioin(HpdPin);
		if(af >= 0)
			k1pinmux(HpdPin, af);
		print("dpu: hpd via gpio %lud\n", v);
		break;
	}
	poperror();
	free(cb);
	return n;
}

void
dpuinit(void)
{
	uvlong b, s;
	uchar *apmu;
	int i;

	if(getconf("*dpudebug") == nil)
		return;
	if(!dtbsocmatch("spacemit,k1") || dtbframebuffer(&b, &s) < 0){
		print("dpu: no k1 display; not enabled\n");
		return;
	}
	apmu = vmap(ApmuPhys, ApmuSize);
	if(apmu == nil)
		return;
	hdmiclk = *(ulong*)(apmu + HdmiClkRes);
	hdmipwr = *(ulong*)(apmu + PwrHdmi);
	vunmap(apmu, ApmuSize);
	if((hdmiclk & (MclkEn|MclkReset)) != (MclkEn|MclkReset)
	|| ((hdmipwr & Isob) == 0 && (hdmipwr & (HwMode|AutoOn)) != (HwMode|AutoOn))){
		print("dpu: hdmi block down (clk %#lux pwr %#lux); not enabled\n",
			hdmiclk, hdmipwr);
		return;
	}
	/*
	 * The reservation itself, through an uncached device mapping, so
	 * what is really in DRAM can be read and written independently of
	 * both the CPU's own framebuffer mapping and the display's fetch.
	 */
	win[Wfb].phys = b;
	win[Wfb].size = win[Wfb].limit = s;
	for(i = 0; i < Nwin; i++){
		win[i].va = vmap(win[i].phys, win[i].size);
		if(win[i].va == nil){
			print("dpu: can't map %s\n", win[i].name);
			return;
		}
	}
	print("dpu: hdmiclk %#lux hdmipwr %#lux; #P/dpu enabled\n", hdmiclk, hdmipwr);
	/* a debugging aid, present only by request; hence world-writable */
	addarchfile("dpu", 0666, dpuread, dpuwrite);
	addarchfile("dpuctl", 0666, dpuctlread, dpuctlwrite);
}
