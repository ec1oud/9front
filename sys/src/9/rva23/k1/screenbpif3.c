/*
 * SpacemiT K1 BPI-F3 HDMI display.
 *
 * u-boot brings the Saturn DPU and the HDMI transmitter up, leaves them
 * scanning out, and reserves the framebuffer in the device tree.  Take
 * that framebuffer over, read the mode back from the DPU, and ask the
 * monitor for its preferred mode when it differs from the firmware's.
 * The GPIO unit is needed to bit-bang the DDC lines for the EDID;
 * dpuinit() adds register windows for watching the display when
 * *dpudebug is set.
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
#include "../screen.h"
#include "k1fns.h"
#include "k1screen.h"

enum {
	/* Saturn DPU, undocumented; offsets read off a running display */
	DpuPhys		= 0xC0440000ull,
	DpuSize		= 0x2A000,
	Dpulayer	= 0xA00,	/* first layer block */
	Dpunlayer	= 5,
	Dpulayersz	= 0x100,
	 Lbase		= 0xA0,		/* scanout address */
	 Lstride	= 0xB8,		/* bytes per line */
	 Lsize		= 0xBC,		/* height<<16 | width */
	 Lmax		= 0xC4,		/* (height-1)<<16 | (width-1) */
};

static uchar edid[256];
static int haveedid;
static Mode modes[8];
static int nmodes;
static uvlong fbbase, fbavail;	/* the framebuffer and the room after it */

static ulong
rd(uchar *b, int off)
{
	return *(ulong*)(b + off);
}

/*
 * Ask the display what it is scanning out.
 *
 * The Saturn has five layer blocks a page apart.  The firmware programs one
 * and leaves the rest at reset defaults with a zero scanout address, so pick
 * the one that points into the reserved region -- but believe it only if its
 * two geometry registers agree with each other and the stride matches an
 * unpadded 32-bit pixel.  None of this is documented; the offsets were read
 * off a running display, and the cross-check is what makes them safe to use.
 *
 * Reading an unclocked block on this SoC does not fault, it hangs the bus
 * until the watchdog reboots the machine, so which window we touch matters.
 * This one is safe: the device tree gives hdmi@c0400500 and port@c0440000
 * the same clock, reset and power domain, and u-boot binds the HDMI driver
 * -- and so brings that domain up -- before it looks at hot-plug detect, so
 * the window answers even when no monitor is attached and no mode is set.
 * The DSI Saturn at 0xc0340000 is a different domain, left gated, and reading
 * it does hang.  Do not go looking for the framebuffer there.
 */
static int
dpuprobe(uvlong rbase, uvlong rsize, uvlong *fbaddr, int *width, int *height,
	int *stride)
{
	uchar *dpu, *l;
	ulong base, size, max, st;
	int i, w, h;

	dpu = vmap(DpuPhys, DpuSize);
	for(i = 0; i < Dpunlayer; i++){
		l = dpu + Dpulayer + i*Dpulayersz;
		base = rd(l, Lbase);
		if(base < rbase || base >= rbase + rsize)
			continue;
		size = rd(l, Lsize);
		max = rd(l, Lmax);
		st = rd(l, Lstride);
		w = size & 0xFFFF;
		h = size >> 16;
		if(w == 0 || h == 0)
			continue;
		if((max & 0xFFFF) != w-1 || (max >> 16) != h-1)
			continue;
		if(st != w*4 || base + (uvlong)h*st > rbase + rsize)
			continue;
		*fbaddr = base;
		*width = w;
		*height = h;
		*stride = st;
		return 0;
	}
	return -1;
}

/*
 * "<width>x<height>x<depth>", as u-boot prints it with the depth appended.
 */
static int
parsefbsize(char *s, int *width, int *height, int *depth)
{
	char *e;

	*width = strtol(s, &e, 0);
	if(*e != 'x')
		return -1;
	*height = strtol(e+1, &e, 0);
	if(*e != 'x')
		return -1;
	*depth = strtol(e+1, &e, 0);
	if(*e != 0)
		return -1;
	return *width > 0 && *height > 0 && *depth > 0? 0: -1;
}

int
screenedid(uchar *buf, int n)
{
	if(!haveedid)
		return -1;
	if(n > sizeof edid)
		n = sizeof edid;
	memmove(buf, edid, n);
	return n;
}

int
screenmodes(Mode *m, int max)
{
	int i, n;

	n = 0;
	for(i = 0; i < nmodes && n < max; i++)
		if(hdmiclockok(modes[i].clock))
			m[n++] = modes[i];
	return n;
}

static void
readedid(void)
{
	if(ddcread(edid, sizeof edid) < 0)
		return;
	haveedid = 1;
	nmodes = edidmodes(edid, modes, nelem(modes));
	nmodes += edidcea(edid, sizeof edid, modes+nmodes, nelem(modes)-nmodes);
}

/*
 * vgasize=<w>x<h>x<d> in plan9.ini, as on the pc and the raspberry pi,
 * asks for that mode; the monitor's own preferred mode is the default.
 * Either comes from the EDID's detailed timings.  A mode that is not
 * there, or no EDID at all, leaves the firmware's mode standing.
 */
static Mode*
choosemode(int width, int height)
{
	char *p, *e;
	int w, h, i;

	if(nmodes == 0)
		return nil;
	if((p = getconf("vgasize")) != nil){
		w = strtol(p, &e, 0);
		h = *e == 'x'? strtol(e+1, nil, 0): 0;
		for(i = 0; i < nmodes; i++)
			if(modes[i].w == w && modes[i].h == h)
				return &modes[i];
		print("screen: vgasize %s not in EDID; have", p);
		for(i = 0; i < nmodes; i++)
			print(" %dx%d", modes[i].w, modes[i].h);
		print("\n");
		return nil;
	}
	if(modes[0].w == width && modes[0].h == height)
		return nil;	/* the firmware already did it */
	return &modes[0];
}

char*
screensize(Mode *m)
{
	if((uvlong)m->w * m->h * 4 > fbavail)
		return "mode does not fit the framebuffer";
	if(hdmisetmode(m, fbbase) < 0)
		return "mode refused";
	return screenresize(m->w, m->h, m->w*4);
}

static Mode*
k1curmode(void)
{
	return hdmimode.clock != 0 ? &hdmimode : nil;
}

static Screenops k1ops = {
	"spacemit-dpu",
	screenedid,
	screenmodes,
	k1curmode,
	screensize,
	hdmiframes,
	hdmiblanked,
	hdmiblank,
};

void
screenbpif3(void)
{
	uvlong rbase, rsize, fbaddr, need;
	int width, height, depth, stride;
	char *p;
	Mode *m;
	void *fb;

	k1gpioinit();
	dpuinit();

	/*
	 * Only a framebuffer the firmware set aside is safe to draw on; see
	 * meminit(), which keeps the allocator out of the same block.  No
	 * reservation means no display was left running, so nothing to take
	 * over -- that is the qemu and K3 case, and it is not an error.
	 */
	if(dtbframebuffer(&rbase, &rsize) < 0)
		return;

	depth = 32;
	if((p = getconf("*fbaddr")) != nil){
		fbaddr = strtoull(p, nil, 0);
		if((p = getconf("*fbsize")) == nil
		   || parsefbsize(p, &width, &height, &depth) < 0){
			print("screeninit: *fbaddr set but *fbsize is not <w>x<h>x<depth>\n");
			return;
		}
		stride = width*depth/8;
		if((p = getconf("*fbstride")) != nil)
			stride = strtol(p, nil, 0);
	} else if(dpuprobe(rbase, rsize, &fbaddr, &width, &height, &stride) < 0)
		return;

	/* what the firmware left running, for #v/vgactl */
	hdmireadmode(&hdmimode);

	fbbase = fbaddr;
	fbavail = rbase + rsize - fbaddr;

	if(depth != 32){
		print("screeninit: depth %d not supported\n", depth);
		return;
	}
	if(stride < width*depth/8){
		print("screeninit: stride %d too small for %dx%d\n",
			stride, width, depth);
		return;
	}
	need = (uvlong)height*stride;
	if(fbaddr < rbase || fbaddr + need > rbase + rsize){
		print("screeninit: framebuffer %#llux+%#llux outside reserved %#llux+%#llux\n",
			fbaddr, need, rbase, rsize);
		return;
	}

	memimageinit();

	/*
	 * The display DMAs from here and the SoC is not coherent.  Map all
	 * the room there is, so a later mode can be bigger than this one.
	 */
	fb = mmuuncache((void*)(uintptr)fbaddr, PGROUND(fbavail));
	if(fb == nil){
		print("screeninit: can't map %#llux non-cacheable\n", fbaddr);
		return;
	}

	readedid();
	if((m = choosemode(width, height)) != nil){
		if((p = screensize(m)) == nil){
			width = m->w;
			height = m->h;
			stride = m->w*4;
		} else
			print("screen: %dx%d: %s\n", m->w, m->h, p);
	}
	screenfb(fbaddr, fb, width, height, stride);
	screenops = &k1ops;
	hdmiframeon();
}
