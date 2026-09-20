#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../port/pci.h"
#include "../port/error.h"

#define	Image	IMAGE
#include <draw.h>
#include <memdraw.h>
#include <cursor.h>
#include "screen.h"

/*
 * gen8 and later (broadwell onwards) use 8 byte gtt entries,
 * gen6/gen7 (sandy bridge .. haswell) use 4 byte ones.
 */
static int
igfxwidegtt(Pcidev *pci)
{
	switch(pci->did){
	case 0x1616:	/* Broadwell HD 5500 */
	case 0x3185:	/* Gemini Lake UHD 600 */
		return 1;
	}
	return 0;
}

/*
 * map one page of main memory at graphics address i<<12.
 * bit 0 is present, bit 1 is writeable: the kernel pokes both the
 * cursor image and the framebuffer through the aperture.
 */
static void
igfxgttmap(Pcidev *pci, void *mmio, int i, uintptr pa)
{
	u32int *gtt;

	gtt = (u32int*)((uchar*)mmio + pci->mem[0].size/2);
	if(igfxwidegtt(pci)){
		gtt[2*i] = (u32int)pa | 3;
		gtt[2*i+1] = (u32int)((uvlong)pa >> 32);
	} else {
		/* pa bits 39:32 go in pte bits 11:4 */
		gtt[i] = (u32int)pa | (u32int)((uvlong)pa >> 28 & 0xFF0) | 1;
	}
}

static void
igfxgttflush(void *mmio)
{
	*(u32int*)((uchar*)mmio + 0x2170) = 0;
}

static uintptr
igfxcuralloc(Pcidev *pci, void *mmio, int apsize)
{
	int n, i;
	uintptr pa;
	void *buf;

	buf = mallocalign(64*64*4, BY2PG, 0, 0);
	if(buf == nil){
		print("igfx: no memory for cursor image\n");
		return 0;
	}
	n = (apsize > 128*MB ? 128*1024 : apsize/1024) / 4 - 4;
	igfxgttflush(mmio);
	for(i=0, pa=PADDR(buf); i<4; i++, pa+=BY2PG)
		igfxgttmap(pci, mmio, n+i, pa);
	igfxgttflush(mmio);
	return (uintptr)n << 12;
}

/*
 * The framebuffer sits at the bottom of the aperture, which firmware
 * maps to the graphics stolen memory.  The bios keeps the top of stolen
 * memory for itself (pavp and friends) and the memory controller quietly
 * drops cpu writes to it, so on a large screen the last rows of the
 * framebuffer never change -- 3840x2160x32 wants 32400K but a 32MB
 * stolen region with 1MB reserved only lets us write the first 31744K.
 * Past the end of stolen memory the entries may also be missing outright,
 * or all point at one scratch page.
 *
 * Write a distinct word into the first word of every page and read them
 * all back.  A page that swallows the write, and all but the last of a
 * set sharing one page, fail to read back what they were given; doing it
 * in two passes is what catches the sharing, a page at a time would not.
 * Point those at ordinary memory instead.  Every other page is left
 * holding the word it started with, so a live screen survives the probe,
 * and pages fixed up by an earlier mode set read back fine and are left
 * alone -- this is safe to repeat.
 */
static void
igfxfixgtt(VGAscr *scr)
{
	enum { Chunk = 64 };	/* pages per allocation */
	int i, np, nbad, nleft;
	u32int *p, *save;
	uchar *buf;
	uintptr pa;

	if(scr->mmio == nil || scr->vaddr == nil || scr->pci == nil || scr->apsize == 0)
		return;
	np = (scr->pitch * scr->height + BY2PG-1) / BY2PG;
	if(np > scr->apsize / BY2PG)
		np = scr->apsize / BY2PG;
	if(np <= 0)
		return;
	save = malloc(np * sizeof(u32int));
	if(save == nil){
		print("igfx: no memory to probe framebuffer\n");
		return;
	}

	for(i = 0; i < np; i++){
		p = (u32int*)((uchar*)scr->vaddr + i*BY2PG);
		save[i] = *p;
		*p = 0xA5A50000 | i;
	}
	coherence();

	buf = nil;
	nleft = 0;
	nbad = 0;
	for(i = 0; i < np; i++){
		p = (u32int*)((uchar*)scr->vaddr + i*BY2PG);
		if(*p == (0xA5A50000 | i)){
			*p = save[i];	/* a page of its own; put it back */
			continue;
		}
		if(nleft == 0){
			buf = mallocalign(Chunk*BY2PG, BY2PG, 0, 0);
			if(buf == nil){
				print("igfx: no memory to remap framebuffer\n");
				break;
			}
			memset(buf, 0, Chunk*BY2PG);
			nleft = Chunk;
		}
		pa = PADDR(buf);
		igfxgttmap(scr->pci, scr->mmio, i, pa);
		buf += BY2PG;
		nleft--;
		nbad++;
	}
	free(save);

	if(nbad > 0){
		/*
		 * The replacement pages are cached write back in the kernel
		 * map while the aperture over them is write combining.  Get
		 * the zeroes above out to memory, and drop the stale lines
		 * the pool left, before either can be written back on top of
		 * what we put through the aperture.
		 */
		wbinvd();
		igfxgttflush(scr->mmio);
		print("igfx: remapped %d framebuffer pages the bios will not let us write\n",
			nbad);
	}
}

static void
igfxenable(VGAscr* scr)
{
	Pcidev *p;
	
	if(scr->mmio != nil)
		return;
	p = scr->pci;
	if(p == nil)
		return;
	if(p->mem[0].bar & 1)
		return;
	scr->mmio = vmap(p->mem[0].bar&~0x0F, p->mem[0].size);
	if(scr->mmio == nil)
		return;
	addvgaseg("igfxmmio", p->mem[0].bar&~0x0F, p->mem[0].size);
	if(scr->paddr == 0)
		vgalinearpci(scr);
	if(scr->apsize){
		addvgaseg("igfxscreen", scr->paddr, scr->apsize);
		scr->storage = igfxcuralloc(p, scr->mmio, scr->apsize);
	}
	scr->softscreen = 1;
}

static void
igfxblank(VGAscr *scr, int blank)
{
	u32int off;

	switch(scr->pci->did){
	default:
		return;

	case 0x2a02:	/* GM965 */
	case 0x27a2:	/* GM45 */
	case 0x2a42:	/* GM45 */
	case 0x2592:	/* GM915 */
		off = 0x61204;
		break;

	case 0x0102:	/* ILK */
	case 0x0046:	/* ILK/ARD */
	case 0x0126:	/* SNB */
	case 0x0166:	/* IVB */
	case 0x0a16:	/* HSW */
	case 0x1616:	/* BDW */
		off = 0xC7204;
		break;
	}

	/* toggle PP_CONTROL backlight & power state */
	if(blank)
		scr->mmio[off/4] &= ~0x5;
	else
		scr->mmio[off/4] |= 0x5;
}

static void
igfxdrawinit(VGAscr *scr)
{
	igfxfixgtt(scr);
	scr->blank = igfxblank;
}

VGAdev vgaigfxdev = {
	"igfx",
	igfxenable,
	nil,
	nil,
	nil,
	igfxdrawinit,
};

static void
igfxcurload(VGAscr* scr, Cursor* curs)
{
	uchar set, clr;
	u32int *p;
	int i, j;

	if(scr->storage == 0)
		return;
	p = (u32int*)((uchar*)scr->vaddr + scr->storage);
	memset(p, 0, 64*64*4);
	for(i=0;i<32;i++) {
		set = curs->set[i];
		clr = curs->clr[i];
		for(j=0x80; j; j>>=1){
			if((set|clr)&j)
				*p++ = (0xFF<<24) | (set&j ? 0x000000 : 0xFFFFFF);
			else
				*p++ = 0;
		}
		if(i & 1)
			p += 64-16;
	}
	scr->offset = curs->offset;
}

enum {
	CURCTL = 0,
	CURBASE,
	CURPOS,

	NPIPE = 4,
	Curside = 64,		/* the hardware cursor is 64x64 */

	DSPCNTR = 0,		/* u32int indices from DSPxCNTR */
	DSPLINOFF = 1,
	DSPSTRIDE = 2,
	DSPSURF = 7,
	DSPTILEOFF = 9,
};

/*
 * A pipe's plane starts scanning somewhere in the framebuffer and
 * shows PIPExSRC pixels of it, so when several heads tile one screen
 * this is the part of it this head has.  Cursor positions are
 * measured from its corner, not the screen's.
 */
static Rectangle
igfxheadrect(VGAscr* scr, int pipe)
{
	u32int *dsp, src, off, stride;
	Rectangle r;
	int bypp;

	/* if the plane says nothing, fall back to one head over it all */
	r = Rect(0, 0, 0x4000, 0x4000);
	if(pipe == 3)
		pipe = 0;	/* haswell edp scans out through pipe a */
	dsp = (u32int*)((uchar*)scr->mmio + 0x70180 + pipe*0x1000);
	if((stride = dsp[DSPSTRIDE]) == 0)
		return r;
	switch(dsp[DSPCNTR] >> 26 & 15){
	case 2:		/* 8 bit indexed */
		bypp = 1;
		break;
	case 5:		/* 16 bit 5:6:5 */
		bypp = 2;
		break;
	default:
		bypp = 4;
		break;
	}
	off = (dsp[DSPSURF] & ~0xFFF) + dsp[DSPLINOFF];
	r.min.x = off % stride / bypp;
	r.min.y = off / stride;
	if(dsp[DSPLINOFF] == 0){
		/* gen4 and later take the leftover as x and y instead */
		r.min.x += dsp[DSPTILEOFF] & 0x1FFF;
		r.min.y += dsp[DSPTILEOFF] >> 16 & 0x1FFF;
	}

	src = scr->mmio[(0x6001C + pipe*0x1000)/4];
	r.max.x = r.min.x + (src >> 16) + 1;
	r.max.y = r.min.y + (src & 0xFFFF) + 1;
	return r;
}

static u32int*
igfxcurregs(VGAscr* scr, int pipe)
{
	u32int o;

	if(scr->mmio == nil || scr->storage == 0)
		return nil;
	o = pipe == 3 ? 0xf000 : pipe*0x1000;
	/* check PIPExCONF if enabled */
	if((scr->mmio[(0x70008 | o)/4] & (1<<31)) == 0)
		return nil;
	switch(scr->pci->did){
	case 0x0412:	/* Haswell HD Graphics 4600 */
	case 0x0a16:	/* Haswell HD Graphics 4400 */
	case 0x0a06:
	case 0x1616:	/* Broadwell HD 5500 */
		if(pipe > 3)
			return nil;
		if(pipe == 3)
			o = 0;
		break;
	case 0x0166:	/* Ivy Bridge */
	case 0x0152:	/* Core-i3 */
	case 0x0126:	/* Sandy Bridge HD Graphics 3000 */
		if(pipe > 2)
			return nil;
		break;
	case 0x2592:	/* GM915 */
	case 0x2a42:	/* X200 */
	case 0x29a2:	/* 82P965/G965 HECI desktop */
	case 0x2a02:	/* CF-R7 */
	case 0x0102:	/* Sndy Bridge */
		if(pipe > 1)
			return nil;
		o = pipe*0x40;
		break;
	default:
		if(pipe > 0)
			return nil;
	}
	return (u32int*)((uchar*)scr->mmio + (0x70080 + o));
}

static int
igfxcurmove(VGAscr* scr, Point p)
{
	int i, x, y;
	Rectangle h;
	u32int *r;

	p = addpt(p, scr->offset);
	for(i=0; i<NPIPE; i++){
		if((r = igfxcurregs(scr, i)) == nil)
			continue;
		h = igfxheadrect(scr, i);
		x = p.x - h.min.x;
		y = p.y - h.min.y;
		/*
		 * CURPOS has no room for a position far outside the
		 * head, so park the cursor just off the top left of
		 * the heads it is not over rather than wrap it.
		 */
		if(x <= -Curside || y <= -Curside || x >= Dx(h) || y >= Dy(h))
			x = y = -Curside;
		if(x < 0) x = -x | 0x8000;
		if(y < 0) y = -y | 0x8000;
		r[CURPOS] = (y << 16) | x;
	}
	return 0;
}

static void
igfxcurenable(VGAscr* scr)
{
	u32int *r;
	int i;

	igfxenable(scr);
	igfxcurload(scr, &cursor);
	igfxcurmove(scr, ZP);

	for(i=0; i<NPIPE; i++){
		if((r = igfxcurregs(scr, i)) != nil){
			r[CURCTL] = (r[CURCTL] & ~(3<<28 | 1<<5)) | (i<<28) | 7;
			r[CURBASE] = scr->storage;
		}
	}
}

static void
igfxcurdisable(VGAscr* scr)
{
	u32int *r;
	int i;

	for(i=0; i<NPIPE; i++){
		if((r = igfxcurregs(scr, i)) != nil){
			r[CURCTL] &= ~(1<<5 | 7);
			r[CURBASE] = 0;
		}
	}
}

VGAcur vgaigfxcur = {
	"igfxhwgc",
	igfxcurenable,
	igfxcurdisable,
	igfxcurload,
	igfxcurmove,
};
