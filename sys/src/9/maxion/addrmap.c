/*
 * ET-SoC-1 Maxion address map, in place of ../rva23/addrmap.c.
 *
 * OpenSBI starts the harts at 0x8600200000, out of Sv39's reach, so
 * this kernel's page tables have four levels (mem.h) and it runs in
 * Sv48; user space starts at the root slot above the RAM and each
 * Mach's root is a copy of the kernel's.  Only the kernel's own area,
 * the RAM banks, the console UART, the device tree and the packet
 * mailbox page are mapped, and vmap refuses anything else.  The PLIC
 * is shared with the service processor's firmware, so it is neither
 * mapped nor used: the console UART is polled.  No PCI scanner is
 * linked either: QEMU's ECAM address is a Maxion mailbox.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"

extern u64int *sv48, *pGiB;

uintptr	bootsatp;	/* kmapram's satp, for cpumain (l.s) */

uvlong
physmapend(void)
{
	return 0;
}

/* the kernel's area from VDRAM, then the RAM banks */
static uintptr ramlo[1+nelem(conf.mem)], ramhi[1+nelem(conf.mem)];
static int nram;

void
mmu1init(void)
{
	m->mmutop = mallocalign(L1TOPSIZE, BY2PG, 0, 0);
	if(m->mmutop == nil)
		panic("mmu1init: no memory for mmutop");
	memmove(m->mmutop, sv48, L1TOPSIZE);
	mmuswitch(nil, 0);
}

/* map pa with a leaf at level, 0 for a page, 2 for 1GiB */
static void
mapleaf(uintptr pa, int level, uintptr attr)
{
	u64int *table, pte;
	int l;

	if(pa >= uzero)
		panic("mapleaf: %#p in user space", pa);
	table = sv48;
	for(l = PTLEVELS-1; l > level; l--){
		pte = table[PTLX(pa, l)];
		if(pte == 0){
			pte = PA2PTE((uintptr)bootptpage()) | PTEVALID;
			table[PTLX(pa, l)] = pte;
		}
		if(pte & (PTEREAD|PTEWRITE|PTEEXEC))
			panic("mapleaf: %#p already mapped", pa);
		table = (u64int*)PTE2PA(pte);
	}
	table[PTLX(pa, level)] = PA2PTE(pa) | attr;
}

static int
mapped(uintptr pa)
{
	u64int *table, pte;
	int l;

	table = sv48;
	for(l = PTLEVELS-1; l >= 0; l--){
		pte = table[PTLX(pa, l)];
		if((pte & PTEVALID) == 0)
			return 0;
		if(pte & (PTEREAD|PTEWRITE|PTEEXEC))
			return 1;
		table = (u64int*)PTE2PA(pte);
	}
	return 0;
}

/*
 * What meminit left: the kernel's area from VDRAM up to the boot page
 * tables after end, and conf.mem, which leaves out the reserved
 * regions, where the host's tree puts the firmware.  Taken before
 * bootptpage carves tables from conf.mem[0].
 */
static void
ram(void)
{
	Confmem *cm;

	nram = 0;
	ramlo[nram] = VDRAM;
	ramhi[nram] = (uintptr)pGiB + BY2PG;
	nram++;
	for(cm = conf.mem; cm < &conf.mem[nelem(conf.mem)]; cm++){
		if(cm->npage == 0)
			continue;
		if(cm->base < ramhi[0] && cm->limit > ramlo[0])
			panic("maxion: RAM %#p-%#p in the kernel's area", cm->base, cm->limit);
		ramlo[nram] = cm->base;
		ramhi[nram] = cm->limit;
		nram++;
	}
}

/*
 * Map [pa, e) with the largest leaves that fit, so that no superpage
 * strays out of the bank into firmware memory or a hole: an OpenSBI
 * PMP region must never share one with RAM (erratum 3.34).
 */
static void
mapram(uintptr pa, uintptr e, uintptr attr)
{
	int l;

	while(pa < e){
		for(l = 2; l > 0; l--)
			if((pa & (PGLSZ(l)-1)) == 0 && e - pa >= PGLSZ(l))
				break;
		mapleaf(pa, l, attr);
		pa += PGLSZ(l);
	}
}

/*
 * From meminit, still in Bare mode: map the kernel and the RAM, the
 * console UART, the device tree (for #P/dtb and dtbchosen) and, once
 * the host has initialized it, the packet page, then switch to Sv48.
 */
void
kmapram(void)
{
	uintptr pa, attr, satp;
	Dtbuart *du;
	Dtbnode *n;
	uchar *dt;
	long len;
	char *p;
	int i;

	if(!dtbsocmatch("esperanto,et-soc-1")
	&& ((p = getconf("*soc")) == nil || strcmp(p, "maxion") != 0))
		panic("maxion: not an ET-SoC-1 device tree (*soc=maxion overrides)");
	ram();
	attr = PTEVALID|PTEREAD|PTEWRITE|PTEACCESSED|PTEDIRTY;
	for(i = 0; i < nram; i++)
		mapram(ramlo[i], ramhi[i], attr|PTEEXEC);
	for(i = 0; i < dtbnuart(); i++){
		du = dtbuart(i);
		if(du != nil && du->ok && du->isconsole){
			mapleaf(du->base & ~(BY2PG-1), 0, attr);
			du->irq = 0;
		}
	}
	soc.plic = nil;
	soc.aplic = nil;
	len = dtbblob(&dt);
	if(len > 0)
		for(pa = (uintptr)dt & ~(BY2PG-1); pa < (uintptr)dt + len; pa += BY2PG)
			if(!mapped(pa))
				mapleaf(pa, 0, attr);
	/*
	 * The packet mailbox is one page of the service processor's SRAM,
	 * uncached by PMA; devmxp checks the rest of the host's bootstrap.
	 */
	n = dtbfind("esperanto,maxion-packet-v1", 0);
	if(n != nil && n->ok && n->size == BY2PG && (n->base & (BY2PG-1)) == 0
	&& dtbchosen("esperanto,mxpacket-page-initialized", nil) != nil){
		if(n->base == 0 || n->base + BY2PG > uzero || mapped(n->base))
			print("maxion: packet page %#llux in RAM or user space; not used\n", n->base);
		else
			mapleaf(n->base, 0, attr);
	}
	satp = ((uintptr)sv48>>12) | SATPMODE;
	bootsatp = satp;
	coherence();
	wsatp(satp);
	if(rsatp() != satp)
		panic("maxion: Sv48 rejected");
	print("maxion: Sv48 active, satp %#p\n", satp);
	print("maxion: kernel %#p..%#p\n", ramlo[0], ramhi[0]);
	for(i = 1; i < nram; i++)
		print("maxion: RAM %#p..%#p\n", ramlo[i], ramhi[i]);
}

/* only what kmapram mapped */
void*
vmap(uvlong pa, vlong size)
{
	uvlong a;

	if(size <= 0)
		size = 1;
	if(pa >= uzero || size > uzero - pa)
		return nil;
	for(a = pa & ~(uvlong)(BY2PG-1); a < pa+size; a += BY2PG)
		if(!mapped(a))
			return nil;
	return (void*)pa;
}
