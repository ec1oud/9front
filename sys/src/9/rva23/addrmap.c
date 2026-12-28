/*
 * The kernel's view of physical memory: the boot page tables that
 * identity-map it (kmapram), each hart's root table (mmu1init) and
 * device mappings (vmap).  A board directory with a different address
 * map supplies its own addrmap.c.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"

enum {
	Spew = 0,
};

extern u64int *sv57, *sv48, *sv39, *pGiB;

/*
 * K3 PCIe port A's AXI slave window (DEV) sits above RAM in the SoC
 * address map.  PCIe config, iATU and BAR accesses are all decoded
 * there, so the kernel must identity-map it as IO and keep user space
 * above it.
 */
#define	K3PCIEDEVBASE	0x1100000000ULL
#define	K3PCIEDEVEND	0x1180000000ULL

static int
k3pcie(void)
{
	Dtbnode *n;

	if(!dtbsocmatch("spacemit,k3"))
		return 0;
	n = dtbfind("spacemit,k1-pcie", 0x80000000);
	return n != nil && n->ok;
}

/* end of physical IO windows that must be mapped below UZERO */
uvlong
physmapend(void)
{
	if(k3pcie())
		return K3PCIEDEVEND;
	return 0;
}

void
mmu1init(void)
{
	userpa = rvauserpa;
	m->mmutop = mallocalign(L1TOPSIZE, BY2PG, 0, 0);
	if(m->mmutop == nil)
		panic("mmu1init: no memory for mmutop");
	memset(m->mmutop, 0, L1TOPSIZE);
	memmove(m->mmutop, sv39, L1TOPSIZE);
	mmuswitch(nil, 0);
}

static int
ramslot(uintptr pa)
{
	Confmem *cm;

	for(cm = conf.mem; cm < &conf.mem[nelem(conf.mem)]; cm++)
		if(cm->npage != 0 && cm->base < pa + PGLSZ(2) && cm->limit > pa)
			return 1;
	return 0;
}

/*
 * Identity-map [0, UZERO) with 1GiB leaves: slots holding RAM with
 * the PMA memory type, the remaining low slots (devices) with Svpbmt
 * IO so MMIO is strongly ordered, everything else unmapped.  Then
 * the uncached RAM (kmapuc).  Nothing edits these tables later, so
 * the harts' copies of sv39 (mmu1init) never go stale.
 */
void
kmapram(void)
{
	u64int i, pa;
	int k3pci;

	sv57[0] = ((((u64int)sv48)>>2)) | 1;
	sv48[0] = ((((u64int)sv39)>>2)) | 1;
	k3pci = k3pcie();
	for(i = 0; i < UZERO/PGLSZ(2); i++){
		pa = i*PGLSZ(2);
		if(ramslot(pa))
			sv39[i] = PA2PTE(pa) | 0xcf;
		else if(i < 6 || (k3pci && pa >= K3PCIEDEVBASE
		&& pa < K3PCIEDEVEND))
			sv39[i] = PA2PTE(pa) | 0xc7 | PTEIO;	/* no PTEEXEC */
	}
	kmapuc();

	wsatp(((uintptr)sv39>>12)|(8ULL<<60));
}

void*
vmap(uvlong pa, vlong size)
{
	uvlong a;

	if(size <= 0)
		size = 1;
	if(pa >= UZERO || size > UZERO - pa)
		return nil;
	if(sv39 == nil)
		return (void*)pa;	/* paging still off */
	for(a = pa; a < pa+size; a += PGLSZ(2) - a%PGLSZ(2))
		if(sv39[a/PGLSZ(2)] == 0)
			return nil;
	return (void*)pa;
}
