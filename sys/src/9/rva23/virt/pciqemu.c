#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../port/pci.h"
#include "../pcihost.h"

#define ECAMSIZE 0x01000000	/* map at most 16 buses */

typedef struct Intvec Intvec;

struct Intvec {
	Pcidev *p;
	void (*f)(Ureg*, void*);
	void *a;
};

static uchar *ecam;
static ulong ecamsize;
static uvlong mmiobase, mmiosize;
static Intvec vec[32];
static Pcihost *pcihost;

void
pcihostregister(Pcihost *h)
{
	pcihost = h;
}

int
pcicfgrw32(int tbdf, int rno, int data, int read)
{
	if(pcihost == nil || pcihost->cfgrw32 == nil)
		return read? -1: data;
	return pcihost->cfgrw32(tbdf, rno, data, read);
}

int
pcicfgrw16(int tbdf, int rno, int data, int read)
{
	if(pcihost == nil || pcihost->cfgrw16 == nil)
		return read? -1: data;
	return pcihost->cfgrw16(tbdf, rno, data, read);
}

int
pcicfgrw8(int tbdf, int rno, int data, int read)
{
	if(pcihost == nil || pcihost->cfgrw8 == nil)
		return read? -1: data;
	return pcihost->cfgrw8(tbdf, rno, data, read);
}

static void*
cfgaddr(int tbdf, int rno)
{
	ulong off;

	off = BUSBNO(tbdf)<<20 | BUSDNO(tbdf)<<15 | BUSFNO(tbdf)<<12;
	if(ecam == nil || off >= ecamsize)
		return nil;
	return ecam + off + rno;
}

static int
ecamcfgrw32(int tbdf, int rno, int data, int read)
{
	u32int *p;

	if((p = cfgaddr(tbdf, rno & ~3)) != nil){
		if(read)
			data = *p;
		else
			*p = data;
	} else {
		data = -1;
	}
	return data;
}

static int
ecamcfgrw16(int tbdf, int rno, int data, int read)
{
	u16int *p;

	if((p = cfgaddr(tbdf, rno & ~1)) != nil){
		if(read)
			data = *p;
		else
			*p = data;
	} else {
		data = -1;
	}
	return data;
}

static int
ecamcfgrw8(int tbdf, int rno, int data, int read)
{
	u8int *p;

	if((p = cfgaddr(tbdf, rno)) != nil){
		if(read)
			data = *p;
		else
			*p = data;
	} else {
		data = -1;
	}
	return data;
}

static void
pciinterrupt(Ureg *ureg, void *)
{
	int i;
	Intvec *v;

	for(i = 0; i < nelem(vec); i++){
		v = &vec[i];
		if(v->f)
			v->f(ureg, v->a);
	}
}

static void
pciintrinit(void)
{
	intrenable(IRQpci1, pciinterrupt, nil, BUSUNKNOWN, "pci");
	intrenable(IRQpci2, pciinterrupt, nil, BUSUNKNOWN, "pci");
	intrenable(IRQpci3, pciinterrupt, nil, BUSUNKNOWN, "pci");
	intrenable(IRQpci4, pciinterrupt, nil, BUSUNKNOWN, "pci");
}

static void
qemuintrenable(int tbdf, void (*f)(Ureg*, void*), void *a)
{
	Pcidev *p;
	int i;
	Intvec *v;

	if((p = pcimatchtbdf(tbdf)) == nil){
		print("pciintrenable: %T: unknown device\n", tbdf);
		return;
	}

	for(i = 0; i < nelem(vec); i++){
		v = &vec[i];
		if(v->f == nil){
			v->p = p;
			v->f = f;
			v->a = a;
			return;
		}
	}
}

static void
qemuintrdisable(int tbdf, void (*f)(Ureg*, void*), void *a)
{
	Pcidev *p;
	int i;
	Intvec *v;

	if((p = pcimatchtbdf(tbdf)) == nil){
		print("pciintrdisable: %T: unknown device\n", tbdf);
		return;
	}

	for(i = 0; i < nelem(vec); i++){
		v = &vec[i];
		if(v->p == p && v->f == f && v->a == a)
			v->f = nil;
	}
}

static void
pcicfginit(void)
{
	char *p;
	Pcidev *pciroot;
	ulong ioa;
	uvlong base;

	fmtinstall('T', tbdffmt);

	pcimaxdno = 32;
	if(p = getconf("*pcimaxdno"))
		pcimaxdno = strtoul(p, 0, 0);

	pciscan(0, &pciroot, nil);
	if(pciroot == nil)
		return;

	pciintrinit();
	pciintrhost(qemuintrenable, qemuintrdisable);

	/* size the BARs before assigning any: they must fit the window */
	ioa = 0;
	base = mmiobase;
	pcibusmap(pciroot, &base, &ioa, 0);
	if(base - mmiobase > mmiosize)
		panic("pci: BARs need %#llux bytes, window has %#llux",
			base - mmiobase, mmiosize);
	ioa = 0;
	base = mmiobase;
	pcibusmap(pciroot, &base, &ioa, 1);

	if(getconf("*pcihinv"))
		pcihinv(pciroot);
}

/*
 * the 32-bit memory window (space 0x02000000) from ranges:
 * <space pci.hi pci.lo cpu.hi cpu.lo size.hi size.lo>;
 * bus and cpu addresses must agree
 */
static int
mem32window(Dtbnode *n, uvlong *base, uvlong *size)
{
	uchar *p;

	for(p = n->ranges; p+28 <= n->ranges+n->rangeslen; p += 28){
		if((nhgetl(p) & 0x03000000) != 0x02000000)
			continue;
		if(nhgetv(p+4) != nhgetv(p+12) || nhgetv(p+20) == 0)
			continue;
		*base = nhgetv(p+12);
		*size = nhgetv(p+20);
		return 0;
	}
	return -1;
}

/*
 * QEMU virt's host bridge; the INTx lines are virt's too
 */
static Pcihost qemuops = {
	"qemu-ecam",
	ecamcfgrw8,
	ecamcfgrw16,
	ecamcfgrw32,
};

void
pciqemulink(void)
{
	Dtbnode *n;

	n = dtbfind("pci-host-ecam-generic", 0);
	if(n == nil || !n->ok)
		return;
	if(n->size < 1<<20)	/* 1MB of ECAM per bus */
		panic("pci: %#llux: ecam size %#llux", n->base, n->size);
	if(mem32window(n, &mmiobase, &mmiosize) < 0){
		print("pci: %#llux: no usable 32-bit memory window\n", n->base);
		return;
	}
	ecamsize = n->size;
	if(n->size > ECAMSIZE)
		ecamsize = ECAMSIZE;
	ecam = vmap(n->base, ecamsize);
	if(ecam == nil)
		panic("pci: %#llux: can't map ecam", n->base);
	pcihostregister(&qemuops);
	pcicfginit();
}
