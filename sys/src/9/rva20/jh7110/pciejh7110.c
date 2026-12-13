/*
 * StarFive JH7110 (VisionFive 2) PCIe root complex.
 *
 * The SoC has two PLDA XpressRICH3 PCIe 2.0 ports.  Port 1 (controller
 * at 0x2c00_0000, PHY at 0x1022_0000) drives the M.2 M-key slot, so
 * bringing it up is what sdnvme needs to find an NVMe disk; port 0
 * drives the VL805 USB3 controller and is left alone for now.
 *
 * Unlike the K1's DesignWare core, the PLDA core exposes config space
 * as an ordinary ECAM window, but software must first map that window
 * with an outbound address-translation (ATR) entry.  The SoC routes
 * the port's 32-bit memory window to the controller and the ATR decides
 * which addresses are config and which are memory; the device tree's
 * config aperture at 0x9c00_0000 is above the kernel's direct map, so
 * carve a 16MB config aperture out of the low end of the memory window
 * and give BARs the top 64MB.  An inbound entry maps device DMA 1:1 to
 * RAM; Plan 9's PCIWADDR is the identity on this kernel.  The JH7110's
 * STG system controller gates the port's clocks and resets, selects the
 * reference clock and sets the root-port mode; the PCIe PHY needs only
 * its KVCO trim.  The board's slot power and PERST# are on system
 * GPIOs, and the STG syscon reports the link's LTSSM state.
 *
 * Register bases and clock/reset IDs are the JH7110 integration values
 * from the manual; only a JH7110 reaches this file.  The generic PCI
 * code enumerates the bus, assigns BARs and drives sdnvme.
 *
 * Note that the reference drivers read a link-status bit in the STG
 * syscon at 0x368, but that register is a PLDA test output on this
 * model; the LTSSM field at 0x2f8 is the reliable indicator.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../port/pci.h"
#include "pcihost.h"

enum {
	/* PLDA port 1 and its wrappers */
	Apb		= 0x2c000000,
	Apbsize		= 0x10000,

	/*
	 * The SoC routes the port's 32-bit memory window to the
	 * controller; the ATR decides which addresses are config
	 * and which are memory.  Carve a 16MB config aperture out
	 * of the low end so the kernel's direct map reaches it, and
	 * give BARs the top 64MB of the window.
	 */
	Cfg		= 0x38000000,
	Cfgsize		= 0x200000,	/* buses 0 and 1 */
	Mem		= 0x3c000000,
	Memsize		= 0x04000000,
	Phy		= 0x10220000,

	Stgsyscon	= 0x10240000,
	Stgsize		= 0x1000,
	Stgcrg		= 0x10230000,
	Syscrg		= 0x13020000,
	Crgsize		= 0x10000,
	Gpiobase	= 0x13040000,
	Gpiosize	= 0x10000,

	/* PLDA bridge registers, word offsets */
	GenSettings	= 0x080/4,
	PciIdsDw1	= 0x09c/4,
	Winrom		= 0x0fc/4,
	PmsgRx		= 0x3f0/4,
	PciMisc		= 0x0b4/4,
	ImaskLocal	= 0x180/4,
	IstatusLocal	= 0x184/4,
	Cfgspace	= 0x1000,	/* byte offset of the local config header */
	RpEnable	= 1U<<0,
	Pref64Win	= 1U<<3,
	LtrEnable	= 1U<<2,
	FuncDis		= 1U<<15,
	Intx		= 0xf<<24,	/* INTA..INTD in the local registers */
	ClassBridge	= 0x06040000,

	/* ATR tables, word offsets; entries are eight words apart */
	Axi4Slv0	= 0x800/4,
	Axi4Entry	= 0x20/4,
	PcieWin0	= 0x600/4,
	TrslSrcParam	= 0,
	TrslSrcAddr	= 1,
	TrslAddrLsb	= 2,
	TrslAddrUdw	= 3,
	TrslParam	= 4,
	AtrEnable	= 1U<<0,
	TrslCfg		= 0x1,
	TrslMem		= 0x0,
	TrslAxiMem	= 0x4e0004,

	/* STG system controller, per-port block and fields */
	StgPort1	= 0x1f8,
	StgAr		= 0x78,
	StgAw		= 0x7c,
	StgRpNep	= 0xe8,
	ArFunc		= 0x7fff00,	/* AR function field, bits 22:8 */
	AwFunc		= 0x3fff,	/* AW function field, bits 14:0 */
	Clkreq		= 1U<<22,
	CkrefSrc	= 3U<<18,
	CkrefSel	= 2U<<18,
	RpNep		= 1U<<8,
	StgLtssm	= 0x100,		/* link training state, bits 30:26 */
	LtssmL0		= 16,

	/* STG CRG clocks and resets */
	StgPcie1AxiMst0	= 11,
	StgPcie1Apb	= 12,
	StgPcie1Tl	= 13,
	SysNocStgAxi	= 96,
	Clkena		= 1U<<31,
	StgRstAssert	= 0x74/4,
	Pcie1Rst	= 0x3f<<17,	/* resets 17..22 */

	/* PCIe PHY KVCO trim */
	PhyKvcoLevel	= 0x28/4,
	PhyKvcoSignal	= 0x80/4,
	KvcoLevel	= 0x91,
	KvcoSignal	= 0xc,

	/* GPIO: four pins per word, one byte per pin, DOEN active low */
	GpioDoen	= 0x000/4,
	GpioDout	= 0x040/4,
	GpioMux		= 0x2a0/4,
	PwrenPin	= 21,
	PerstPin	= 28,
	PwrenShift	= 3,		/* function-select field in GpioMux */
	PerstShift	= 24,

	Pcie1Irq	= 57,
	LinkWait	= 100,		/* * 10ms */
};

static uchar *cfg;
static u32int *apb;

static void
gpiobyte(u32int *g, int reg, int pin, u32int v)
{
	int o, s;

	o = pin/4;		/* one word per four pins */
	s = 8*(pin%4);
	g[reg+o] = (g[reg+o] & ~(0xffU<<s)) | ((v & 0xff)<<s);
	coherence();
}

static void
pinout(u32int *g, int pin, int v)
{
	gpiobyte(g, GpioDout, pin, v? 1: 0);
	/* DOEN is active low: zero drives the pad */
	gpiobyte(g, GpioDoen, pin, 0);
}

/*
 * Program one outbound or inbound translation entry.  Size is a power
 * of two and is encoded as its log2 minus one; src and trsl are the
 * translated address ranges' bases.
 */
static void
atrset(int reg, uvlong src, uvlong trsl, int log2size, u32int param)
{
	u32int *e;

	e = apb + reg;
	e[TrslSrcParam] = ((u32int)src & ~0xfff) | ((log2size-1)<<1) | AtrEnable;
	e[TrslSrcAddr] = src>>32;
	e[TrslAddrLsb] = (u32int)trsl & ~0xfff;
	e[TrslAddrUdw] = trsl>>32;
	e[TrslParam] = param;
	coherence();
}

/*
 * Config space is ordinary ECAM: bus in bits 31:24, device in 23:19,
 * function in 18:16, register in 11:0.  Only buses 0 and 1 are mapped.
 */
static int
jh7110cfg(int tbdf, int rno, int data, int read, int size)
{
	uchar *b;
	int bus, dev, fn;

	if(cfg == nil)
		return read? -1: data;
	bus = BUSBNO(tbdf);
	dev = BUSDNO(tbdf);
	fn = BUSFNO(tbdf);
	if(bus > 1)
		return read? -1: data;
	b = cfg + (bus<<20 | dev<<15 | fn<<12);
	if(read){
		switch(size){
		case 1:	return b[rno];
		case 2:	return *(u16int*)(b+(rno&~1));
		case 4:	return *(u32int*)(b+(rno&~3));
		}
	}else{
		switch(size){
		case 1:	b[rno] = data; break;
		case 2:	*(u16int*)(b+(rno&~1)) = data; break;
		case 4:	*(u32int*)(b+(rno&~3)) = data; break;
		}
		coherence();
	}
	return read? -1: data;
}

static int
jh7110cfgrw8(int tbdf, int rno, int data, int read)
{
	return jh7110cfg(tbdf, rno, data, read, 1);
}

static int
jh7110cfgrw16(int tbdf, int rno, int data, int read)
{
	return jh7110cfg(tbdf, rno, data, read, 2);
}

static int
jh7110cfgrw32(int tbdf, int rno, int data, int read)
{
	return jh7110cfg(tbdf, rno, data, read, 4);
}

static Pcihost jh7110host = {
	"jh7110-plda",
	jh7110cfgrw8,
	jh7110cfgrw16,
	jh7110cfgrw32,
};

/*
 * INTx from the downstream device is collected by the PLDA core in one
 * status word and signalled on one PLIC source; offer the interrupt to
 * every registered handler, as the K1 driver does.
 */
static struct {
	void	(*f)(Ureg*, void*);
	void	*a;
} pcievec[4];

static void
jh7110pcienable(int tbdf, void (*f)(Ureg*, void*), void *a)
{
	int i;

	USED(tbdf);
	for(i = 0; i < nelem(pcievec); i++)
		if(pcievec[i].f == nil){
			pcievec[i].f = f;
			pcievec[i].a = a;
			return;
		}
	print("pciejh7110: too many PCI interrupt handlers\n");
}

static void
jh7110pcidisable(int tbdf, void (*f)(Ureg*, void*), void *a)
{
	int i;

	USED(tbdf);
	for(i = 0; i < nelem(pcievec); i++)
		if(pcievec[i].f == f && pcievec[i].a == a)
			pcievec[i].f = nil;
}

static void
jh7110pcieintr(Ureg *u, void *a)
{
	u32int st;
	int i;

	USED(a);
	st = apb[IstatusLocal];
	if(st & Intx)
		for(i = 0; i < nelem(pcievec); i++)
			if(pcievec[i].f != nil)
				pcievec[i].f(u, pcievec[i].a);
	apb[IstatusLocal] = st;	/* acknowledge every pending event */
	coherence();
}

/*
 * Bring the port out of reset and up to a trained link.  Returns 0
 * when the link is up and the config window is usable.
 */
static int
pcieinit(void)
{
	u32int *stg, *stgcrg, *syscrg, *phy, *gpio, v;
	int i, ltssm;

	apb = vmap(Apb, Apbsize);
	stg = vmap(Stgsyscon, Stgsize);
	stgcrg = vmap(Stgcrg, Crgsize);
	syscrg = vmap(Syscrg, Crgsize);
	phy = vmap(Phy, 0x1000);
	gpio = vmap(Gpiobase, Gpiosize);
	cfg = vmap(Cfg, Cfgsize);
	if(apb == nil || stg == nil || stgcrg == nil || syscrg == nil
	|| phy == nil || gpio == nil || cfg == nil){
		print("pciejh7110: cannot map registers\n");
		return -1;
	}

	/* the STG block's bus clock and the port's own gates */
	syscrg[SysNocStgAxi] |= Clkena;
	stgcrg[StgPcie1AxiMst0] |= Clkena;
	stgcrg[StgPcie1Apb] |= Clkena;
	stgcrg[StgPcie1Tl] |= Clkena;
	coherence();
	delay(1);

	/* release the port's resets (ids 17..22) */
	stgcrg[StgRstAssert] &= ~Pcie1Rst;
	coherence();
	delay(1);

	/*
	 * Root-port mode without physical functions: function 0 only,
	 * 100MHz reference clock from the STG system controller, and
	 * CLKREQ handled by the controller.
	 */
	stg[(StgPort1+StgRpNep)/4] |= RpNep;
	v = stg[(StgPort1+StgAw)/4];
	v &= ~(CkrefSrc|AwFunc|Clkreq);
	v |= CkrefSel|Clkreq;
	stg[(StgPort1+StgAw)/4] = v;
	stg[(StgPort1+StgAr)/4] &= ~ArFunc;
	coherence();

	/* the PHY's mode is fixed for port 1; apply the KVCO trim */
	phy[PhyKvcoLevel] = KvcoLevel;
	phy[PhyKvcoSignal] = KvcoSignal;
	coherence();

	/* power the slot, then assert PERST# while we configure */
	gpio[GpioMux] &= ~((3U<<PwrenShift)|(3U<<PerstShift));
	coherence();
	pinout(gpio, PwrenPin, 1);
	pinout(gpio, PerstPin, 0);
	delay(10);

	/* root port, standard bridge class, no LTR, 64-bit prefetch */
	apb[GenSettings] |= RpEnable;
	apb[PciMisc] |= FuncDis;
	*(u32int*)((uchar*)apb + Cfgspace + PciBAR0) = 0;
	*(u32int*)((uchar*)apb + Cfgspace + PciBAR1) = 0;
	v = apb[PciIdsDw1];
	apb[PciIdsDw1] = (v & 0xff) | ClassBridge;
	apb[PmsgRx] &= ~LtrEnable;
	apb[Winrom] |= Pref64Win;
	coherence();

	/*
	 * Outbound entry 0 maps the config aperture, entry 1 the memory
	 * window; inbound entry 0 maps device DMA to RAM.  Everything is
	 * the identity here.
	 */
	atrset(Axi4Slv0 + 0*Axi4Entry, Cfg, 0, 24, TrslCfg);
	atrset(Axi4Slv0 + 1*Axi4Entry, Mem, Mem, 26, TrslMem);
	atrset(PcieWin0, 0, 0, 38, TrslAxiMem);

	/* release PERST# and wait for the link to reach L0 */
	pinout(gpio, PerstPin, 1);
	delay(100);
	ltssm = 0;
	for(i = 0; i < LinkWait; i++){
		ltssm = (stg[(StgPort1+StgLtssm)/4] >> 26) & 0x1f;
		if(ltssm == LtssmL0)
			break;
		delay(10);
	}

	vunmap(stg, Stgsize);
	vunmap(stgcrg, Crgsize);
	vunmap(syscrg, Crgsize);
	vunmap(phy, 0x1000);
	vunmap(gpio, Gpiosize);

	if(ltssm != LtssmL0){
		print("pciejh7110: link down, ltssm %d\n", ltssm);
		return -1;
	}
	return 0;
}

void
pciejh7110link(void)
{
	Pcidev *root;
	uvlong base, used;
	ulong ioa;

	if(!dtbsocmatch("starfive,jh7110"))
		return;
	if(pcieinit() < 0)
		return;

	pcihostregister(&jh7110host);
	fmtinstall('T', tbdffmt);
	/* a PCIe link has only device 0; probing more reads phantoms */
	pcimaxdno = 0;

	pciscan(0, &root, nil);
	if(root == nil){
		print("pciejh7110: no devices\n");
		return;
	}

	/* size the BARs before assigning any, then assign them */
	base = Mem;
	ioa = 0;
	pcibusmap(root, &base, &ioa, 0);
	used = base - Mem;
	if(used > Memsize)
		print("pciejh7110: BARs need %#llux, window %#llux\n",
			used, (uvlong)Memsize);
	base = Mem;
	ioa = 0;
	pcibusmap(root, &base, &ioa, 1);

	pciintrhost(jh7110pcienable, jh7110pcidisable);
	/*
	 * Only INTx is used.  Mask the other local events: their status
	 * bits latch and would otherwise hold the shared, level-triggered
	 * PLIC source up; clear whatever the firmware left pending.
	 */
	apb[ImaskLocal] = Intx;
	apb[IstatusLocal] = ~0;
	coherence();
	intrenable(Pcie1Irq, jh7110pcieintr, nil, BUSUNKNOWN, "pcie");

	if(getconf("*pcihinv"))
		pcihinv(root);
}
