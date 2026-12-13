/*
 * SpacemiT K1 PCIe root complex (Synopsys DesignWare PCIe core).
 *
 * The SoC has three DWC PCIe ports.  On the BPI-F3, Port B (two
 * lanes, controller at 0xca40_0000) drives the M.2 M-key slot and
 * Port C (one lane, 0xca80_0000) the mini-PCIe slot; Port A shares
 * its PHY with USB3 and is not used for PCIe here.  The PCIe-only
 * ports have no receiver calibration of their own, so they borrow
 * the combo PHY's termination codes: bring the combo PHY up once,
 * read its calibration word and program it into each port's
 * per-lane PLL before starting link training.
 *
 * The controller is a standard DWC core: the DBI window holds its
 * own config space and the port-logic registers, an unrolled iATU
 * translates addresses, and a small local window ("config") is
 * mapped by the iATU to a bus/device/function before each config
 * access.  The wrapper registers in the phy_ahb window report link
 * state.  Register bases are the SoC integration addresses from the
 * K1 manual; only the K1 reaches this file.
 *
 * This brings the ports up and checks the link; the generic PCI
 * glue and the NVMe driver come later.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../port/pci.h"
#include "../pcihost.h"
#include "k1fns.h"

enum {
	/* the per-port APMU control block (word offsets) */
	DevCmd		= 0x000/4,
	CtrlLogic	= 0x004/4,

	/* DevCmd bits */
	LtssmEn		= 1<<6,
	AuxPwrDet	= 1<<9,
	RcPerst		= 1<<12,
	HoldPhyRst	= 1u<<30,
	DeviceRc	= 1u<<31,

	/* CtrlLogic bits */
	SoftReset	= 1<<0,
	IgnorePerstn	= 1<<2,

	/* shared APMU combo-PHY control */
	Conf0Hold	= 1u<<30,
	Conf0Combo	= 0x4000003f,

	/* phy_ahb wrapper (word offsets) */
	AhbIrqEn	= 0x000/4,
	AhbLinkSts	= 0x004/4,
	AhbIntxStatus	= 0x008/4,
	AhbIntxEnSet	= 0x00c/4,
	AhbIrqEnable	= 1<<0,
	IntxBits	= 0xf<<6,	/* INTA..INTD */
	AhbLinkSmlh	= 1<<1,
	AhbLinkRdlh	= 1<<12,

	/* DWC DBI port logic */
	MiscControl1	= 0x8bc/4,
	DbiRwEn		= 1<<0,
	LinkWidthSpeed	= 0x80c/4,
	LinkSpeedChange	= 1<<17,

	/* iATU outbound region 0, unrolled (word offsets) */
	AtuCtrl1	= 0x000/4,
	AtuCtrl2	= 0x004/4,
	AtuLowerBase	= 0x008/4,
	AtuUpperBase	= 0x00c/4,
	AtuLimit	= 0x010/4,
	AtuLowerTarget	= 0x014/4,
	AtuUpperTarget	= 0x018/4,
	AtuUpperLimit	= 0x020/4,
	AtuEnable	= 1u<<31,
	AtuTypeMem	= 0x0,
	AtuTypeCfg0	= 0x4,
	AtuTypeCfg1	= 0x5,
	AtuStride	= 0x200/4,	/* unrolled region spacing */
	AtuInbound	= 0x100/4,
	AtuRegions	= 8,

	/* PHY registers; lane1 is 0x400 bytes above lane0 */
	PhyLane1	= 0x400/4,
	PhyClkCfg	= 0x02,		/* PU_ADDR_CLK_CFG; bit0 = PLL lock */
	PhyForceRcv	= 0x06,
	PhyRcCal2	= 0x08,
	PhyPll1		= 0x12,
	PhyPll5		= 0x13,
	PhyPll9		= 0x14,
	PhyRx4		= 0x15,
	PhyRefclk	= 0x17,
	PhyTx1		= 0x19,
	PhyRcal		= 0x21,
	PhyRtermDone	= 1<<10,
	PhyPllLock	= 1<<0,

	ConfigSize	= 0x2000,
	RcalWait	= 5000,		/* * 10us */
	PllWait		= 5000,		/* * 10us */
	LinkWait	= 500,		/* * 10ms */
};

typedef struct Pcieport Pcieport;
struct Pcieport {
	char	*name;
	uvlong	dbi, atu, config;
	uvlong	apmu, conf0, ahb, phy, phy0;
	uvlong	mem, memsize;
	uint	nlanes;
	ulong	irq;
	u32int	*dbi_r, *atu_r, *conf_r;
	u32int	*apmu_r, *conf0_r, *ahb_r, *phy_r, *phy0_r;
};

static Pcieport ports[] = {
	{
		"pcieb",
		0xca400000, 0xca700000, 0x9f000000,
		0xd4282bd4, 0xd4282bcc, 0xc0c20000, 0xc0c10000, 0xc0b10000,
		0x90000000, 0xf000000,
		2, 142,
	},
	{
		"pciec",
		0xca800000, 0xcab00000, 0xb7000000,
		0xd4282bdc, 0xd4282bcc, 0xc0d20000, 0xc0d10000, 0xc0b10000,
		0xa0000000, 0x17000000,
		1, 143,
	},
};

static Pcieport *pciport;
static int combo_done;
static int pcidone;

/*
 * Bring the combo PHY up far enough for its receiver-termination
 * calibration to run; the result stays in its rcal word.
 */
static void
portarterm(Pcieport *p)
{
	u32int *c, *y;
	int i;

	c = p->conf0_r;
	y = p->phy0_r;

	c[0] = Conf0Combo;		/* clocks on, then release the hold */
	coherence();
	c[0] &= ~Conf0Hold;
	coherence();

	/* 100MHz reference, driver mode, reference output enabled */
	y[PhyRefclk] |= 1<<10;
	y[PhyRefclk] &= ~(3<<8);
	y[PhyRefclk] |= 1<<8;
	y[PhyPll1] &= ~0xf000;
	y[PhyPll1] |= 0x2000;
	y[PhyPll5] |= 1<<4;
	y[PhyPll1] &= 0xfff0ffff;		/* no spread spectrum */
	y[PhyClkCfg] = 0x00000b78;
	y[PhyForceRcv] = 0x00000400;
	coherence();

	for(i = 0; i < RcalWait; i++){
		if(y[PhyRcal] & PhyRtermDone)
			return;
		microdelay(10);
	}
	print("pciek1x: combo PHY rterm timed out\n");
}

/* Program the calibration codes into each lane's PLL. */
static void
rtermforce(Pcieport *p, u32int rcal)
{
	u32int *y;
	uint i;

	y = p->phy_r;
	for(i = 0; i < p->nlanes; i++){
		y[PhyPll9 + i*PhyLane1] = (y[PhyPll9 + i*PhyLane1] & ~(0xf<<8))
			| ((rcal & 0xf) << 8);
		y[PhyRx4 + i*PhyLane1] &= ~(1<<5);
		y[PhyTx1 + i*PhyLane1] = (y[PhyTx1 + i*PhyLane1] & ~(0xf<<12))
			| (((rcal>>4) & 0xf) << 12);
		y[PhyTx1 + i*PhyLane1] |= 1<<25;
	}
	y[PhyRcCal2] &= ~(0x7<<29);
	y[PhyRcCal2] |= 0x3<<29;
	for(i = 0; i < p->nlanes; i++){
		y[PhyRcCal2 + i*PhyLane1] &= ~(1<<22);
		y[PhyRcCal2 + i*PhyLane1] |= 1<<22;
	}
	coherence();
}

/* Clock the port, release its reset and start its PLL. */
static void
initphy(Pcieport *p)
{
	u32int *y;
	uint i;

	p->apmu_r[DevCmd] &= ~0x7f;		/* ltssm and clocks off */
	coherence();
	p->apmu_r[CtrlLogic] |= SoftReset;
	coherence();
	delay(2);
	p->apmu_r[CtrlLogic] &= ~SoftReset;
	coherence();
	p->apmu_r[DevCmd] |= 0x3f;		/* clocks on */
	coherence();

	rtermforce(p, p->phy0_r[PhyRcal]);
	p->apmu_r[DevCmd] &= ~HoldPhyRst;
	coherence();

	y = p->phy_r;
	for(i = 0; i < 2; i++){			/* both lane slots */
		y[PhyRefclk + i*PhyLane1] |= 1<<10;
		y[PhyRefclk + i*PhyLane1] &= ~(3<<8);
		y[PhyRefclk + i*PhyLane1] |= 1<<8;
	}
	y[PhyPll1] &= ~0xf000;
	y[PhyPll1] |= 0x2000;
	y[PhyPll5] |= 1<<4;
	y[PhyPll1] &= 0xfff0ffff;		/* no spread spectrum */
	y[PhyClkCfg] = 0x00000b78;
	y[PhyClkCfg + PhyLane1] = 0x00000b78;
	y[PhyForceRcv] = 0x00000400;
	coherence();

	for(i = 0; i < PllWait; i++){
		if(y[PhyClkCfg] & PhyPllLock)
			return;
		microdelay(10);
	}
	print("pciek1x: %s PLL did not lock\n", p->name);
}

/*
 * Configure the root port to forward config requests to bus 1 and
 * present a PCI-PCI bridge.
 */
static void
rcsetup(Pcieport *p)
{
	u32int *d, v;

	d = p->dbi_r;
	d[MiscControl1] |= DbiRwEn;		/* allow read-only writes */
	coherence();

	d[PciVID/4] = 0x0001201f;		/* vendor 0x201f, device 0x0001 */
	d[PciBAR0/4] = 0x00000004;
	d[PciBAR1/4] = 0x00000000;

	v = d[PciINTL/4];
	d[PciINTL/4] = (v & 0xffff00ff) | 0x100;	/* interrupt pin INTA */

	v = d[PciPBN/4];
	d[PciPBN/4] = (v & 0xff000000) | 0x00ff0100;	/* bus 0/1/255 */

	v = d[PciPCR/4];
	d[PciPCR/4] = (v & 0xffff0000) | 0x107;	/* io|mem|master|serr */

	v = d[PciRID/4];
	d[PciRID/4] = (v & 0xffff) | 0x0604<<16;	/* PCI-PCI bridge */

	v = d[LinkWidthSpeed];
	d[LinkWidthSpeed] = v | LinkSpeedChange;
	coherence();

	d[PciBAR0/4] = 0;
	coherence();

	d[MiscControl1] &= ~DbiRwEn;
	coherence();
}

/*
 * Config-space access.  The root port's own space is in DBI; a
 * device behind it needs an iATU window pointed at that bus, device
 * and function, after which the local config window serves the
 * register.
 */
static int
k1cfg(int tbdf, int rno, int data, int read, int size)
{
	Pcieport *p;
	uchar *b;
	u32int target, hip;
	int bus, dev, fn, i, reg;

	p = pciport;
	if(p == nil)
		return read? -1: data;
	bus = BUSBNO(tbdf);
	dev = BUSDNO(tbdf);
	fn = BUSFNO(tbdf);
	if(bus == 0){
		if(dev != 0 || fn != 0)
			return read? -1: data;
		b = (uchar*)p->dbi_r;
	}else{
		/*
		 * The config aperture is served by outbound region 0; its
		 * target carries the bus in bits 31:24, device in 23:19 and
		 * function in 18:16.  A PCIe link has only device 0
		 * (multifunction devices use function numbers), so the scan
		 * probes device 0 only (see pcimaxdno below).
		 */
		reg = 0;
		target = (u32int)bus<<24 | (u32int)dev<<19 | (u32int)fn<<16;
		hip = (u32int)(p->config + ConfigSize - 1);
		p->atu_r[reg + AtuLowerBase] = (u32int)p->config;
		p->atu_r[reg + AtuUpperBase] = 0;
		p->atu_r[reg + AtuLimit] = hip;
		p->atu_r[reg + AtuUpperLimit] = 0;
		p->atu_r[reg + AtuLowerTarget] = target;
		p->atu_r[reg + AtuUpperTarget] = 0;
		coherence();
		p->atu_r[reg + AtuCtrl1] = bus == 1? AtuTypeCfg0: AtuTypeCfg1;
		p->atu_r[reg + AtuCtrl2] = AtuEnable;
		coherence();
		for(i = 0; i < 100; i++){
			if(p->atu_r[reg + AtuCtrl2] & AtuEnable)
				break;
			delay(1);
		}
		b = (uchar*)p->conf_r;
	}
	if(read){
		switch(size){
		case 1:	return b[rno];
		case 2:	return *(u16int*)(b+rno);
		case 4:	return *(u32int*)(b+rno);
		}
	}else{
		switch(size){
		case 1:	b[rno] = data; break;
		case 2:	*(u16int*)(b+rno) = data; break;
		case 4:	*(u32int*)(b+rno) = data; break;
		}
		coherence();
	}
	return read? -1: data;
}

static int
k1cfgrw8(int tbdf, int rno, int data, int read)
{
	return k1cfg(tbdf, rno, data, read, 1);
}

static int
k1cfgrw16(int tbdf, int rno, int data, int read)
{
	return k1cfg(tbdf, rno, data, read, 2);
}

static int
k1cfgrw32(int tbdf, int rno, int data, int read)
{
	return k1cfg(tbdf, rno, data, read, 4);
}

static Pcihost k1host = {
	"k1-dwc",
	k1cfgrw8,
	k1cfgrw16,
	k1cfgrw32,
};

static int
portmap(Pcieport *p)
{
	p->dbi_r = vmap(p->dbi, 0x1000);
	p->atu_r = vmap(p->atu, 0x1000);
	p->conf_r = vmap(p->config, ConfigSize);
	p->apmu_r = vmap(p->apmu, 0x10);
	p->conf0_r = vmap(p->conf0, 0x10);
	p->ahb_r = vmap(p->ahb, 0x1000);
	p->phy_r = vmap(p->phy, 0x1000);
	p->phy0_r = vmap(p->phy0, 0x1000);
	if(p->dbi_r == nil || p->atu_r == nil || p->conf_r == nil
	|| p->apmu_r == nil || p->conf0_r == nil || p->ahb_r == nil
	|| p->phy_r == nil || p->phy0_r == nil){
		print("pciek1x: %s cannot map registers\n", p->name);
		return -1;
	}
	return 0;
}

/*
 * Legacy INTx: downstream devices assert INTA..INTD, which the
 * wrapper collects in one status word and signals on a single PLIC
 * source.  A device's own status tells it whether the interrupt is
 * its, so offer it to every registered handler.
 */
static struct {
	void	(*f)(Ureg*, void*);
	void	*a;
} pcievec[8];

static void
k1pcienable(int tbdf, void (*f)(Ureg*, void*), void *a)
{
	int i;

	USED(tbdf);
	for(i = 0; i < nelem(pcievec); i++)
		if(pcievec[i].f == nil){
			pcievec[i].f = f;
			pcievec[i].a = a;
			return;
		}
	print("pciek1x: too many PCI interrupt handlers\n");
}

static void
k1pcidisable(int tbdf, void (*f)(Ureg*, void*), void *a)
{
	int i;

	USED(tbdf);
	for(i = 0; i < nelem(pcievec); i++)
		if(pcievec[i].f == f && pcievec[i].a == a)
			pcievec[i].f = nil;
}

static void
k1pcieintr(Ureg *u, void *a)
{
	Pcieport *p;
	u32int st;
	int i;

	p = a;
	st = p->ahb_r[AhbIntxStatus];
	if((st & IntxBits) == 0)
		return;
	for(i = 0; i < nelem(pcievec); i++)
		if(pcievec[i].f != nil)
			pcievec[i].f(u, pcievec[i].a);
	p->ahb_r[AhbIntxStatus] = st & IntxBits;	/* write 1 to clear */
	coherence();
}

/*
 * Outbound memory region 1 lets the CPU reach the device BARs that
 * pcibusmap placed in [mem, mem+size); inbound region 0 lets device
 * DMA reach RAM.  PCIWADDR is the identity on this kernel and all
 * RAM is below 4G, so both windows are 1:1.
 */
static void
k1maps(Pcieport *p)
{
	uint reg;
	u32int hi;

	reg = 1*AtuStride;
	hi = (u32int)(p->mem + p->memsize - 1);
	p->atu_r[reg + AtuLowerBase] = (u32int)p->mem;
	p->atu_r[reg + AtuUpperBase] = 0;
	p->atu_r[reg + AtuLimit] = hi;
	p->atu_r[reg + AtuUpperLimit] = 0;
	p->atu_r[reg + AtuLowerTarget] = (u32int)p->mem;
	p->atu_r[reg + AtuUpperTarget] = 0;
	coherence();
	p->atu_r[reg + AtuCtrl1] = AtuTypeMem;
	p->atu_r[reg + AtuCtrl2] = AtuEnable;
	coherence();

	reg = AtuInbound;
	p->atu_r[reg + AtuLowerBase] = 0;
	p->atu_r[reg + AtuUpperBase] = 0;
	p->atu_r[reg + AtuLimit] = 0xffffffff;
	p->atu_r[reg + AtuUpperLimit] = 0;
	p->atu_r[reg + AtuLowerTarget] = 0;
	p->atu_r[reg + AtuUpperTarget] = 0;
	coherence();
	p->atu_r[reg + AtuCtrl1] = AtuTypeMem;
	p->atu_r[reg + AtuCtrl2] = AtuEnable;
	coherence();
}

static void
k1intxinit(Pcieport *p)
{
	p->ahb_r[AhbIntxEnSet] |= IntxBits;
	p->ahb_r[AhbIrqEn] |= AhbIrqEnable;
	coherence();
	intrenable(p->irq, k1pcieintr, p, BUSUNKNOWN, "pcie");
}

/*
 * Register this port as the active host bridge and enumerate it.
 * Only one port can be enumerated: the PCI core keeps one bus-number
 * space and one config backend.
 */
static void
k1pciinit(Pcieport *p)
{
	Pcidev *root;
	uvlong base, used;
	ulong ioa;
	int i;

	pciport = p;
	pcihostregister(&k1host);
	pciintrhost(k1pcienable, k1pcidisable);
	fmtinstall('T', tbdffmt);
	/* a PCIe link has only device 0; probing dev>0 reads phantoms */
	pcimaxdno = 0;

	/*
	 * u-boot may have left translation windows set up for its own
	 * boot device, and a window it owns can shadow the one we set
	 * for a config access.  Disable them all first.
	 */
	for(i = 0; i < AtuRegions; i++){
		p->atu_r[i*AtuStride + AtuCtrl2] = 0;
		p->atu_r[AtuInbound + i*AtuStride + AtuCtrl2] = 0;
	}
	coherence();

	pciscan(0, &root, nil);
	if(root == nil){
		print("pciek1x: %s no devices\n", p->name);
		return;
	}

	base = p->mem;
	ioa = 0;
	pcibusmap(root, &base, &ioa, 0);
	used = base - p->mem;
	if(used > p->memsize)
		print("pciek1x: %s BARs need %#llux, window %#llux\n",
			p->name, used, p->memsize);
	base = p->mem;
	ioa = 0;
	pcibusmap(root, &base, &ioa, 1);

	k1maps(p);
	k1intxinit(p);

	if(getconf("*pcihinv"))
		pcihinv(root);
}

static void
bringup(Pcieport *p)
{
	u32int v;
	int i;

	/* hold the PHY in reset, then release the port's clock gate */
	p->apmu_r[DevCmd] |= HoldPhyRst;
	coherence();
	p->apmu_r[DevCmd] = (p->apmu_r[DevCmd] & ~(1<<8)) | 0x38;
	coherence();

	if(!combo_done){
		portarterm(p);
		combo_done = 1;
	}
	p->conf0_r[0] &= ~Conf0Combo;		/* combo PHY off again */
	coherence();

	initphy(p);

	/* root complex, Vaux present, drive PERST# ourselves */
	p->apmu_r[DevCmd] |= DeviceRc | AuxPwrDet;
	p->apmu_r[CtrlLogic] |= IgnorePerstn;
	coherence();

	p->apmu_r[DevCmd] |= RcPerst;		/* assert PERST# */
	coherence();
	delay(100);
	p->apmu_r[DevCmd] &= ~RcPerst;		/* and release it */
	coherence();

	/* start link training */
	p->apmu_r[DevCmd] |= LtssmEn;
	p->apmu_r[DevCmd] &= ~HoldPhyRst;
	coherence();

	for(i = 0; i < LinkWait; i++){
		v = p->ahb_r[AhbLinkSts];
		if((v & (AhbLinkSmlh|AhbLinkRdlh)) == (AhbLinkSmlh|AhbLinkRdlh))
			break;
		delay(10);
	}
	if(i == LinkWait){
		print("pciek1x: %s link down\n", p->name);
		return;
	}
	print("pciek1x: %s link up\n", p->name);
	rcsetup(p);
	if(!pcidone){
		pcidone = 1;
		k1pciinit(p);
	}
}

void
pciek1xlink(void)
{
	Pcieport *p;

	if(!dtbsocmatch("spacemit,k1"))
		return;
	for(p = ports; p < ports+nelem(ports); p++){
		if(portmap(p) < 0)
			continue;
		bringup(p);
	}
}
