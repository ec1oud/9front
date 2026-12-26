/*
 * SpacemiT K3 PCIe root complex (Synopsys DesignWare PCIe core).
 *
 * Port A is the x4 port used for NVMe on the laptop.  Its registers
 * are decoded at 0x8000_0000 and its AXI slave (DEV) window at
 * 0x11_0000_0000, above RAM; addrmap.c identity-maps that window as
 * IO so vmap() can reach the config window and BARs.  The two
 * dedicated PCIe PHY lane groups (phy0/phy1) are brought up through
 * their own registers, calibrated via the APB spare block.
 *
 * The unrolled iATU translates CPU addresses to PCI bus addresses:
 * outbound region 0 is retargeted for config accesses through the
 * "config" window, outbound region 1 covers the BAR window, and the
 * eight inbound regions map device DMA to RAM.  RAM starts above
 * 4GiB on the K3, so the inbound regions are programmed as eight
 * 4GiB identity windows covering 4-36GiB.
 *
 * The combo USB/PCIe lane mux is set to PCIe A x4 here; the USB
 * driver sets the USB bits for ports B/C/D without disturbing it.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../port/pci.h"
#include "../pcihost.h"
#include "k3fns.h"

/* port A AXI slave window, mapped as IO by addrmap.c */
#define	ConfigBase	0x1100000000ULL
#define	MemBase		0x1110000000ULL

enum {
	/* fixed K3 port A registers */
	DbiBase		= 0x80000000,
	AtuBase		= 0x80300000,
	AtuSize		= 0x4000,
	LinkBase	= 0x82900000,
	ConfigSize	= 0x10000,
	MemSize		= 0x10000000,
	Irq		= 141,

	/* APMU */
	ApmuBase	= 0xd4282800,
	ApmuLen		= 0x400,
	PcieReset	= 0x1f0/4,	/* PCIE_CLK_RES_CTRL_PORTA */
	PcieCtrl	= 0x1f4/4,	/* PCIE_CTRL_LOGIC_PORTA */
	PcieSubsysMgmt	= 0x1d8/4,

	/* PCIE_CLK_RES_CTRL */
	Clocks		= 0x7,
	Resets		= 0x38,
	LtssmEn		= 1<<6,
	AuxPwrDet	= 1<<9,
	HoldPhyRst	= 1u<<30,
	DeviceType	= 1u<<31,	/* 1 = endpoint, 0 = root complex */

	/* PCIE_CTRL_LOGIC */
	SoftReset	= 1<<0,
	PerstnOe	= 1<<24,
	PerstnOut	= 1<<25,
	IgnorePerstn	= 1u<<31,

	/* PCIE_SUBSYS_MGMT lane matrix */
	NonX8		= 1<<4,
	PcieBx2		= 1<<3,

	/* phy_ahb wrapper (word offsets) */
	AhbIrqEn	= 0x000/4,
	AhbLinkSts	= 0x004/4,
	IntxStatus	= 0x008/4,
	IntxEnSet	= 0x00c/4,
	IntrStatus	= 0x010/4,
	IntrEnable	= 0x014/4,
	AddrIntrStatus1	= 0x018/4,
	IrqEnable	= 1<<0,
	LinkUpBits	= (1<<1)|(1<<12),
	IntxBits	= 0xf<<6,
	MsiCtrlInt	= 1<<11,

	/* DWC DBI port logic */
	MiscControl1	= 0x8bc/4,
	DbiRwEn		= 1<<0,
	PortLinkControl	= 0x710/4,
	PortLinkDllEn	= 1<<5,
	PortLinkFast	= 1<<7,
	PortLinkModeMask = 0x3f<<16,
	PortLinkMode4	= 0x7<<16,
	LinkWidthSpeed	= 0x80c/4,
	LinkWidthMask	= 0x1f<<8,
	LinkWidth4	= 0x4<<8,
	LinkSpeedChange	= 1<<17,
	Gen3EqControl	= 0x8a8/4,
	Gen3PsVecMask	= 0xffff<<8,
	Gen3PsVecVal	= 0x80<<8,
	CoherencyCtl3	= 0x8e8/4,
	CoherencyMask	= 0xf<<11,
	CoherencyVal	= 0xf<<11,

	/* iATU, unrolled */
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
	AtuStride	= 0x200/4,
	AtuInbound	= 0x100/4,
	AtuRegions	= 8,

	/* PCIe PHY, offsets relative to a lane group */
	PhyResetCfg	= 0x004/4,
	PhyEnSampleAfterLock = 1<<6,
	PhyClkCfg	= 0x008/4,
	PhyPllReady	= 1<<0,
	PhySwInitDone	= 1<<11,
	PhyModeCfg	= 0x00c/4,
	PhyDynamicLock	= 1<<2,
	PhyPuSel	= 0x040/4,
	PhyPuSelSendDummy = 1<<13,
	PhyRxReg1	= 0x050/4,
	PhyRxRefclkDriver = 1<<0,
	PhyRxSelTriCode	= 1<<2,
	PhyRxLegacy	= 0x65<<8,
	PhyPllReg1	= 0x058/4,
	PhyPllFrefMask	= 0xf<<12,
	PhyPllFrefVal	= 0x2<<12,
	PhyPllSscMask	= 0xf<<24,
	PhyPllReg2	= 0x05c/4,
	PhyPllBit20	= 1<<20,
	PhySelRef100	= 1<<21,
	PhyRxRegA	= 0x060/4,
	PhyRxRegAVal	= 0xdf987810u,
	PhyRxRegB	= 0x064/4,
	PhyRxRegBVal	= 0x002888b4u,
	PhyLane1	= 0x400/4,
	Phy0Base	= 0x81d00000,
	Phy1Base	= 0x81e00000,

	/* APB spare PHY calibration */
	ApbSpareBase	= 0xd4090000,
	ApbSpareLen	= 0x200,
	ApbPuCal	= 0x178/4,
	PuCal		= 1<<17,
	ApbRcalHsio	= 0x17c/4,
	PuCalDone	= 1<<8,
	RcalOvrdPtrim	= 0xfu<<20,
	RcalOvrdNtrim	= 0xfu<<24,
	RcalOvrdPtrimEn	= 1<<28,
	RcalOvrdNtrimEn	= 1<<29,
	RcalOvrdStableVal = 1<<30,
	RcalOvrdStableEn = 1u<<31,
	RcalNtrimDefault = 0x6,
	RcalPtrimDefault = 0xa,

	RcalWait	= 4000,		/* * 500us */
	PllWait		= 1000,		/* * 500us */
	LinkWait	= 500,		/* * 10ms */
};

typedef struct Pcie Pcie;
struct Pcie {
	u32int	*dbi;
	u32int	*atu;
	u32int	*conf;
	u32int	*link;
	u32int	*apmu;
	u32int	*apbspare;
};

static Pcie pcie;

static void
dbiwen(int on)
{
	if(on)
		pcie.dbi[MiscControl1] |= DbiRwEn;
	else
		pcie.dbi[MiscControl1] &= ~DbiRwEn;
	coherence();
}

static int
pciefindcap(void)
{
	int i, p, v;

	p = pcie.dbi[PciCAP/4] & 0xff;
	for(i = 0; i < 48 && p >= 0x40; i++){
		v = pcie.dbi[p/4];
		if((v & 0xff) == PciCapPCIe)
			return p;
		p = (v >> 8) & 0xfc;
	}
	return -1;
}

static void
disableaspm(void)
{
	int cap;

	if((cap = pciefindcap()) < 0)
		return;
	/* clear PCI_EXP_LNKCAP_ASPM_L1 in the link capabilities */
	pcie.dbi[(cap + 0x0c)/4] &= ~(1<<11);
	coherence();
}

static void
phycalibrate(void)
{
	u32int *apb, v;
	int i;

	apb = pcie.apbspare;
	if(apb[ApbRcalHsio] & PuCalDone)
		return;
	apb[ApbPuCal] |= PuCal;
	coherence();
	for(i = 0; i < RcalWait; i++){
		if(apb[ApbRcalHsio] & PuCalDone)
			return;
		microdelay(500);
	}
	print("pciek3: PHY calibration timeout, forcing trim\n");
	v = apb[ApbRcalHsio];
	v &= ~(RcalOvrdPtrimEn|RcalOvrdNtrimEn|RcalOvrdStableVal|
		RcalOvrdPtrim|RcalOvrdNtrim);
	v |= RcalOvrdPtrimEn|RcalOvrdNtrimEn|RcalOvrdStableVal|
		RcalPtrimDefault<<20|RcalNtrimDefault<<24|
		RcalOvrdStableEn;
	apb[ApbRcalHsio] = v;
	coherence();
}

/*
 * One PCIe lane group: lane registers at 0x000 and 0x400; the PLL
 * and reference clock registers are in lane 0.
 */
static int
phyinit(uvlong base, int nlanes)
{
	u32int *r, *l, v;
	int i;

	r = vmap(base, 0x1000);
	if(r == nil){
		print("pciek3: cannot map phy %#llux\n", base);
		return -1;
	}

	v = r[PhyPllReg1];
	v = (v & ~PhyPllFrefMask) | PhyPllFrefVal;
	r[PhyPllReg1] = v;

	v = r[PhyPllReg2];
	v &= ~PhySelRef100;
	r[PhyPllReg2] = v;

	for(i = 0; i < nlanes; i++){
		l = r + i*PhyLane1;
		v = l[PhyRxReg1];
		v &= ~3;
		l[PhyRxReg1] = v;
	}

	v = r[PhyPllReg2];
	v |= PhyPllBit20;
	r[PhyPllReg2] = v;

	r[PhyRxReg1] = PhyRxRefclkDriver | PhyRxSelTriCode | PhyRxLegacy;

	v = r[PhyPllReg1];
	v &= ~PhyPllSscMask;
	r[PhyPllReg1] = v;

	for(i = 0; i < nlanes; i++){
		l = r + i*PhyLane1;

		v = l[PhyPuSel];
		v |= PhyPuSelSendDummy;
		l[PhyPuSel] = v;

		v = l[PhyResetCfg];
		v &= ~PhyEnSampleAfterLock;
		l[PhyResetCfg] = v;

		v = l[PhyModeCfg];
		v |= PhyDynamicLock;
		l[PhyModeCfg] = v;

		l[PhyRxRegA] = PhyRxRegAVal;
		v = l[PhyRxRegB];
		v = (v & ~0xffffff) | PhyRxRegBVal;
		l[PhyRxRegB] = v;

		v = l[PhyClkCfg];
		v |= PhySwInitDone;
		l[PhyClkCfg] = v;
	}
	coherence();

	for(i = 0; i < PllWait; i++){
		if(r[PhyClkCfg] & PhyPllReady)
			break;
		microdelay(500);
	}
	vunmap(r, 0x1000);
	if(i == PllWait){
		print("pciek3: phy %#llux PLL timeout\n", base);
		return -1;
	}
	return 0;
}

static void
rcsetup(void)
{
	u32int *d, v;
	int cap;

	d = pcie.dbi;
	dbiwen(1);

	v = d[Gen3EqControl];
	v = (v & ~Gen3PsVecMask) | Gen3PsVecVal;
	d[Gen3EqControl] = v;

	v = d[CoherencyCtl3];
	v = (v & ~CoherencyMask) | CoherencyVal;
	d[CoherencyCtl3] = v;

	d[PciVID/4] = 0x0002201f;		/* vendor 0x201f, device 0x0002 */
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

	v = d[PortLinkControl];
	v &= ~(PortLinkFast|PortLinkModeMask);
	v |= PortLinkDllEn|PortLinkMode4;
	d[PortLinkControl] = v;

	v = d[LinkWidthSpeed];
	v &= ~LinkWidthMask;
	v |= LinkWidth4|LinkSpeedChange;
	d[LinkWidthSpeed] = v;

	if((cap = pciefindcap()) >= 0){
		v = d[(cap + 0x0c)/4];
		v = (v & ~0xf) | 0x3;		/* max link speed gen3 */
		d[(cap + 0x0c)/4] = v;
		v = d[(cap + 0x30)/4];
		v = (v & ~0xf) | 0x3;		/* LNKCTL2 target link speed */
		d[(cap + 0x30)/4] = v;
	}
	coherence();

	d[PciBAR0/4] = 0;
	coherence();

	dbiwen(0);
}

/*
 * Config-space access.  The root port's own space is in DBI; a
 * device behind it needs an iATU window pointed at that bus, device
 * and function.
 */
static int
k3cfg(int tbdf, int rno, int data, int read, int size)
{
	uchar *b;
	u32int target, lim;
	int bus, dev, fn, reg, i;

	if(pcie.dbi == nil)
		return read? -1: data;
	bus = BUSBNO(tbdf);
	dev = BUSDNO(tbdf);
	fn = BUSFNO(tbdf);
	if(bus == 0){
		if(dev != 0 || fn != 0)
			return read? -1: data;
		b = (uchar*)pcie.dbi;
	}else{
		target = (u32int)bus<<24 | (u32int)dev<<19 | (u32int)fn<<16;
		reg = 0;
		pcie.atu[reg + AtuCtrl2] = 0;
		coherence();
		pcie.atu[reg + AtuLowerBase] = (u32int)ConfigBase;
		pcie.atu[reg + AtuUpperBase] = (u32int)(ConfigBase>>32);
		lim = (u32int)(ConfigBase + ConfigSize - 1);
		pcie.atu[reg + AtuLimit] = lim;
		pcie.atu[reg + AtuUpperLimit] = (u32int)((ConfigBase + ConfigSize - 1)>>32);
		pcie.atu[reg + AtuLowerTarget] = target;
		pcie.atu[reg + AtuUpperTarget] = 0;
		coherence();
		pcie.atu[reg + AtuCtrl1] = bus == 1? AtuTypeCfg0: AtuTypeCfg1;
		pcie.atu[reg + AtuCtrl2] = AtuEnable;
		coherence();
		for(i = 0; i < 100; i++){
			if(pcie.atu[reg + AtuCtrl2] & AtuEnable)
				break;
			delay(1);
		}
		b = (uchar*)pcie.conf;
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
k3cfgrw8(int tbdf, int rno, int data, int read)
{
	return k3cfg(tbdf, rno, data, read, 1);
}

static int
k3cfgrw16(int tbdf, int rno, int data, int read)
{
	return k3cfg(tbdf, rno, data, read, 2);
}

static int
k3cfgrw32(int tbdf, int rno, int data, int read)
{
	return k3cfg(tbdf, rno, data, read, 4);
}

static Pcihost k3host = {
	"k3-dwc",
	k3cfgrw8,
	k3cfgrw16,
	k3cfgrw32,
};

/*
 * Legacy INTx: downstream devices assert INTA..INTD, which the
 * wrapper collects in one status word and signals on one APLIC
 * source.
 */
static struct {
	void	(*f)(Ureg*, void*);
	void	*a;
} pcievec[8];

static void
k3pcienable(int tbdf, void (*f)(Ureg*, void*), void *a)
{
	int i;

	USED(tbdf);
	for(i = 0; i < nelem(pcievec); i++)
		if(pcievec[i].f == nil){
			pcievec[i].f = f;
			pcievec[i].a = a;
			return;
		}
	print("pciek3: too many PCI interrupt handlers\n");
}

static void
k3pcidisable(int tbdf, void (*f)(Ureg*, void*), void *a)
{
	int i;

	USED(tbdf);
	for(i = 0; i < nelem(pcievec); i++)
		if(pcievec[i].f == f && pcievec[i].a == a)
			pcievec[i].f = nil;
}

static void
k3pcieintr(Ureg *u, void *a)
{
	u32int s0, s1, s2;
	int i;

	USED(a);
	s0 = pcie.link[IntxStatus];
	s1 = pcie.link[IntrStatus];
	s2 = pcie.link[AddrIntrStatus1];
	if((s0|s1|s2) == 0)
		return;
	pcie.link[IntxStatus] = s0;
	pcie.link[IntrStatus] = s1;
	pcie.link[AddrIntrStatus1] = s2;
	coherence();
	if((s0 & IntxBits) == 0)
		return;
	for(i = 0; i < nelem(pcievec); i++)
		if(pcievec[i].f != nil)
			pcievec[i].f(u, pcievec[i].a);
}

static void
atuDisable(void)
{
	int i;

	for(i = 0; i < AtuRegions; i++){
		pcie.atu[i*AtuStride + AtuCtrl2] = 0;
		pcie.atu[AtuInbound + i*AtuStride + AtuCtrl2] = 0;
	}
	coherence();
}

/*
 * Outbound region 1 covers the BAR window; the eight inbound
 * regions identity-map 4GiB of DMA space each, which covers all of
 * K3's RAM (4GiB-36GiB).
 */
static void
k3maps(void)
{
	u32int *a;
	uvlong base, lim;
	int i, reg;

	a = pcie.atu;

	reg = AtuStride;
	base = MemBase;
	lim = MemBase + MemSize - 1;
	a[reg + AtuLowerBase] = (u32int)base;
	a[reg + AtuUpperBase] = (u32int)(base>>32);
	a[reg + AtuLimit] = (u32int)lim;
	a[reg + AtuUpperLimit] = (u32int)(lim>>32);
	a[reg + AtuLowerTarget] = (u32int)base;
	a[reg + AtuUpperTarget] = (u32int)(base>>32);
	coherence();
	a[reg + AtuCtrl1] = AtuTypeMem;
	a[reg + AtuCtrl2] = AtuEnable;
	coherence();

	for(i = 0; i < AtuRegions; i++){
		reg = AtuInbound + i*AtuStride;
		base = (uvlong)(i + 1) << 32;
		lim = base + 0xffffffffULL;
		a[reg + AtuLowerBase] = (u32int)base;
		a[reg + AtuUpperBase] = (u32int)(base>>32);
		a[reg + AtuLimit] = (u32int)lim;
		a[reg + AtuUpperLimit] = (u32int)(lim>>32);
		a[reg + AtuLowerTarget] = (u32int)base;
		a[reg + AtuUpperTarget] = (u32int)(base>>32);
		coherence();
		a[reg + AtuCtrl1] = AtuTypeMem;
		a[reg + AtuCtrl2] = AtuEnable;
		coherence();
	}
}

static void
intxinit(void)
{
	pcie.link[IntxEnSet] |= IntxBits;
	pcie.link[AhbIrqEn] |= IrqEnable;
	coherence();
	intrenable(Irq, k3pcieintr, nil, BUSUNKNOWN, "pcie");
}

/*
 * Bring port A from reset through link training.
 */
static int
bringup(void)
{
	u32int *a, *d, v, s0, s1, s2;
	int i;

	a = pcie.apmu;
	d = pcie.dbi;

	/* PCIe A x4; leave the USB combo bits for the USB driver */
	v = a[PcieSubsysMgmt];
	v = (v & ~(NonX8|PcieBx2)) | NonX8;
	a[PcieSubsysMgmt] = v;
	coherence();

	a[PcieReset] &= ~LtssmEn;
	coherence();

	a[PcieCtrl] |= SoftReset;
	v = a[PcieCtrl];
	coherence();
	delay(2);
	a[PcieCtrl] &= ~SoftReset;
	coherence();

	v = a[PcieReset];
	v &= ~DeviceType;
	v |= Clocks|Resets|AuxPwrDet;
	v &= ~HoldPhyRst;
	a[PcieReset] = v;
	coherence();

	phycalibrate();
	if(phyinit(Phy0Base, 2) < 0 || phyinit(Phy1Base, 2) < 0)
		return -1;

	a[PcieCtrl] |= IgnorePerstn|PerstnOe|PerstnOut;
	coherence();
	microdelay(1500);
	a[PcieCtrl] &= ~PerstnOut;
	coherence();
	delay(100);
	a[PcieCtrl] |= PerstnOut|PerstnOe;
	coherence();

	dbiwen(1);
	v = d[Gen3EqControl];
	v = (v & ~Gen3PsVecMask) | Gen3PsVecVal;
	d[Gen3EqControl] = v;
	d[PciVID/4] = 0x0002201f;		/* vendor 0x201f, device 0x0002 */
	disableaspm();
	coherence();
	dbiwen(0);

	v = a[PcieReset];
	v &= ~HoldPhyRst;
	v |= LtssmEn;
	a[PcieReset] = v;
	coherence();

	pcie.link[IntrEnable] |= MsiCtrlInt;
	pcie.link[AhbIrqEn] |= IrqEnable;
	s0 = pcie.link[IntxStatus];
	s1 = pcie.link[IntrStatus];
	s2 = pcie.link[AddrIntrStatus1];
	pcie.link[IntxStatus] = s0;
	pcie.link[IntrStatus] = s1;
	pcie.link[AddrIntrStatus1] = s2;
	coherence();

	for(i = 0; i < LinkWait; i++){
		v = pcie.link[AhbLinkSts];
		if((v & LinkUpBits) == LinkUpBits)
			break;
		delay(10);
	}
	if(i == LinkWait){
		print("pciek3: port A link down\n");
		return -1;
	}
	print("pciek3: port A link up\n");
	return 0;
}

static int
portmap(void)
{
	pcie.dbi = vmap(DbiBase, 0x1000);
	pcie.atu = vmap(AtuBase, AtuSize);
	pcie.conf = vmap(ConfigBase, ConfigSize);
	pcie.link = vmap(LinkBase, 0x1000);
	pcie.apmu = vmap(ApmuBase, ApmuLen);
	pcie.apbspare = vmap(ApbSpareBase, ApbSpareLen);
	if(pcie.dbi == nil || pcie.atu == nil || pcie.conf == nil
	|| pcie.link == nil || pcie.apmu == nil || pcie.apbspare == nil){
		print("pciek3: cannot map port A registers\n");
		return -1;
	}
	return 0;
}

static void
pciinit(void)
{
	Pcidev *root;
	uvlong base, used;
	ulong ioa;

	pcihostregister(&k3host);
	pciintrhost(k3pcienable, k3pcidisable);
	fmtinstall('T', tbdffmt);
	pcimaxdno = 0;

	atuDisable();
	pciscan(0, &root, nil);
	if(root == nil){
		print("pciek3: no devices\n");
		return;
	}

	base = MemBase;
	ioa = 0;
	pcibusmap(root, &base, &ioa, 0);
	used = base - MemBase;
	if(used > MemSize)
		print("pciek3: BARs need %#llux, window %#llux\n", used, MemSize);
	base = MemBase;
	ioa = 0;
	pcibusmap(root, &base, &ioa, 1);

	/*
	 * The BAR window sits above 4GiB, so the root port's 32-bit
	 * memory window cannot describe it.  Put it in the 64-bit
	 * prefetchable window as well.
	 */
	dbiwen(1);
	base = MemBase;
	used = MemBase + MemSize - 1;
	pcie.dbi[PciPMBR/4] = (used & 0xfff00000) | ((base & 0xfff00000)>>16);
	pcie.dbi[PciPUBR/4] = base>>32;
	pcie.dbi[PciPULR/4] = used>>32;
	coherence();
	dbiwen(0);

	k3maps();
	intxinit();

	if(getconf("*pcihinv"))
		pcihinv(root);
}

void
pciek3link(void)
{
	Dtbnode *n;

	if(!dtbsocmatch("spacemit,k3"))
		return;
	n = dtbfind("spacemit,k1-pcie", DbiBase);
	if(n == nil || !n->ok)
		return;
	if(portmap() < 0)
		return;
	if(bringup() < 0)
		return;
	rcsetup();
	pciinit();
}
