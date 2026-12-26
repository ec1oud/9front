/*
 * SpacemiT K3 USB3 host controllers (DWC3 xHCI), ports B, C and D.
 *
 * Each port has its own DWC3 controller, USB2 PHY, USB3/combo PHY and
 * clock/reset bits in the APMU.  The SuperSpeed PHYs of these ports
 * are the PCIe/USB combo PHYs; PCIE_SUBSYS_MGMT selects USB or PCIe
 * per lane and must keep PCIe A in x4 mode.  PMU_USB3_WAKE_CLR_x
 * bit 21 drives the port's VBUS_DRV signal.
 *
 * usb2@c0a00000 is a separate USB2-only controller handled by
 * usbxhcipicoitx.c; the front Type-C DRD port is usbxhciotg.c.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../port/error.h"
#include "../port/usb.h"
#include "../port/usbxhci.h"

enum {
	XhciLen		= 0x10000,
	Usb2PhyLen	= 0x200,
	Usb3PhyLen	= 0x200,

	ApmuBase	= 0xd4282800,
	ApmuLen		= 0x400,
	UsbClkRes	= 0x5c/4,
	Usb2ClkMask	= 1<<1,

	PcieSubsysMgmt	= 0x1d8/4,
	NonX8		= 1<<4,		/* 1 = not PCIe A x8 */
	PcieBx2		= 1<<3,		/* 1 = PCIe B x2, 0 = PCIe A x4 */

	Usb3VbusDrv	= 1<<21,

	ApbSpareBase	= 0xd4090000,
	ApbSpareLen	= 0x200,
};

typedef struct Usbport Usbport;
struct Usbport {
	char	*name;
	uvlong	base;		/* DWC3 controller */
	uvlong	u2phy;
	uvlong	u3phy;
	ulong	irq;
	ulong	clkbits;	/* PMU_USB_CLK_RES_CTRL */
	ulong	apmuoff;	/* PMU_USB3_WAKE_CLR_x */
	ulong	combobit;	/* PCIE_SUBSYS_MGMT combo lane bit */
};

static Usbport ports[] = {
	{"usb3b", 0x81400000, 0x81500000, 0x81f00000, 125, 0xf<<8,  0x3c8, 1<<2},
	{"usb3c", 0x81700000, 0x81800000, 0x82000000, 148, 0xf<<12, 0x3cc, 1<<1},
	{"usb3d", 0x81a00000, 0x81b00000, 0x82100000, 149, 0xf<<16, 0x3d0, 1<<0},
};

static int portdone[nelem(ports)];

/* USB3 PHY registers, relative to the port's combo PHY base */
enum {
	Phyversion	= 0x0/4,

	Phyresetcfg	= 0x04/4,
	Ensampledataafterlock = 1<<6,

	Phyclkcfg	= 0x08/4,
	Pllready	= 1<<0,
	Cfgrxclken	= 1<<3,
	Cfgtxclken	= 1<<4,
	Cfgpclken	= 1<<5,
	Cfgpipepclken	= 1<<6,
	Cfgrefclkfreqshift = 7,
	Refclk24m	= 0x2,
	Cfgswinitdone	= 1<<11,
	Cfgpussout	= 1<<23,

	Pciephyoverride	= 0x18/4,
	Ovrdmpuu3	= 1<<17,
	Cfgmpuu3	= 1<<16,

	Phymodecfg	= 0x0C/4,
	Cfglfpstperiodshift = 8,
	Cfglfpstperiodmask = 3<<8,
	Lfpstperiodusb	= 0x3,

	Phypuckreg	= 0x54/4,
	Purefclk100	= 1<<25,

	Phypllreg1	= 0x58/4,
	Frefselshift	= 13,
	Fref24m		= 0x1,
	Sscdepselshift	= 24,
	Ssc5000ppm	= 0xa,
	Sscmodeshift	= 28,
	Sscdownspread1	= 0x3,

	Phypllreg2	= 0x5c/4,
	Selref100	= 1<<21,

	Phyrxrega	= 0x60/4,
	Rxreg0mask	= 0xFF,
	Rxreg0rload	= 1<<4,
	Rxreg1mask	= 0xFF<<8,
	Rxreg1rccalidefault = 7<<12,
	Rxreg1rtermdefault = 8<<8,
	Rxreg2mask	= 0xFF<<16,
	Rxreg2pseldefault = 4<<21,
	Rxreg2forcecsel = 1<<20,
	Rxreg2cseldefault = 8<<16,
	Rxreg3mask	= 0xFFu<<24,
	Rxreg3rdeg1default = 3u<<30,
	Rxreg3adjbiasdefault = 1u<<28,
	Rxreg3selcboostcode = 1<<27,
	Rxreg3iloaddefault = 7<<24,

	Phyrxregb	= 0x64/4,
	Rxreg4mask	= 0xFF,
	Rxreg4manualcfg	= 1<<7,
	Rxreg4rtermsel	= 1<<5,
	Rxreg4envos	= 1<<4,
	Rxreg4rdeg2default = 2<<1,
	Rxreg5mask	= 0xFF<<8,
	Rxreg5rcellbiasdefault = 8<<12,
	Rxreg5rcellvcmdefault = 8<<8,
	Rxreg6mask	= 0xFF<<16,
	Rxreg6adaptgaindefault = 2<<20,
	Rxreg6h1regdefault = 8<<16,

	Phyrxeqtime	= 0xb4/4,
	Rxeqtimeovrdampsoc = 1<<24,
	Rxeqtimecfgampsocshift = 22,
	Rxeqtimecfgampsocmask = 3<<22,
	Ampsoc900m	= 0x3,

	Phyadptcfg0	= 0x140/4,
	Afeadptrstovrden = 1<<1,
	Afeadptrstovrdval = 1<<4,
};

/* APB spare PHY calibration */
enum {
	Apbsparepucal	= 0x178/4,
	Pucal		= 1<<17,

	Apbsparercalhsio = 0x17c/4,
	Pucaldone	= 1<<8,
	Rcalovrdstableen = 1u<<31,
	Rcalovrdstableval = 1<<30,
	Rcalovrdntrimen	= 1<<29,
	Rcalovrdptrimen	= 1<<28,
	Rcalovrdntrimshift = 24,
	Rcalovrdptrimshift = 20,
	Ntrimdefault	= 0x6,
	Ptrimdefault	= 0xa,

	Polldelayus	= 500,
	Pucaltimeoutus	= 2000000,
	Plltimeoutus	= 500000,
};

/* USB2 PHY registers */
enum {
	Phyrstmodectrl	= 0x04/4,
	Physub2pllrdy	= 1<<0,
	Physub2clkcdren = 1<<1,
	Physub2clkpllen = 1<<2,
	Physub2clkmacen = 1<<3,
	Physub2macrstn	= 1<<5,
	Physub2cdrrstn	= 1<<6,
	Physub2pllrstn	= 1<<7,
	Physub2hslinetxmode = 1<<13,
	Physub2fslinetxmode = 1<<14,

	Phytxhostctrl	= 0x10/4,
	Physub2hstdiscautoclr = 1<<2,

	Phyhstxphwctrl	= 0x34/4,
	Physub2hstxprstn = 1<<2,
	Physub2clkhstxpen = 1<<3,
	Physub2hstxpmode = 1<<4,

	Phyplldivcfg	= 0x98/4,
	Physub2fdivregmask = 0x1FFF,
	Physub2fdivregval = 0x1ec4,
	Physub2fdivfract01shift = 13,
	Physub2selfreq24mhz = 0x01,
	Physub2divlocalen = 1<<15,

	Usb2physetuptimeus = 200,
	Usb2physetuptimemsp = 50,
};

static int
pollset(u32int *reg, int idx, u32int mask, int timeoutus)
{
	int waited;

	for(waited = 0; waited < timeoutus; waited += Polldelayus){
		if((reg[idx] & mask) == mask)
			return 0;
		microdelay(Polldelayus);
	}
	return -1;
}

static int
usb3phyinit(char *name, u32int *phyreg, u32int *apbspare)
{
	u32int reg, version;

	phyreg[Pciephyoverride] &= ~(Ovrdmpuu3 | Cfgmpuu3);

	reg = phyreg[Phyclkcfg];
	if(reg & Cfgswinitdone){
		print("usbxhcik3: %s usb3-phy already initialized\n", name);
		return 0;
	}

	version = phyreg[Phyversion];

	if((apbspare[Apbsparercalhsio] & Pucaldone) == 0){
		apbspare[Apbsparepucal] |= Pucal;
		if(pollset(apbspare, Apbsparercalhsio, Pucaldone, Pucaltimeoutus) < 0){
			print("usbxhcik3: %s usb3-phy calibration timeout, forcing trim\n", name);
			apbspare[Apbsparercalhsio] =
				(apbspare[Apbsparercalhsio] &
				    ~(Rcalovrdntrimen|Rcalovrdptrimen|Rcalovrdstableval|
				      (0xFu<<Rcalovrdntrimshift)|
				      (0xFu<<Rcalovrdptrimshift))) |
				Rcalovrdntrimen | Rcalovrdptrimen | Rcalovrdstableval |
				(Ntrimdefault<<Rcalovrdntrimshift) |
				(Ptrimdefault<<Rcalovrdptrimshift);
			apbspare[Apbsparercalhsio] |= Rcalovrdstableen;
		}
	}

	phyreg[Phyresetcfg] &= ~Ensampledataafterlock;
	phyreg[Phypuckreg] &= ~Purefclk100;

	phyreg[Phypllreg1] =
		(Sscdownspread1<<Sscmodeshift) |
		(Ssc5000ppm<<Sscdepselshift) |
		(Fref24m<<Frefselshift);

	phyreg[Phypllreg2] &= ~Selref100;

	phyreg[Phymodecfg] = (phyreg[Phymodecfg] & ~Cfglfpstperiodmask) |
		(Lfpstperiodusb<<Cfglfpstperiodshift);

	phyreg[Phyadptcfg0] |= Afeadptrstovrden | Afeadptrstovrdval;

	phyreg[Phyrxeqtime] =
		(phyreg[Phyrxeqtime] & ~(Rxeqtimeovrdampsoc|Rxeqtimecfgampsocmask)) |
		Rxeqtimeovrdampsoc | (Ampsoc900m<<Rxeqtimecfgampsocshift);

	phyreg[Phyrxrega] = (phyreg[Phyrxrega] & ~Rxreg0mask) | Rxreg0rload;
	phyreg[Phyrxrega] = (phyreg[Phyrxrega] & ~Rxreg1mask) |
		Rxreg1rccalidefault | Rxreg1rtermdefault;
	phyreg[Phyrxrega] = (phyreg[Phyrxrega] & ~Rxreg2mask) |
		Rxreg2pseldefault | Rxreg2forcecsel | Rxreg2cseldefault;
	phyreg[Phyrxrega] = (phyreg[Phyrxrega] & ~Rxreg3mask) |
		Rxreg3rdeg1default | Rxreg3adjbiasdefault |
		Rxreg3selcboostcode | Rxreg3iloaddefault;
	phyreg[Phyrxregb] = (phyreg[Phyrxregb] & ~Rxreg4mask) |
		Rxreg4manualcfg | Rxreg4rtermsel | Rxreg4envos | Rxreg4rdeg2default;
	phyreg[Phyrxregb] = (phyreg[Phyrxregb] & ~Rxreg5mask) |
		Rxreg5rcellbiasdefault | Rxreg5rcellvcmdefault;
	phyreg[Phyrxregb] = (phyreg[Phyrxregb] & ~Rxreg6mask) |
		Rxreg6adaptgaindefault | Rxreg6h1regdefault;

	phyreg[Phyclkcfg] =
		Cfgswinitdone | Cfgpussout |
		(Refclk24m<<Cfgrefclkfreqshift) |
		Cfgrxclken | Cfgpclken | Cfgpipepclken | Cfgtxclken;

	coherence();
	if(pollset(phyreg, Phyclkcfg, Pllready, Plltimeoutus) < 0){
		print("usbxhcik3: %s usb3-phy PLL lock timeout\n", name);
		return -1;
	}

	print("usbxhcik3: %s usb3-phy version=%ux initialized as USB3\n",
		name, version);
	return 0;
}

static int
usb2phyinit(char *name, u32int *phyreg)
{
	u32int val;

	microdelay(Usb2physetuptimeus);

	val = (Physub2fdivregval & Physub2fdivregmask) |
		(Physub2selfreq24mhz<<Physub2fdivfract01shift) |
		Physub2divlocalen;
	phyreg[Phyplldivcfg] = val;
	coherence();

	if(pollset(phyreg, Phyrstmodectrl, Physub2pllrdy,
	    Usb2physetuptimemsp*1000) < 0){
		print("usbxhcik3: %s usb2-phy PLL_RDY timeout\n", name);
		return -1;
	}

	val = Physub2fslinetxmode | Physub2hslinetxmode |
		Physub2clkpllen | Physub2clkcdren | Physub2clkmacen |
		Physub2pllrstn | Physub2cdrrstn | Physub2macrstn;
	phyreg[Phyrstmodectrl] = val;

	val = Physub2hstxprstn | Physub2clkhstxpen | Physub2hstxpmode;
	phyreg[Phyhstxphwctrl] = val;

	phyreg[Phytxhostctrl] |= Physub2hstdiscautoclr;
	coherence();

	print("usbxhcik3: %s usb2-phy initialized\n", name);
	return 0;
}

static void
coreinit(u32int *reg)
{
	enum {
		Gctl		= 0xC110/4,
		Guctl		= 0xC12C/4,
		Guctl1		= 0xC11C/4,
		Gfladj		= 0xC630/4,
		Gusb2phycfg0	= 0xC200/4,
		Gusb3pipectl0	= 0xC2C0/4,
		Pwrdnscaleshift	= 19,

		Pwrdnscalemask	= 0x3FFF<<Pwrdnscaleshift,
		Pwrdnscale125m	= 0x2c,

		Prtcapdirshift	= 12,
		Prtcapdirmask	= 3<<Prtcapdirshift,
		Disscramble	= 1<<3,
		Dsblclkgtng	= 1<<0,

		Usbhstinautoretry = 1<<14,

		Gfladj30mhzmask	= 0x3F,
		Gfladj30mhzsdbndsel = 1<<7,

		Suspendusb20	= 1<<6,
		Enblslpm	= 1<<8,
		Suspendusb3	= 1<<17,
		Delayp1trans	= 1<<18,
		Txipgaplinecheckdis = 1<<28,
	};
	u32int v;

	v = reg[Gctl];
	v &= ~(Pwrdnscalemask|Disscramble|Dsblclkgtng|Prtcapdirmask);
	v |= Pwrdnscale125m<<Pwrdnscaleshift | 1<<Prtcapdirshift;
	reg[Gctl] = v;

	reg[Guctl] |= Usbhstinautoretry;

	reg[Gfladj] = (reg[Gfladj] & ~Gfladj30mhzmask) | 0x20 |
		Gfladj30mhzsdbndsel;

	reg[Gusb2phycfg0] &= ~(Suspendusb20|Enblslpm);
	reg[Gusb3pipectl0] &= ~(Suspendusb3|Delayp1trans);
	reg[Guctl1] |= Txipgaplinecheckdis;
	coherence();
}

static int
portreset(Usbport *p, Hci *hp)
{
	u32int *apmu, *apb, *mmio, *phy, v;
	Xhci *ctlr;

	print("usbxhcik3: %s reset called\n", p->name);

	apmu = vmap(ApmuBase, ApmuLen);
	if(apmu == nil){
		print("usbxhcik3: %s cannot map apmu\n", p->name);
		return -1;
	}
	v = apmu[PcieSubsysMgmt];
	v = (v & ~(NonX8|PcieBx2|p->combobit)) | NonX8 | p->combobit;
	apmu[PcieSubsysMgmt] = v;
	apmu[UsbClkRes] |= p->clkbits | Usb2ClkMask;
	apmu[p->apmuoff/4] |= Usb3VbusDrv;
	coherence();
	print("usbxhcik3: %s pcie_subsys_mgmt=%ux vbus=%ux\n",
		p->name, apmu[PcieSubsysMgmt], apmu[p->apmuoff/4]);
	vunmap(apmu, ApmuLen);

	mmio = vmap(p->base, XhciLen);
	if(mmio == nil){
		print("usbxhcik3: %s cannot map xhci\n", p->name);
		return -1;
	}
	ctlr = xhcialloc(mmio, p->base, XhciLen);
	if(ctlr == nil){
		print("usbxhcik3: %s xhcialloc failed\n", p->name);
		vunmap(mmio, XhciLen);
		return -1;
	}
	coreinit(ctlr->mmio);
	hp->irq = p->irq;
	hp->tbdf = BUSUNKNOWN;

	phy = vmap(p->u2phy, Usb2PhyLen);
	if(phy == nil){
		print("usbxhcik3: %s cannot map usb2-phy\n", p->name);
		xhcilinkage(hp, ctlr);
		return 0;
	}
	if(usb2phyinit(p->name, phy) < 0)
		print("usbxhcik3: %s usb2-phy init failed\n", p->name);
	vunmap(phy, Usb2PhyLen);

	apb = vmap(ApbSpareBase, ApbSpareLen);
	phy = vmap(p->u3phy, Usb3PhyLen);
	if(apb == nil || phy == nil){
		print("usbxhcik3: %s cannot map usb3-phy\n", p->name);
		if(phy != nil)
			vunmap(phy, Usb3PhyLen);
		if(apb != nil)
			vunmap(apb, ApbSpareLen);
		xhcilinkage(hp, ctlr);
		return 0;
	}
	if(usb3phyinit(p->name, phy, apb) < 0)
		print("usbxhcik3: %s usb3-phy init failed\n", p->name);
	vunmap(phy, Usb3PhyLen);
	vunmap(apb, ApbSpareLen);

	xhcilinkage(hp, ctlr);
	return 0;
}

static int
reset(Hci *hp)
{
	Dtbnode *n;
	int i;

	for(i = 0; i < nelem(ports); i++){
		if(portdone[i])
			continue;
		n = dtbfindbase(ports[i].base, "usb3-phy");
		if(n == nil || !n->ok){
			portdone[i] = 1;
			continue;
		}
		portdone[i] = 1;
		if(portreset(&ports[i], hp) == 0)
			return 0;
	}
	return -1;
}

void
usbxhcik3link(void)
{
	addhcitype("xhci", reset);
}
