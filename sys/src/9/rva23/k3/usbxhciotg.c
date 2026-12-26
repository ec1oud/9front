/*
 * Driver for the SpacemiT K3 USB OTG controller (xhci)
 * -- front-panel USB-C port on the AIBOX-K3 --
 *
 * usb3@cad00000 is the DWC3 instance wired to the Type-C connector.
 * The vendor tree leaves it in peripheral role by default
 * (role-switch-default-mode = "peripheral") and relies on the
 * FUSB302 CC logic to switch roles; there is no Type-C driver here,
 * so this file takes the simple path and forces host role.
 *
 * The two PHY blocks and the core setup are the same IP as
 * usbxhcicom260.c uses for usb3_portb, only the addresses differ.
 * The carrier's vcc5v0_usb20_typec regulator (GPIO bank 1 pin 28,
 * pin 60 in the flat numbering) must be enabled for the connector to
 * supply VBUS; the vendor regulator is not always-on.
 *
 * The APMU per-port register at 0x3c4 is the vendor's synchronous
 * role-switch control.  Its bits are not documented, so it is only
 * reported here; if the core refuses to come up in host mode this is
 * the first place to look.
 */

#include    "u.h"
#include    "../port/lib.h"
#include    "mem.h"
#include    "dat.h"
#include    "fns.h"
#include    "io.h"
#include    "../port/error.h"
#include    "../port/usb.h"
#include    "../port/usbxhci.h"

enum {
	/* usb3@cad00000: the front-panel Type-C connector */
	Xhcibase    = 0xCAD00000,
	Xhcilen     = 0x00010000,

	/* phy@cad20000, "spacemit,k3-usb2-phy" */
	Usb2phybase = 0xCAD20000,
	Usb2phylen  = 0x200,

	/* phy@cad30000, "spacemit,k3-usb3-phy" */
	Usb3phybase = 0xCAD30000,
	Usb3phylen  = 0x200,

	/* AP PMU (APMU) block */
	Apmubase    = 0xD4282800,
	Apmulen     = 0x400,

	/* APMU_USB_CLK_RES_CTRL: four bits per port.  Port A (DRD,
	 * this one) is [7:4]; usb2_bus_clk on bit 1 feeds its u2phy. */
	Usbclkres    = 0x5c/4,
	Usb3amask    = 0xF<<4,
	Usb2clkmask  = 1<<1,

	/* vendor synchronous role-switch register for this port */
	Usb3actrl    = 0x3c4/4,

	/* "apb-spare" syscon = pll@0xD4090000, USB3 PHY calibration */
	Apbsparebase = 0xD4090000,
	Apbsparelen  = 0x200,

	/* pinctrl block, for muxing the VBUS enable pad */
	Pinctrlbase  = 0xD401E000,
	Pinctrllen   = 0x1000,

	Vbuspin      = 60,          /* vcc5v0_usb20_typec, bank 1 pin 28 */
	PadMux       = 7,           /* pad register bits [2:0] */
	PadDriveShift = 9,          /* drive strength, bits [12:9] */
	PadDriveMask = 0xF << PadDriveShift,
	PadPullMask  = 7U << 13,
	PadDrive25mA = 10,          /* 1.8V table: 25mA */

	IrqUsb3a     = 118,         /* dwc3 irq for usb3@cad00000 */
};

/*
 * USB3 PHY registers, relative to Usb3phybase (0xCAD30000).
 */
enum {
	Phyversion      = 0x0/4,

	Phyresetcfg     = 0x04/4,
	Ensampledataafterlock = 1<<6,

	Phyclkcfg       = 0x08/4,
	Pllready        = 1<<0,
	Cfgrxclken      = 1<<3,
	Cfgtxclken      = 1<<4,
	Cfgpclken       = 1<<5,
	Cfgpipepclken   = 1<<6,
	Cfgrefclkfreqshift = 7,
	Refclk24m       = 0x2,
	Cfgswinitdone   = 1<<11,
	Cfgpussout      = 1<<23,

	Pciephyoverride = 0x18/4,
	Ovrdmpuu3       = 1<<17,
	Cfgmpuu3        = 1<<16,

	Phymodecfg      = 0x0C/4,
	Cfglfpstperiodshift = 8,
	Cfglfpstperiodmask  = 3<<8,
	Lfpstperiodusb  = 0x3,

	Phypuckreg      = 0x54/4,
	Purefclk100     = 1<<25,

	Phypllreg1      = 0x58/4,
	Frefselshift    = 13,
	Fref24m         = 0x1,
	Sscdepselshift  = 24,
	Ssc5000ppm      = 0xa,
	Sscmodeshift    = 28,
	Sscdownspread1  = 0x3,

	Phypllreg2      = 0x5c/4,
	Selref100       = 1<<21,

	Phyrxrega       = 0x60/4,
	Rxreg0mask      = 0xFF,
	Rxreg0rload     = 1<<4,
	Rxreg1mask      = 0xFF<<8,
	Rxreg1rccalidefault  = 7<<12,
	Rxreg1rtermdefault   = 8<<8,
	Rxreg2mask      = 0xFF<<16,
	Rxreg2pseldefault    = 4<<21,
	Rxreg2forcecsel = 1<<20,
	Rxreg2cseldefault    = 8<<16,
	Rxreg3mask      = 0xFFu<<24,
	Rxreg3rdeg1default   = 3u<<30,
	Rxreg3adjbiasdefault = 1u<<28,
	Rxreg3selcboostcode  = 1<<27,
	Rxreg3iloaddefault   = 7<<24,

	Phyrxregb       = 0x64/4,
	Rxreg4mask      = 0xFF,
	Rxreg4manualcfg = 1<<7,
	Rxreg4rtermsel  = 1<<5,
	Rxreg4envos     = 1<<4,
	Rxreg4rdeg2default   = 2<<1,
	Rxreg5mask      = 0xFF<<8,
	Rxreg5rcellbiasdefault = 8<<12,
	Rxreg5rcellvcmdefault  = 8<<8,
	Rxreg6mask      = 0xFF<<16,
	Rxreg6adaptgaindefault = 2<<20,
	Rxreg6h1regdefault     = 8<<16,

	Phyrxeqtime     = 0xb4/4,
	Rxeqtimeovrdampsoc  = 1<<24,
	Rxeqtimecfgampsocshift = 22,
	Rxeqtimecfgampsocmask  = 3<<22,
	Ampsoc900m      = 0x3,

	Phyadptcfg0     = 0x140/4,
	Afeadptrstovrden  = 1<<1,
	Afeadptrstovrdval = 1<<4,
};

/*
 * apb-spare (pll@0xD4090000) registers used for USB3 PHY calibration.
 */
enum {
	Apbsparepucal   = 0x178/4,
	Pucal           = 1<<17,

	Apbsparercalhsio = 0x17c/4,
	Pucaldone       = 1<<8,
	Rcalovrdstableen  = 1u<<31,
	Rcalovrdstableval = 1<<30,
	Rcalovrdntrimen   = 1<<29,
	Rcalovrdptrimen   = 1<<28,
	Rcalovrdntrimshift = 24,
	Rcalovrdptrimshift = 20,
	Ntrimdefault    = 0x6,
	Ptrimdefault    = 0xa,

	Polldelayus     = 500,
	Pucaltimeoutus  = 2000000,
	Plltimeoutus    = 500000,
};

/*
 * USB2 PHY registers, relative to Usb2phybase (0xCAD20000).
 */
enum {
	Phyrstmodectrl  = 0x04/4,
	Physub2pllrdy   = 1<<0,
	Physub2clkcdren = 1<<1,
	Physub2clkpllen = 1<<2,
	Physub2clkmacen = 1<<3,
	Physub2macrstn  = 1<<5,
	Physub2cdrrstn  = 1<<6,
	Physub2pllrstn  = 1<<7,
	Physub2hslinetxmode = 1<<13,
	Physub2fslinetxmode = 1<<14,

	Phytxhostctrl   = 0x10/4,
	Physub2hstdiscautoclr = 1<<2,

	Phyhstxphwctrl  = 0x34/4,
	Physub2hstxprstn  = 1<<2,
	Physub2clkhstxpen = 1<<3,
	Physub2hstxpmode  = 1<<4,

	Phyplldivcfg    = 0x98/4,
	Physub2fdivregmask  = 0x1FFF,
	Physub2fdivregval   = 0x1ec4,
	Physub2fdivfract01shift = 13,
	Physub2selfreq24mhz = 0x01,
	Physub2divlocalen   = 1<<15,

	Usb2physetuptimeus  = 200,
	Usb2physetuptimemsp = 50,
};

/* pollset - busy-poll reg[idx] until (reg[idx]&mask)==mask, or timeout */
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

/* usb3phyinit - bring up the USB3/combo PHY at Usb3phybase */
static int
usb3phyinit(u32int *phyreg, u32int *apbspare)
{
	u32int reg, version;

	phyreg[Pciephyoverride] &= ~(Ovrdmpuu3 | Cfgmpuu3);

	reg = phyreg[Phyclkcfg];
	if(reg & Cfgswinitdone){
		print("usbxhciotg: usb3-phy already initialized, skip\n");
		return 0;
	}

	version = phyreg[Phyversion];

	/* HSIO resistor calibration */
	apbspare[Apbsparepucal] |= Pucal;
	if(pollset(apbspare, Apbsparercalhsio, Pucaldone, Pucaltimeoutus) < 0){
		print("usbxhciotg: usb3-phy PU/RCAL timeout, forcing trim override\n");
		apbspare[Apbsparercalhsio] =
			(apbspare[Apbsparercalhsio] &
				~(Rcalovrdntrimen|Rcalovrdptrimen|Rcalovrdstableval|
				  (0xFu<<Rcalovrdntrimshift)|(0xFu<<Rcalovrdptrimshift))) |
			Rcalovrdntrimen | Rcalovrdptrimen | Rcalovrdstableval |
			(Ntrimdefault<<Rcalovrdntrimshift) |
			(Ptrimdefault<<Rcalovrdptrimshift);
		apbspare[Apbsparercalhsio] |= Rcalovrdstableen;
	}

	/* Don't wait for CDR lock before sampling data */
	phyreg[Phyresetcfg] &= ~Ensampledataafterlock;

	/* Power down the unused 100MHz refclk buffer */
	phyreg[Phypuckreg] &= ~Purefclk100;

	/* PLL SSC config: down-spread, 5000ppm, 24MHz reference */
	phyreg[Phypllreg1] =
		(Sscdownspread1<<Sscmodeshift) |
		(Ssc5000ppm<<Sscdepselshift) |
		(Fref24m<<Frefselshift);

	/* Un-select the 100MHz PLL reference path */
	phyreg[Phypllreg2] &= ~Selref100;

	/* USB (not PCIe) LFPS period */
	phyreg[Phymodecfg] = (phyreg[Phymodecfg] & ~Cfglfpstperiodmask) |
		(Lfpstperiodusb<<Cfglfpstperiodshift);

	/* Force AFE adaptation reset */
	phyreg[Phyadptcfg0] |= Afeadptrstovrden | Afeadptrstovrdval;

	/* Driver amplitude: 900mV default */
	phyreg[Phyrxeqtime] =
		(phyreg[Phyrxeqtime] & ~(Rxeqtimeovrdampsoc|Rxeqtimecfgampsocmask)) |
		Rxeqtimeovrdampsoc | (Ampsoc900m<<Rxeqtimecfgampsocshift);

	/* RX analog parameter defaults */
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

	/* Commit config; PLL won't start locking until this is written */
	phyreg[Phyclkcfg] =
		Cfgswinitdone | Cfgpussout |
		(Refclk24m<<Cfgrefclkfreqshift) |
		Cfgrxclken | Cfgpclken | Cfgpipepclken | Cfgtxclken;

	if(pollset(phyreg, Phyclkcfg, Pllready, Plltimeoutus) < 0){
		print("usbxhciotg: usb3-phy PLL lock timeout!\n");
		return -1;
	}

	print("usbxhciotg: usb3-phy version=%ux initialized as USB3 mode\n",
		version);
	return 0;
}

/* usb2phyinit - bring up the standalone usb2-phy block */
static int
usb2phyinit(u32int *phyreg)
{
	u32int val;

	microdelay(Usb2physetuptimeus);

	val = (Physub2fdivregval & Physub2fdivregmask) |
		(Physub2selfreq24mhz<<Physub2fdivfract01shift) |
		Physub2divlocalen;
	phyreg[Phyplldivcfg] = val;

	if(pollset(phyreg, Phyrstmodectrl, Physub2pllrdy,
		Usb2physetuptimemsp*1000) < 0){
		print("usbxhciotg: usb2-phy PLL_RDY timeout\n");
		return -1;
	}

	val = Physub2fslinetxmode | Physub2hslinetxmode |
		Physub2clkpllen | Physub2clkcdren | Physub2clkmacen |
		Physub2pllrstn | Physub2cdrrstn | Physub2macrstn;
	phyreg[Phyrstmodectrl] = val;

	val = Physub2hstxprstn | Physub2clkhstxpen | Physub2hstxpmode;
	phyreg[Phyhstxphwctrl] = val;

	phyreg[Phytxhostctrl] |= Physub2hstdiscautoclr;

	print("usbxhciotg: usb2-phy initialized\n");
	return 0;
}

static void
coreinit(u32int *reg)
{
	enum {
		Gctl             = 0xC110/4,
		Guctl            = 0xC12C/4,
		Guctl1           = 0xC11C/4,
		Gfladj           = 0xC630/4,
		Gusb2phycfg0     = 0xC200/4,
		Gusb3pipectl0    = 0xC2C0/4,
		Pwrdnscaleshift  = 19,

		Pwrdnscalemask   = 0x3FFF << Pwrdnscaleshift,
		Pwrdnscale125m   = 0x2c,

		Prtcapdirshift   = 12,
		Prtcapdirmask    = 3 << Prtcapdirshift,
		Disscramble      = 1<<3,
		Dsblclkgtng      = 1<<0,

		Usbhstinautoretry = 1<<14,

		Gfladj30mhzmask      = 0x3F,
		Gfladj30mhzsdbndsel  = 1<<7,

		/*
		 * The device tree asks for these DWC3 quirks on this port.
		 * Leaving USB2/USB3 suspend and SLPM enabled lets the link
		 * idle during a bulk transfer; on the Type-C PHY that was
		 * seen as a write that never completed.
		 */
		Suspendusb20     = 1<<6,
		Enblslpm         = 1<<8,
		Suspendusb3      = 1<<17,
		Delayp1trans     = 1<<18,
		Txipgaplinecheckdis = 1<<28,
	};
	u32int v;

	v = reg[Gctl];
	v &= ~(Pwrdnscalemask | Disscramble | Dsblclkgtng | Prtcapdirmask);
	v |= Pwrdnscale125m<<Pwrdnscaleshift | 1<<Prtcapdirshift;
	reg[Gctl] = v;

	reg[Guctl] |= Usbhstinautoretry;

	reg[Gfladj] = (reg[Gfladj] & ~Gfladj30mhzmask) | 0x20 | Gfladj30mhzsdbndsel;

	reg[Gusb2phycfg0] &= ~(Suspendusb20 | Enblslpm);
	reg[Gusb3pipectl0] &= ~(Suspendusb3 | Delayp1trans);
	reg[Guctl1] |= Txipgaplinecheckdis;
}

/*
 * The Type-C regulator enable is a plain GPIO, but its pad is also
 * claimed by the vendor pinctrl as usb20-otg-en.  Mux it to GPIO
 * before driving it high; if the boot firmware already did that the
 * write is a no-op.
 */
static void
vbusinit(void)
{
	u32int *pinctrl;
	u32int v;

	pinctrl = vmap(Pinctrlbase, Pinctrllen);
	if(pinctrl != nil){
		v = pinctrl[Vbuspin];
		pinctrl[Vbuspin] = (v & ~(PadMux | PadDriveMask | PadPullMask)) |
			((PadDrive25mA & 0xf) << PadDriveShift);
		coherence();
		vunmap(pinctrl, Pinctrllen);
	}
	gpioout(Vbuspin, 1);
}

static int
reset(Hci *hp)
{
	static Xhci *ctlr;
	Dtbnode *n;
	u32int *apmureg;
	u32int *apbsparereg;
	u32int *phymmio;
	void *mmio;

	if(ctlr != nil)
		return -1;

	n = dtbfindbase(Xhcibase, "usb3-phy");
	if(n == nil || !n->ok)
		return -1;
	print("usbxhciotg: reset called\n");

	/* 1. VBUS and this port's own DWC3 clock/reset */
	if(dtbmodelmatch("AIBOX"))
		vbusinit();
	apmureg = vmap(Apmubase, Apmulen);
	if(apmureg == nil){
		print("usbxhciotg: vmap apmu failed\n");
		return -1;
	}
	print("usbxhciotg: usbclkres=%ux usb3actrl=%ux\n",
		apmureg[Usbclkres], apmureg[Usb3actrl]);
	apmureg[Usbclkres] |= Usb3amask | Usb2clkmask;
	vunmap(apmureg, Apmulen);

	/* 2. Set up the Xhci structure and the DWC3 core */
	mmio = vmap(Xhcibase, Xhcilen);
	if(mmio == nil){
		print("usbxhciotg: vmap xhci failed\n");
		return -1;
	}
	ctlr = xhcialloc(mmio, Xhcibase, Xhcilen);
	if(ctlr == nil){
		print("usbxhciotg: xhcialloc failed\n");
		vunmap(mmio, Xhcilen);
		return -1;
	}

	/* 3. Configure the DWC3 core, including host port direction */
	coreinit(ctlr->mmio);

	/* 4a. Bring up the USB2 PHY */
	phymmio = vmap(Usb2phybase, Usb2phylen);
	if(phymmio == nil){
		print("usbxhciotg: vmap usb2-phy failed\n");
		xhcilinkage(hp, ctlr);
		return -1;
	}
	if(usb2phyinit(phymmio) < 0)
		print("usbxhciotg: usb2-phy init failed, continuing anyway\n");
	vunmap(phymmio, Usb2phylen);

	/* 4b. Bring up the USB3/combo PHY */
	apbsparereg = vmap(Apbsparebase, Apbsparelen);
	if(apbsparereg == nil){
		print("usbxhciotg: vmap apb-spare failed\n");
		xhcilinkage(hp, ctlr);
		return -1;
	}
	phymmio = vmap(Usb3phybase, Usb3phylen);
	if(phymmio == nil){
		print("usbxhciotg: vmap usb3-phy failed\n");
		vunmap(apbsparereg, Apbsparelen);
		xhcilinkage(hp, ctlr);
		return -1;
	}
	if(usb3phyinit(phymmio, apbsparereg) < 0)
		print("usbxhciotg: usb3-phy init failed, continuing anyway\n");
	vunmap(phymmio, Usb3phylen);
	vunmap(apbsparereg, Apbsparelen);

	/* 5. Link with the USB system */
	hp->irq = IrqUsb3a;
	hp->tbdf = BUSUNKNOWN;
	xhcilinkage(hp, ctlr);

	return 0;
}

void
usbxhciotglink(void)
{
	addhcitype("xhci", reset);
}
