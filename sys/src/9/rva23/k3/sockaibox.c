/*
 * Firefly AIBOX-K3: a K3 CoM260 on Firefly's carrier, which keeps the
 * CoM260 compatible and is told apart by the root model.  The carrier's
 * DP1 lanes go to a fixed DisplayPort connector, so the display
 * bring-up is the CoM260 one, without the Pico-ITX Type-C step.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "k3fns.h"

enum {
	Pwroffpin	= 88,		/* driving it low cuts power */

	/*
	 * USB rail enables from the carrier's fixed regulators.  The
	 * AIBOX leaves these under software control; the A ports stay
	 * dead until they are driven high.
	 */
	Usbhubpwr	= 2,		/* vcc5v0_hub20, USB2 hub VBUS */
	Usbphy5v	= 53,		/* usb30_phy_5v, USB3 PHY supply */
	Usb30hostpwr	= 77,		/* vcc5v0_usb30_host, port VBUS */
	Usb30host1pwr	= 78,		/* vcc5v0_usb30_host1, port VBUS */

	WdtPhys		= 0xD4014000ull,
	WdtSize		= 0x1000,
	MpmuPhys	= 0xD4050000ull,
	MpmuSize	= 0x2000,

	WdtFar		= 0x0B0,		/* unlock */
	WdtSar		= 0x0B4,
	WdtWmer		= 0x0B8,
	WdtWmr		= 0x0BC,
	WdtWsr		= 0x0C0,
	WdtWcr		= 0x0C8,

	MpmuWdtpcr	= 0x0200,
	 MpmuWdtBusClk	= 1<<0,
	 MpmuWdtClk	= 1<<1,
	 MpmuWdtRst	= 1<<2,		/* 1 = held in reset */
	MpmuAprr	= 0x1020,
	 AprrWdtr	= 1<<4,		/* pass the watchdog reset to the SoC */
};

/*
 * front-panel power and boot buttons, the three gpio-leds, and the
 * poweroff request to the PMIC.  Buttons are active low; the LEDs
 * are active high.
 */
static Gpiopin aiboxpins[] = {
{56,	"PWR_LED"},		/* front power LED, out */
{57,	"USER_LED"},		/* front work LED, out */
{69,	"BOOTKEY"},		/* boot button, in, active low */
{84,	"PWRKEY"},		/* power button, in, active low */
{Pwroffpin,	"PWROFF"},	/* drive low to cut power */
{103,	"RED_LED"},		/* front red LED, out */
{Usbhubpwr,	"HUB20_PWR_EN"},	/* USB2 hub VBUS, out */
{Usbphy5v,	"USB30_PHY_5V_EN"},	/* USB3 PHY supply, out */
{Usb30hostpwr,	"USB30_HOST_VBUS_EN"},	/* port VBUS, out */
{Usb30host1pwr,	"USB30_HOST1_VBUS_EN"},	/* port VBUS, out */
};

static void
aiboxinit(void)
{
	k3init();
	gpionames(aiboxpins, nelem(aiboxpins));
	gpioout(Usbhubpwr, 1);
	gpioout(Usbphy5v, 1);
	gpioout(Usb30hostpwr, 1);
	gpioout(Usb30host1pwr, 1);
	i2ck3faninit();
	dpuk3com260();
}

/* the PMIC takes a few seconds to cut power */
static void
aiboxpoweroff(void)
{
	gpioout(Pwroffpin, 0);
	delay(3000);
}

static void
wdtreg(uchar *w, int off, ulong v)
{
	*(ulong*)(w + WdtFar) = 0xbaba;
	*(ulong*)(w + WdtSar) = 0xeb10;
	*(ulong*)(w + off) = v;
	coherence();
	(void)*(ulong*)(w + off);
}

/*
 * Reset through the watchdog: SBI SRST is not implemented here.  The
 * watchdog's clocks and reset live in MPMU_WDTPCR; arm a one-tick
 * timeout and enable its reset output.
 */
static void
aiboxreset(void)
{
	uchar *wdt, *mpmu;
	ulong v;

	wdt = vmap(WdtPhys, WdtSize);
	mpmu = vmap(MpmuPhys, MpmuSize);
	if(wdt == nil || mpmu == nil){
		print("aibox: cannot map watchdog\n");
		return;
	}

	v = *(ulong*)(mpmu + MpmuWdtpcr);
	v &= ~MpmuWdtRst;
	v |= MpmuWdtBusClk|MpmuWdtClk;
	*(ulong*)(mpmu + MpmuWdtpcr) = v;
	coherence();

	print("aibox: watchdog reset\n");
	wdtreg(wdt, WdtWsr, 0);
	wdtreg(wdt, WdtWmr, 1);
	wdtreg(wdt, WdtWmer, 3);
	wdtreg(wdt, WdtWcr, 1);
	v = *(ulong*)(mpmu + MpmuAprr);
	*(ulong*)(mpmu + MpmuAprr) = v | AprrWdtr;
	coherence();

	delay(5000);
	print("aibox: watchdog reset did not fire\n");
}

Socmod sockaibox = {
	"aibox-k3",
	"spacemit,k3-com260",
	aiboxinit,
	aiboxreset,
	aiboxpoweroff,
	"AIBOX",
};
