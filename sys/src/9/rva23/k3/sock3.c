/*
 * SpacemiT K3, common to its boards
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "k3fns.h"

enum {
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

void
k3init(void)
{
	gpiok3init();
	k3thermalinit();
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
void
k3wdtreset(void)
{
	uchar *wdt, *mpmu;
	ulong v;

	wdt = vmap(WdtPhys, WdtSize);
	mpmu = vmap(MpmuPhys, MpmuSize);
	if(wdt == nil || mpmu == nil){
		print("k3: cannot map watchdog\n");
		return;
	}

	v = *(ulong*)(mpmu + MpmuWdtpcr);
	v &= ~MpmuWdtRst;
	v |= MpmuWdtBusClk|MpmuWdtClk;
	*(ulong*)(mpmu + MpmuWdtpcr) = v;
	coherence();

	print("k3: watchdog reset\n");
	wdtreg(wdt, WdtWsr, 0);
	wdtreg(wdt, WdtWmr, 1);
	wdtreg(wdt, WdtWmer, 3);
	wdtreg(wdt, WdtWcr, 1);
	v = *(ulong*)(mpmu + MpmuAprr);
	*(ulong*)(mpmu + MpmuAprr) = v | AprrWdtr;
	coherence();

	delay(5000);
	print("k3: watchdog reset did not fire\n");
}

Socmod sock3 = {
	"k3",
	"spacemit,k3",
	k3init,
};
