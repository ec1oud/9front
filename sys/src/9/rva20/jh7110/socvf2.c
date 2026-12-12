/*
 * StarFive JH7110: the VisionFive 2's four U74 application harts
 * (RVA20) plus hart 0, the S7 management core.  Hart 0 is not a
 * usable application hart: OpenSBI gives it no S-mode PLIC context,
 * so the kernel must not boot on it or start it as a secondary.
 *
 * U-boot normally sets up the clock tree, but it gates the GMACs
 * and, without a network boot, never brings up the STG clocks that
 * feed them.  vf2crginit enables the clock gates and releases the
 * resets in the three CRGs before the drivers touch their devices;
 * the GMAC and SD drivers also ask for their own clocks explicitly.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"

/*
 * Clock gates are one register per clock ID at 4*id, with enable
 * in bit 31.  The IDs come from the Linux JH7110 clock and reset
 * bindings.  GMAC0 lives in the AON CRG (0x1700_0000), GMAC1 in
 * the SYS CRG (0x1302_0000).
 */
enum {
	Stgcrg		= 0x10230000,
	Aoncrg		= 0x17000000,
	Syscrg		= 0x13020000,
	Crgsize		= 0x10000,

	Wdtphys		= 0x13070000,
	Wdtsize		= 0x10000,

	Wdtload		= 0x000/4,
	Wdtctl		= 0x008/4,
	Wdtintclr	= 0x00c/4,
	Wdtlock		= 0xc00/4,

	Clkena		= 1U << 31,

	/* AON GMAC0 clock IDs */
	Gmac0Ahb	= 2,
	Gmac0Axi	= 3,
	Gmac0RmiiRtx	= 4,
	Gmac0Tx		= 5,
	Gmac0TxInv	= 6,
	Gmac0Rx		= 7,
	Gmac0RxInv	= 8,

	/* SYS CRG bus clocks GMAC0's AXI clock is divided from */
	SysAxicfg0	= 7,
	SysStgaxiahb	= 8,
	SysAhb0		= 9,
	SysAhb1		= 10,
	SysApbbus	= 11,

	/* SYS GMAC1 clock IDs */
	Gmac1Ahb	= 97,
	Gmac1Axi	= 98,
	Gmac1Gtxclk	= 100,
	Gmac1RmiiRtx	= 101,
	Gmac1Ptp	= 102,
	Gmac1Rx		= 103,
	Gmac1RxInv	= 104,
	Gmac1Tx		= 105,
	Gmac1TxInv	= 106,
	Gmac1Gtxc	= 107,

	/* SYS GMAC0 clock IDs */
	Gmac0Gtxclk	= 108,
	Gmac0Ptp	= 109,
	Gmac0Gtxc	= 111,

	Sdio1Ahb	= 92,
	Sdio1Sdcard	= 94,

	/* WDT gates are SYS CRG 122/123, resets 109/110 (word 3) */
	WdtApb		= 122,
	WdtCore		= 123,

	/* reset assert/status offsets */
	Aonrstassert	= 0x38/4,
	Aonrststatus	= 0x3c/4,
	Sysrstassert	= 0x2f8/4 + 66/32,
	Sysrststatus	= 0x308/4 + 66/32,
	Sysrstassert3	= 0x2f8/4 + 3,	/* reset ids 96..127 */

	Gmac0Rst	= (1U << 0) | (1U << 1),
	Gmac1Rst	= (1U << (66 % 32)) | (1U << (67 % 32)),
	Sdio1Rst	= 1U << (65 % 32),
	WdtRst		= (1U << (109 % 32)) | (1U << (110 % 32)),
};

int vf2gmacrmii;	/* GMAC1 is RMII on the v1.2a board */

extern void gpiojh7110init(void);

static void
vf2early(void)
{
	soc.hobbled = 1;	/* hart 0 has only an M-mode PLIC context */
	print("vf2: jh7110 wdt-reset bringup\n");
}

/*
 * U-boot normally leaves the clock tree running, but when it does not
 * touch the network it never enables the STG CRG, which feeds the
 * GMAC's AXI/AHB clock path; the first DWMAC DMA reset then times out.
 * Enable the STG clock gates and release its resets before the drivers
 * touch their devices.  (The SYS and AON CRG gates the GMAC and SD
 * drivers need are still requested individually.)
 */
static void
vf2crginit(void)
{
	u32int *stg, *sys;
	static int done;
	int i;

	if(done)
		return;
	done = 1;

	gpiojh7110init();

	stg = vmap(Stgcrg, Crgsize);
	sys = vmap(Syscrg, Crgsize);
	if(stg == nil || sys == nil){
		print("vf2crginit: vmap failed\n");
		goto out;
	}

	for(i = 0; i <= 0x70/4; i++)
		if(i != 0x1c/4)
			stg[i] |= Clkena;
	stg[0x74/4] = 0;	/* everybody out of reset */
	coherence();

	/* GMAC0's AXI clock is divided from the SYS AXI/AHB bus clocks */
	for(i = SysAxicfg0; i <= SysApbbus; i++)
		sys[i] |= Clkena;
	coherence();
	delay(1);	/* let the clocks ripple */

out:
	if(stg != nil)
		vunmap(stg, Crgsize);
	if(sys != nil)
		vunmap(sys, Crgsize);
}

static int
waitrst(u32int *r, u32int bits)
{
	int i;

	for(i = 0; i < 1000; i++){
		if((*r & bits) == 0)
			return 0;
		microdelay(10);
	}
	return -1;
}

void
vf2gmacclk(void)
{
	u32int *aon, *sys, *aonsys;
	u32int v0, v1;
	static int done;

	if(done)
		return;
	done = 1;

	vf2crginit();

	aon = vmap(Aoncrg, Crgsize);
	sys = vmap(Syscrg, Crgsize);
	if(aon == nil || sys == nil){
		print("vf2gmacclk: vmap failed\n");
		goto out;
	}

	/* GMAC0: all AON clocks, SYS PTP/GTXCLK/GTXC */
	aon[Gmac0Ahb] |= Clkena;
	aon[Gmac0Axi] |= Clkena;
	aon[Gmac0RmiiRtx] |= Clkena;
	aon[Gmac0Tx] |= Clkena;
	aon[Gmac0TxInv] |= Clkena;
	aon[Gmac0Rx] |= Clkena;
	aon[Gmac0RxInv] |= Clkena;
	sys[Gmac0Gtxclk] |= Clkena;
	sys[Gmac0Ptp] |= Clkena;
	sys[Gmac0Gtxc] |= Clkena;

	/* GMAC1: all SYS clocks */
	sys[Gmac1Ahb] |= Clkena;
	sys[Gmac1Axi] |= Clkena;
	sys[Gmac1Gtxclk] |= Clkena;
	sys[Gmac1RmiiRtx] |= Clkena;
	sys[Gmac1Ptp] |= Clkena;
	sys[Gmac1Rx] |= Clkena;
	sys[Gmac1RxInv] |= Clkena;
	sys[Gmac1Tx] |= Clkena;
	sys[Gmac1TxInv] |= Clkena;
	sys[Gmac1Gtxc] |= Clkena;
	coherence();

	aon[Aonrstassert] &= ~Gmac0Rst;
	sys[Sysrstassert] &= ~Gmac1Rst;
	coherence();
	waitrst(&aon[Aonrststatus], Gmac0Rst);
	waitrst(&sys[Sysrststatus], Gmac1Rst);
	v0 = aon[Aonrststatus];
	v1 = sys[Sysrststatus];

	/*
	 * The v1.2a uses an RMII PHY on GMAC1; v1.3b uses RGMII on
	 * both ports.  GMAC0 is RGMII on both boards.
	 */
	vf2gmacrmii = !dtbsocmatch("starfive,visionfive-2-v1.3b");

	aonsys = vmap(0x17010000, 0x1000);
	print("vf2gmacclk: gmac0 aon %#ux %#ux %#ux %#ux rst %#ux/%#ux, "
		"gmac1 sys %#ux %#ux %#ux %#ux %#ux rst %#ux/%#ux %s, "
		"stgaxiahb %#ux aon syscon %#ux\n",
		aon[Gmac0Ahb], aon[Gmac0Axi], aon[Gmac0Tx], aon[Gmac0TxInv],
		aon[Aonrstassert], v0,
		sys[Gmac1Ahb], sys[Gmac1Axi], sys[Gmac1Ptp],
		sys[Gmac1Tx], sys[Gmac1Gtxc], sys[Sysrstassert], v1,
		vf2gmacrmii ? "rmii/100M" : "rgmii/1000M",
		sys[SysStgaxiahb],
		aonsys != nil ? aonsys[0xc/4] : 0);
	if(aonsys != nil)
		vunmap(aonsys, 0x1000);

out:
	if(aon != nil)
		vunmap(aon, Crgsize);
	if(sys != nil)
		vunmap(sys, Crgsize);
}

void
vf2sdclk(void)
{
	u32int *crg, v;

	vf2crginit();

	crg = vmap(Syscrg, Crgsize);
	if(crg == nil){
		print("vf2sdclk: vmap failed\n");
		return;
	}

	crg[Sdio1Ahb] |= Clkena;
	crg[Sdio1Sdcard] |= Clkena;
	coherence();

	crg[Sysrstassert] &= ~Sdio1Rst;
	coherence();
	waitrst(&crg[Sysrststatus], Sdio1Rst);
	v = crg[Sysrststatus];

	print("vf2sdclk: sdio1 clk %#ux %#ux rst %#ux/%#ux\n",
		crg[Sdio1Ahb], crg[Sdio1Sdcard], crg[Sysrstassert], v);
	vunmap(crg, Crgsize);
}

/*
 * OpenSBI's pm-reset cannot read the PMIC on this board, so SBI SRST
 * fails and the reset button is the only way out.  The JH7110 watchdog
 * resets the whole chip; arm it to fire at once and let it do the job.
 */
static void
vf2reset(void)
{
	u32int *crg, *wdt, *aon;

	crg = vmap(Syscrg, Crgsize);
	if(crg != nil){
		crg[WdtApb] |= Clkena;
		crg[WdtCore] |= Clkena;
		coherence();
		crg[Sysrstassert3] &= ~WdtRst;
		coherence();
		vunmap(crg, Crgsize);
	}
	wdt = vmap(Wdtphys, Wdtsize);
	if(wdt != nil){
		print("vf2reset: watchdog reset\n");
		wdt[Wdtlock] = 0x1acce551;	/* unlock */
		coherence();
		wdt[Wdtctl] = 0;		/* stop */
		wdt[Wdtctl] = 1 << 1;		/* enable reset output */
		wdt[Wdtintclr] = 1;		/* clear and reload */
		wdt[Wdtload] = 0;		/* fire at the next tick */
		wdt[Wdtctl] = (1 << 1) | 1;	/* reset output + count */
		coherence();

		delay(5000);
		print("vf2reset: watchdog did not fire\n");
	}

	/* last try: the always-on domain software reset */
	aon = vmap(0x17010000, 0x1000);
	if(aon == nil){
		print("vf2reset: cannot map aon syscon\n");
		return;
	}
	print("vf2reset: aon software reset\n");
	aon[0x28/4] &= ~(1 << 5);	/* assert reset */
	coherence();
	delay(5000);
	print("vf2reset: aon software reset did not fire\n");
}

Socmod socvf2 = {
	"vf2",
	"starfive,jh7110",
	vf2crginit,
	vf2reset,
	nil,
	nil,
	vf2early,
};
