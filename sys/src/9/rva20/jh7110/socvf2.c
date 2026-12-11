/*
 * StarFive JH7110: the VisionFive 2's four U74 application harts
 * (RVA20) plus hart 0, the S7 management core.  Hart 0 is not a
 * usable application hart: OpenSBI gives it no S-mode PLIC context,
 * so the kernel must not boot on it or start it as a secondary.
 *
 * Clocks and resets are left as u-boot and OpenSBI programmed them;
 * the devices this kernel drives through them are brought up by
 * their own drivers.  The GMACs are the exception: u-boot gates
 * them before boot, so the Ethernet driver asks for their CRG
 * clocks and resets explicitly.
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
	Aoncrg		= 0x17000000,
	Syscrg		= 0x13020000,
	Crgsize		= 0x10000,

	Clkena		= 1U << 31,

	/* AON clock IDs: AHB 2, AXI 3, TX 5 */
	Gmac0Ahb	= 2,
	Gmac0Axi	= 3,
	Gmac0Tx		= 5,

	/* SYS clock IDs: GMAC1 AHB 97, AXI 98, PTP 102, TX 105, GTXC 107;
	 * GMAC0 PTP 109, GTXC 111 */
	Gmac1Ahb	= 97,
	Gmac1Axi	= 98,
	Gmac1Ptp	= 102,
	Gmac1Tx		= 105,
	Gmac1Gtxc	= 107,
	Gmac0Ptp	= 109,
	Gmac0Gtxc	= 111,

	Sdio1Ahb	= 92,
	Sdio1Sdcard	= 94,

	/* reset assert/status offsets */
	Aonrstassert	= 0x38/4,
	Aonrststatus	= 0x3c/4,
	Sysrstassert	= 0x2f8/4 + 66/32,
	Sysrststatus	= 0x308/4 + 66/32,

	Gmac0Rst	= (1U << 0) | (1U << 1),
	Gmac1Rst	= (1U << (66 % 32)) | (1U << (67 % 32)),
	Sdio1Rst	= 1U << (65 % 32),
};

int vf2gmacrmii;	/* GMAC1 is RMII on the v1.2a board */

static void
vf2early(void)
{
	soc.hobbled = 1;	/* hart 0 has only an M-mode PLIC context */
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

	aon = vmap(Aoncrg, Crgsize);
	sys = vmap(Syscrg, Crgsize);
	if(aon == nil || sys == nil){
		print("vf2gmacclk: vmap failed\n");
		goto out;
	}

	/* GMAC0: AON AHB/AXI/TX gates, SYS PTP/GTXC gates */
	aon[Gmac0Ahb] |= Clkena;
	aon[Gmac0Axi] |= Clkena;
	aon[Gmac0Tx] |= Clkena;
	sys[Gmac0Ptp] |= Clkena;
	sys[Gmac0Gtxc] |= Clkena;

	/* GMAC1: SYS AHB/AXI/PTP/TX/GTXC gates */
	sys[Gmac1Ahb] |= Clkena;
	sys[Gmac1Axi] |= Clkena;
	sys[Gmac1Ptp] |= Clkena;
	sys[Gmac1Tx] |= Clkena;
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
	print("vf2gmacclk: gmac0 aon %#ux %#ux %#ux rst %#ux/%#ux, "
		"gmac1 sys %#ux %#ux %#ux %#ux %#ux rst %#ux/%#ux %s, "
		"aon syscon %#ux\n",
		aon[Gmac0Ahb], aon[Gmac0Axi], aon[Gmac0Tx],
		aon[Aonrstassert], v0,
		sys[Gmac1Ahb], sys[Gmac1Axi], sys[Gmac1Ptp],
		sys[Gmac1Tx], sys[Gmac1Gtxc], sys[Sysrstassert], v1,
		vf2gmacrmii ? "rmii/100M" : "rgmii/1000M",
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

Socmod socvf2 = {
	"vf2",
	"starfive,jh7110",
	nil,
	nil,
	nil,
	nil,
	vf2early,
};
