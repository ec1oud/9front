/*
 * StarFive JH7110: the VisionFive 2's four U74 application harts
 * (RVA20) plus hart 0, the S7 management core.  Hart 0 is not a
 * usable application hart: OpenSBI gives it no S-mode PLIC context,
 * so the kernel must not boot on it or start it as a secondary.
 *
 * Clocks and resets are left as u-boot and OpenSBI programmed them;
 * the devices this kernel drives through them are brought up by
 * their own drivers.  The GMAC is the exception: u-boot gates it
 * before boot, so the Ethernet driver asks for its SYS-CRG clocks
 * and resets explicitly.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"

/*
 * SYS CRG (JH7110 TRM 2.2, 0x1302_0000).  Clock gates are one
 * register per clock ID at 4*id, with enable in bit 31.  GMAC1's
 * clock IDs and reset IDs come from the Linux clock and reset
 * bindings; 97=AHB, 98=AXI, 102=PTP, 105=TX, 107=GTXC, and
 * resets 66 (AXI) and 67 (AHB).
 */
enum {
	Syscrg		= 0x13020000,
	Syscrgsize	= 0x10000,

	Clkena		= 1U << 31,

	Gmac1Ahb	= 97,
	Gmac1Axi	= 98,
	Gmac1Ptp	= 102,
	Gmac1Tx		= 105,
	Gmac1Gtxc	= 107,

	/* reset assert/status words holding IDs 64-95 */
	Rstassert	= 0x2f8/4 + 66/32,
	Rststatus	= 0x308/4 + 66/32,
	Gmac1Rst	= (1U << (66 % 32)) | (1U << (67 % 32)),
};

int vf2gmacrmii;	/* GMAC1 TX clock mux selects RMII */

static void
vf2early(void)
{
	soc.hobbled = 1;	/* hart 0 has only an M-mode PLIC context */
}

void
vf2gmacclk(void)
{
	u32int *crg, v;
	int i;

	v = 0;

	crg = vmap(Syscrg, Syscrgsize);
	if(crg == nil){
		print("vf2gmacclk: vmap failed\n");
		return;
	}

	crg[Gmac1Ahb] |= Clkena;
	crg[Gmac1Axi] |= Clkena;
	crg[Gmac1Ptp] |= Clkena;
	crg[Gmac1Tx] |= Clkena;
	crg[Gmac1Gtxc] |= Clkena;
	coherence();

	/* bit 24 of the TX GMUX selects RMII_RTX (1) or GTXCLK (0);
	 * the v1.3b board uses the RGMII clock even with that mux set,
	 * so use the board compatible to pick the PHY interface. */
	vf2gmacrmii = !dtbsocmatch("starfive,visionfive-2-v1.3b");

	crg[Rstassert] &= ~Gmac1Rst;
	coherence();
	for(i = 0; i < 1000; i++){
		v = crg[Rststatus];
		if((v & Gmac1Rst) == 0)
			break;
		microdelay(10);
	}

	print("vf2gmacclk: clk %#ux %#ux %#ux %#ux %#ux rst %#ux/%#ux %s\n",
		crg[Gmac1Ahb], crg[Gmac1Axi], crg[Gmac1Ptp],
		crg[Gmac1Tx], crg[Gmac1Gtxc], crg[Rstassert], v,
		vf2gmacrmii ? "rmii/100M" : "rgmii/1000M");
	vunmap(crg, Syscrgsize);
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
