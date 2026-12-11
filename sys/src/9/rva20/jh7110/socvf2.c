/*
 * StarFive JH7110: the VisionFive 2's four U74 application harts
 * (RVA20) plus hart 0, the S7 management core.  Hart 0 is not a
 * usable application hart: OpenSBI gives it no S-mode PLIC context,
 * so the kernel must not boot on it or start it as a secondary.
 *
 * Clocks and resets are left as u-boot and OpenSBI programmed them;
 * the devices this kernel drives through them are brought up by
 * their own drivers.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"

static void
vf2early(void)
{
	soc.hobbled = 1;	/* hart 0 has only an M-mode PLIC context */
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
