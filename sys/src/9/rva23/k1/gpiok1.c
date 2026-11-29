/*
 * SpacemiT K1 GPIO unit and pin mux -- the little of it the display work
 * needs: read a pin, drive it low or release it, and switch a pad between
 * its alternate functions.
 *
 * The GPIO unit (K1 UM 16.4) is four banks of 32 pins.  Banks 0..2 are
 * interleaved a word apart and bank 3 sits at +0x100; within a bank the
 * registers are PLR (level), PDR (direction), and PSR/PCR (set/clear).
 * A pin only reaches its pad when the pad's MFPR (UM 3.7, in the AIB block
 * at 0xd401e000) selects alternate function 0, so the mux lives here too.
 * gpiok3.c drives the K3's unit, which is laid out differently; the k1
 * prefix keeps the two apart in one kernel.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "k1fns.h"

enum {
	GpioPhys	= 0xD4019000ull,
	GpioSize	= 0x200,
	Bank3		= 0x100,
	Plr		= 0x00,		/* pin level, RO */
	Pdr		= 0x0C,		/* direction, 1 = output */
	Psr		= 0x18,		/* set level, WO */
	Pcr		= 0x24,		/* clear level, WO */
	Npin		= 128,

	ApbcPhys	= 0xD4015000ull,
	ApbcSize	= 0x100,
	ApbcGpio	= 0x08,		/* UM 9.2.4.3.2: bit0 bus clk, bit1 func clk, bit2 reset */

	AibPhys		= 0xD401E000ull,
	AibSize		= 0x280,
	AfMask		= 7,		/* MFPR bits 2:0, alternate function */
};

static uchar *gpio;
static uchar *aib;
static Lock gpiolock;

/*
 * Where a pin's MFPR sits in the AIB block (UM 3.7 table).  GPIO_00..85
 * are a word apart from +0x4; then come the JTAG, QSPI, MMC1 and PMIC
 * pads, and GPIO_86..92 resume at +0x1ec.  Anything else we don't touch.
 */
static long
mfproff(uint pin)
{
	if(pin <= 85)
		return 0x4 + 4*pin;
	if(pin >= 86 && pin <= 92)
		return 0x1EC + 4*(pin-86);
	return -1;
}

static ulong*
reg(uint pin, int off)
{
	uint bank;

	bank = pin/32;
	return (ulong*)(gpio + (bank == 3? Bank3: bank*4) + off);
}

int
k1gpioin(uint pin)
{
	if(gpio == nil || pin >= Npin)
		return -1;
	return (*reg(pin, Plr) >> (pin%32)) & 1;
}

/* drive the pin as an output at level v */
void
k1gpioout(uint pin, int v)
{
	ulong bit;

	if(gpio == nil || pin >= Npin)
		return;
	bit = 1UL << (pin%32);
	ilock(&gpiolock);
	*reg(pin, v? Psr: Pcr) = bit;
	*reg(pin, Pdr) |= bit;
	coherence();
	iunlock(&gpiolock);
}

/* stop driving the pin: back to an input */
void
k1gpiorelease(uint pin)
{
	if(gpio == nil || pin >= Npin)
		return;
	ilock(&gpiolock);
	*reg(pin, Pdr) &= ~(1UL << (pin%32));
	coherence();
	iunlock(&gpiolock);
}

/*
 * Select alternate function af (0 is GPIO) for a pad, leaving the pull,
 * drive and edge fields as the firmware set them.  Returns the previous
 * function so a caller can put it back, or -1 if there is no unit.
 */
int
k1pinmux(uint pin, int af)
{
	ulong *p, v;
	long off;

	if(aib == nil || (off = mfproff(pin)) < 0)
		return -1;
	p = (ulong*)(aib + off);
	ilock(&gpiolock);
	v = *p;
	*p = (v & ~AfMask) | (af & AfMask);
	coherence();
	iunlock(&gpiolock);
	return v & AfMask;
}

/* the pad's whole MFPR word, for looking at what the firmware left */
ulong
k1mfpr(uint pin)
{
	long off;

	if(aib == nil || (off = mfproff(pin)) < 0)
		return 0;
	return *(ulong*)(aib + off);
}

void
k1gpioinit(void)
{
	uchar *apbc;
	ulong v;

	if(!dtbsocmatch("spacemit,k1"))
		return;
	gpio = vmap(GpioPhys, GpioSize);
	aib = vmap(AibPhys, AibSize);
	apbc = vmap(ApbcPhys, ApbcSize);
	if(gpio == nil || aib == nil || apbc == nil){
		gpio = nil;
		aib = nil;
		return;
	}
	/* bus and functional clocks on, reset released */
	v = *(ulong*)(apbc + ApbcGpio);
	*(ulong*)(apbc + ApbcGpio) = (v & ~0x4) | 0x3;
	coherence();
	vunmap(apbc, ApbcSize);
}
