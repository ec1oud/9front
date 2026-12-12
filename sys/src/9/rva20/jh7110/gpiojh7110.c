/*
 * GPIO for the StarFive JH7110's two pin controllers.
 *
 * The system controller at 0x1304_0000 owns GPIO0..63; the always-on
 * controller at 0x1702_0000 owns RGPIO0..3, of which RGPIO3 is the
 * status LED (and a boot-mode strap).  Both use the same layout: four
 * pins pack into one 32-bit word, a byte per pin, with the output
 * level in DOUT, the output enable in DOEN (active low: zero drives
 * the pad) and the input-pad select in GPI.  The pin levels
 * themselves are one bit per pin in a separate register.
 *
 * The device name space has room for one controller, so both are
 * presented as one: GPIO0..63 then RGPIO0..3 at 64..67.
 *
 * Pin mux is left alone: the firmware has already routed the pins we
 * care about to GPIO, and changing the mux of a pad that belongs to
 * the SD or GMAC controller would be worse than leaving it alone;
 * gpiok3.c makes the same choice.  The input path (GPI select and the
 * pad's input buffer) is set only for pins a caller actually uses, so
 * the named board pins are the only ones touched.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"

enum {
	Sysbase		= 0x13040000,
	Aonbase		= 0x17020000,
	Mapsize		= 0x10000,

	Syscrg		= 0x13020000,
	Aoncrg		= 0x17000000,
	Crgsize		= 0x10000,

	Nsys		= 64,
	Naon		= 4,
	Npin		= Nsys+Naon,

	/* four 8-bit fields per word, one per pin */
	SysDoen		= 0x000/4,
	SysDout		= 0x040/4,
	SysGpi		= 0x080/4,
	AonDoen		= 0x000/4,
	AonDout		= 0x004/4,
	AonGpi		= 0x008/4,

	/* input levels, one bit per pin, 32 pins per word */
	SysIn		= 0x118/4,
	AonIn		= 0x02c/4,

	/* per-pin pad config: input enable and schmitt trigger */
	SysPadcfg	= 0x120/4,
	AonPadcfg	= 0x030/4,
	Padie		= 1<<0,
	Padsmt		= 1<<6,

	/* SYS CRG clock 112 is JH7110_SYSCLK_IOMUX_APB */
	IomuxClk	= 112,
	IomuxRst	= 2,		/* JH7110_SYSRST_IOMUX_APB, AONRST_IOMUX */
	Sysrstassert	= 0x2f8/4,
	Aonrstassert	= 0x38/4,

	Clkena		= 1U<<31,
};

static u32int *sysgpio;
static u32int *aongpio;
static Lock gpiolock;

static Gpioifc gpioifc = {
	.name	= "jh7110",
	.npin	= Npin,
};

/* the board's names for the pins we know */
static Gpiopin vf2pins[] = {
	{ 26,	"pcie0rst" },
	{ 28,	"pcie1rst" },
	{ 35,	"wdo" },
	{ 41,	"sdcd" },
	{ 64,	"boot0" },
	{ 65,	"boot1" },
	{ 66,	"boot2" },
	{ 67,	"led" },
};

static u32int*
base(uint pin)
{
	if(pin >= Npin)
		return nil;
	return pin < Nsys? sysgpio: aongpio;
}

static int
pinno(uint pin)
{
	return pin < Nsys? pin: pin-Nsys;
}

/* set one pin's byte in a four-pins-per-word register */
static void
fieldset(u32int *b, int reg, uint pin, u32int v)
{
	int o, s;
	u32int m;

	o = pinno(pin)/4;		/* one word per four pins */
	s = 8*(pinno(pin)%4);
	m = 0xff << s;
	b[reg+o] = (b[reg+o] & ~m) | ((v & 0xff) << s);
}

/*
 * Route the pin's pad to the GPIO input and enable the input buffer.
 * Called only for the pins a user asks for, so pads belonging to other
 * controllers keep the firmware's settings.
 */
static void
configure(u32int *b, uint pin)
{
	int p, o, s;
	u32int m;

	p = pinno(pin);
	fieldset(b, pin < Nsys? SysGpi: AonGpi, pin, p+2);
	/* pad config is one byte per pin */
	o = pin < Nsys? SysPadcfg: AonPadcfg;
	o += p/4;
	s = 8*(p%4);
	m = (Padie|Padsmt) << s;
	b[o] = (b[o] & ~m) | m;
	coherence();
}

static int
level(uint pin)
{
	u32int *b;
	int p, o;

	if((b = base(pin)) == nil)
		return -1;
	p = pinno(pin);
	o = pin < Nsys? SysIn: AonIn;
	return (b[o+p/32] >> (p%32)) & 1;
}

static void
jh7110out(uint pin, int v)
{
	u32int *b;

	if((b = base(pin)) == nil)
		return;
	ilock(&gpiolock);
	configure(b, pin);
	fieldset(b, pin < Nsys? SysDout: AonDout, pin, v? 1: 0);
	/* DOEN is active low: 0 drives the pad, 1 leaves it an input */
	fieldset(b, pin < Nsys? SysDoen: AonDoen, pin, 0);
	coherence();
	iunlock(&gpiolock);
}

static int
jh7110in(uint pin)
{
	u32int *b;

	if((b = base(pin)) == nil)
		return -1;
	ilock(&gpiolock);
	configure(b, pin);
	fieldset(b, pin < Nsys? SysDoen: AonDoen, pin, 1);
	coherence();
	iunlock(&gpiolock);
	return level(pin);
}

static int
jh7110peek(uint pin)
{
	u32int *b;
	int v;

	if((b = base(pin)) == nil)
		return -1;
	ilock(&gpiolock);
	configure(b, pin);
	iunlock(&gpiolock);
	v = level(pin);
	return v;
}

/*
 * Edge interrupts need the controllers' pin-change logic and the two
 * PLIC lines wired together; nothing uses them yet.
 */
static void
jh7110intrenable(uint, int, void (*)(uint, void*), void*)
{
}

static void
jh7110intrdisable(uint)
{
}

static void
syscrginit(void)
{
	u32int *crg;

	crg = vmap(Syscrg, Crgsize);
	if(crg == nil){
		print("gpiojh7110: cannot map sys crg\n");
		return;
	}
	crg[IomuxClk] |= Clkena;
	coherence();
	crg[Sysrstassert + IomuxRst/32] &= ~(1U << (IomuxRst%32));
	coherence();
	vunmap(crg, Crgsize);
}

static void
aoncrginit(void)
{
	u32int *crg;

	crg = vmap(Aoncrg, Crgsize);
	if(crg == nil){
		print("gpiojh7110: cannot map aon crg\n");
		return;
	}
	crg[Aonrstassert + IomuxRst/32] &= ~(1U << (IomuxRst%32));
	coherence();
	vunmap(crg, Crgsize);
}

void
gpiojh7110init(void)
{
	if(!dtbsocmatch("starfive,jh7110"))
		return;
	if(sysgpio != nil || aongpio != nil)
		return;

	syscrginit();
	aoncrginit();

	sysgpio = vmap(Sysbase, Mapsize);
	aongpio = vmap(Aonbase, Mapsize);
	if(sysgpio == nil || aongpio == nil){
		print("gpiojh7110: cannot map gpio\n");
		if(sysgpio != nil)
			vunmap(sysgpio, Mapsize);
		if(aongpio != nil)
			vunmap(aongpio, Mapsize);
		sysgpio = aongpio = nil;
		return;
	}

	gpioifc.out = jh7110out;
	gpioifc.in = jh7110in;
	gpioifc.peek = jh7110peek;
	gpioifc.intrenable = jh7110intrenable;
	gpioifc.intrdisable = jh7110intrdisable;
	addgpio(&gpioifc);
	gpionames(vf2pins, nelem(vf2pins));
	print("gpiojh7110: %d pins\n", Npin);
}

void
gpiojh7110link(void)
{
	gpiojh7110init();
}
