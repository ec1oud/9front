/*
 * The HDMI connector's DDC lines, bit-banged as an I2C bus so EDID can be
 * read from userspace: bind '#J' /dev and read /dev/i2c.ddc/0x50.
 *
 * The K1's HDMI block has its own I2C master for this (K1 UM 12.2.1), but
 * its registers are undocumented.  The pads are not: on the BPI-F3 the
 * DDC clock and data are GPIO_86 and GPIO_87 on alternate function 1
 * (the live DTB's hdmi_0_grp), and function 0 hands them to the GPIO unit.
 * So for the length of each transfer we borrow the two pads, wiggle them
 * open-drain -- never driving high, only releasing to the sink's pull-ups
 * -- and give them back to the HDMI block before returning.  DDC is idle
 * while a picture is being scanned out, so the display does not notice.
 *
 * The protocol half is bcm/i2cgpio.c's.
 */
#include	"u.h"
#include	"../port/lib.h"
#include	"../port/error.h"
#include	"mem.h"
#include	"dat.h"
#include	"fns.h"
#include	"k1fns.h"
#include	"../port/i2c.h"

enum {
	Sclpin	= 86,
	Sdapin	= 87,
	Afgpio	= 0,
	Afhdmi	= 1,
};

typedef struct Ctlr Ctlr;
struct Ctlr
{
	uint	sda, scl;
	int	delay;
	int	sclaf, sdaaf;	/* the functions we borrowed the pads from */
};

static void
Setpin(uint pin, int val)
{
	if(val)
		k1gpiorelease(pin);
	else
		k1gpioout(pin, 0);
}

static int
Getpin(uint pin)
{
	return k1gpioin(pin);
}

static void
Delay(Ctlr *ctlr)
{
	microdelay(ctlr->delay);
}

static int
Stretch(Ctlr *ctlr)
{
	ulong to;

	to = µs();
	do {
		if(Getpin(ctlr->scl))
			return 0;
	} while(µs() - to < 25*1000);
	return -1;
}

static int
Writebit(Ctlr *ctlr, int bit)
{
	Setpin(ctlr->sda, bit);
	Delay(ctlr);
	Setpin(ctlr->scl, 1);
	Delay(ctlr);
	if(Stretch(ctlr) < 0)
		return -1;
	if(bit && !Getpin(ctlr->sda))
		return -2;
	Setpin(ctlr->scl, 0);
	return 0;
}

static int
Readbit(Ctlr *ctlr)
{
	int bit;

	Setpin(ctlr->sda, 1);
	Delay(ctlr);
	Setpin(ctlr->scl, 1);
	if(Stretch(ctlr) < 0)
		return -1;
	Delay(ctlr);
	bit = Getpin(ctlr->sda);
	Setpin(ctlr->scl, 0);
	return bit;
}

static int
Readbyte(Ctlr *ctlr, int nack)
{
	int byte, i, e;

	byte = 0;
	for(i=0; i<8; i++){
		if((e = Readbit(ctlr)) < 0)
			return e;
		byte <<= 1;
		byte |= e;
	}
	if((e = Writebit(ctlr, nack)) < 0)
		return e;
	return byte;
}

static int
Writebyte(Ctlr *ctlr, int byte)
{
	int i, e;

	for(i=0; i<8; i++){
		if((e = Writebit(ctlr, (byte>>7)&1)) < 0)
			return  e;
		byte <<= 1;
	}
	return Readbit(ctlr);
}

static int
Start(Ctlr *ctlr)
{
	if(!Getpin(ctlr->sda) || !Getpin(ctlr->scl))
		return -2;
	Setpin(ctlr->sda, 0);
	Delay(ctlr);
	Setpin(ctlr->scl, 0);
	return 0;
}

static int
Restart(Ctlr *ctlr)
{
	Setpin(ctlr->sda, 1);
	Delay(ctlr);
	Setpin(ctlr->scl, 1);
	if(Stretch(ctlr) < 0)
		return -1;
	Delay(ctlr);
	return Start(ctlr);
}

static int
Stop(Ctlr *ctlr)
{
	Setpin(ctlr->sda, 0);
	Delay(ctlr);
	Setpin(ctlr->scl, 1);
	if(Stretch(ctlr) < 0){
		Setpin(ctlr->sda, 1);
		return -1;
	}
	Delay(ctlr);
	Setpin(ctlr->sda, 1);
	Delay(ctlr);
	return 0;
}

/* take the pads: released (input) first, so the switch itself is silent */
static void
borrow(Ctlr *ctlr)
{
	k1gpiorelease(ctlr->scl);
	k1gpiorelease(ctlr->sda);
	ctlr->sclaf = k1pinmux(ctlr->scl, Afgpio);
	ctlr->sdaaf = k1pinmux(ctlr->sda, Afgpio);
}

static void
restore(Ctlr *ctlr)
{
	k1gpiorelease(ctlr->scl);
	k1gpiorelease(ctlr->sda);
	if(ctlr->sclaf >= 0)
		k1pinmux(ctlr->scl, ctlr->sclaf);
	if(ctlr->sdaaf >= 0)
		k1pinmux(ctlr->sda, ctlr->sdaaf);
}

static int
init(I2Cbus *bus)
{
	Ctlr *ctlr = bus->ctlr;

	ctlr->delay = 1 + (1000000 / (2 * bus->speed));
	return 0;
}

static int
io(I2Cdev *dev, uchar *pkt, int olen, int ilen)
{
	I2Cbus *bus = dev->bus;
	Ctlr *ctlr = bus->ctlr;
	int i, o, v, alen;

	alen = olen > 0;
	if(olen > alen && (pkt[0] & 0xF8) == 0xF0)
		alen++;

	borrow(ctlr);
	o = 0;
	if((v = Start(ctlr)) < 0)
		goto Out;
	if(olen > alen)
		pkt[0] &= ~1;
	for(o=0; o<olen; o++){
		if((v = Writebyte(ctlr, pkt[o])) != 0)
			goto Stop;
	}
	if(ilen <= 0 || olen <= 0)
		goto Stop;
	if((pkt[0]&1) == 0){
		if((v = Restart(ctlr)) < 0)
			goto Stop;
		pkt[0] |= 1;
		for(i=0; i<alen; i++){
			if((v = Writebyte(ctlr, pkt[i])) != 0)
				goto Stop;
		}
	}
	for(i=1; i<=ilen; i++){
		if((v = Readbyte(ctlr, i==ilen)) < 0)
			goto Stop;
		pkt[o++] = v;
	}
Stop:
	Stop(ctlr);
Out:
	restore(ctlr);
	if(v == -2)	/* arbitration lost */
		return -1;
	return o;
}

static Ctlr ctlr = {
	.scl = Sclpin,
	.sda = Sdapin,
};
static I2Cbus ddc = {"ddc", 100*1000, &ctlr, init, io};

/*
 * Read the first n bytes of the EDID at boot, for screen.c.  This goes
 * straight to the bus: devi2c only lets its own transfers through once
 * userspace has walked #J and probed the bus, which has not happened yet.
 */
int
ddcread(uchar *buf, int n)
{
	I2Cdev dev;
	uchar pkt[2+256];

	if(n > 256)
		n = 256;
	if(ctlr.delay == 0)
		init(&ddc);
	memset(&dev, 0, sizeof dev);
	dev.bus = &ddc;
	dev.addr = 0x50;
	pkt[0] = dev.addr<<1;	/* write the offset, then read from it */
	pkt[1] = 0;
	if(io(&dev, pkt, 2, n) != 2+n)
		return -1;
	memmove(buf, pkt+2, n);
	return n;
}

void
i2cddclink(void)
{
	uvlong b, s;

	/*
	 * Only where the firmware left HDMI running: that is what tells us
	 * this is a board with the connector on these pads.  Elsewhere 86/87
	 * may be a UART, and probing the bus would scribble on it.
	 */
	if(!dtbsocmatch("spacemit,k1") || dtbframebuffer(&b, &s) < 0)
		return;
	addi2cbus(&ddc);
}
