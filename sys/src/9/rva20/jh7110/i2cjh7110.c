/*
 * Synopsys DesignWare I2C master for the StarFive JH7110.
 *
 * The JH7110 has seven of these controllers.  The board wires i2c0,
 * i2c2, i2c5 and i2c6; i2c5 carries the AXP15060 PMIC at 0x36 and an
 * AT24C04 EEPROM at 0x50, and is the one U-Boot uses to read the
 * board's EEPROM.
 *
 * The driver is polled: it pushes one command at a time and waits for
 * the FIFO status, which is plenty for the small register accesses
 * this class of device needs.  The timing registers are programmed
 * for 100kHz assuming an input clock of at most 100MHz.  The APB bus
 * is actually slower, so the real bus runs well under 100kHz, which
 * is safe for every device here.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "../port/error.h"
#include "../port/i2c.h"

enum {
	Syscrg		= 0x13020000,
	Crgsize		= 0x10000,
	Clkena		= 1U<<31,
	Sysrstassert	= 0x2f8/4,

	/* registers, word indices */
	Con		= 0x00/4,
	Tar		= 0x04/4,
	DataCmd		= 0x10/4,
	SsHcnt		= 0x14/4,
	SsLcnt		= 0x18/4,
	FsHcnt		= 0x1c/4,
	FsLcnt		= 0x20/4,
	RawIntr		= 0x34/4,
	ClrIntr		= 0x40/4,
	ClrTxAbrt	= 0x54/4,
	ClrStopDet	= 0x60/4,
	Enable		= 0x6c/4,
	Status		= 0x70/4,
	SdaHold		= 0x7c/4,
	EnableStatus	= 0x9c/4,

	/* IC_CON */
	ConMaster	= 1<<0,
	ConSpeedStd	= 1<<1,
	ConRestart	= 1<<5,
	ConSlaveDis	= 1<<6,

	/* IC_DATA_CMD */
	CmdRead		= 0x100,
	CmdStop		= 0x200,
	CmdRestart	= 0x400,

	/* IC_STATUS */
	StatusTfnf	= 1<<1,
	StatusRfne	= 1<<3,
	StatusMstAct	= 1<<5,

	/* IC_RAW_INTR_STAT */
	IntrTxAbrt	= 1<<6,
	IntrStopDet	= 1<<9,
};

typedef struct Ctlr Ctlr;
struct Ctlr {
	I2Cbus	bus;
	uintptr	pa;
	int	clk;
	int	rst;
	u32int	*reg;
};

static struct {
	char	*name;
	uintptr	pa;
	int	clk;
	int	rst;
} cfg[] = {
	{ "i2c0", 0x10030000, 138, 76 },
	{ "i2c2", 0x10050000, 140, 78 },
	{ "i2c5", 0x12050000, 143, 81 },
	{ "i2c6", 0x12060000, 144, 82 },
};

static Ctlr ctlrs[nelem(cfg)];

/* wait until (r[reg]&mask) == set, or fail */
static int
pollset(u32int *r, int reg, u32int mask, int set)
{
	int i;

	for(i = 0; i < 10000; i++){
		if(((r[reg] & mask) != 0) == set)
			return 0;
		microdelay(10);
	}
	return -1;
}

/* wait until the RX FIFO has a byte, or the controller aborts */
static int
rxready(u32int *r)
{
	int i;

	for(i = 0; i < 10000; i++){
		if(r[RawIntr] & IntrTxAbrt)
			return -1;
		if(r[Status] & StatusRfne)
			return 0;
		microdelay(10);
	}
	return -1;
}

static void
clkenable(Ctlr *c)
{
	u32int *crg;

	crg = vmap(Syscrg, Crgsize);
	if(crg == nil){
		print("i2c%s: cannot map sys crg\n", c->bus.name);
		return;
	}
	crg[c->clk] |= Clkena;
	coherence();
	crg[Sysrstassert + c->rst/32] &= ~(1U << (c->rst%32));
	coherence();
	vunmap(crg, Crgsize);
}

static int
dwinit(I2Cbus *bus)
{
	Ctlr *c;
	u32int *r;

	c = bus->ctlr;
	clkenable(c);
	if(c->reg == nil){
		c->reg = vmap(c->pa, 0x10000);
		if(c->reg == nil)
			return -1;
	}
	r = c->reg;

	r[Enable] = 0;
	if(pollset(r, EnableStatus, 1, 0) < 0){
		print("i2c%s: controller did not disable\n", bus->name);
		return -1;
	}
	r[Con] = ConMaster|ConSpeedStd|ConRestart|ConSlaveDis;
	/* at most 100MHz in: 4.0us high, 4.7us low at 100kHz */
	r[SsHcnt] = 400;
	r[SsLcnt] = 470;
	r[FsHcnt] = 60;
	r[FsLcnt] = 130;
	r[SdaHold] = 1;
	r[Enable] = 1;
	if(pollset(r, EnableStatus, 1, 1) < 0){
		print("i2c%s: controller did not enable\n", bus->name);
		return -1;
	}
	return 0;
}

/*
 * bus->io: pkt[0] is the target address with the direction bit; the
 * following olen-1 bytes are the sub-address or write data.  If ilen
 * is nonzero they are written first and then read back after a
 * repeated start.  A quick probe (no write data, no read) becomes a
 * one-byte read, which checks the address without side effects.
 */
static int
dwio(I2Cdev *dev, uchar *pkt, int olen, int ilen)
{
	Ctlr *c;
	u32int *r;
	int tar, isread, nwrite, quick, i, j, cmd;

	c = dev->bus->ctlr;
	r = c->reg;
	if(r == nil || dev->a10 || olen < 1)
		return -1;

	tar = pkt[0] >> 1;
	isread = pkt[0] & 1;
	nwrite = olen - 1;
	quick = nwrite == 0 && ilen == 0;
	if(quick)
		ilen = 1;

	if(pollset(r, Status, StatusMstAct, 0) < 0)
		return -1;

	r[Enable] = 0;
	if(pollset(r, EnableStatus, 1, 0) < 0)
		return -1;
	r[Tar] = tar;
	r[Enable] = 1;
	if(pollset(r, EnableStatus, 1, 1) < 0)
		return -1;
	USED(r[ClrIntr]);
	USED(r[ClrTxAbrt]);
	USED(r[ClrStopDet]);

	for(i = 1; i < olen; i++){
		if(pollset(r, Status, StatusTfnf, 1) < 0)
			goto fail;
		cmd = pkt[i];
		if(!(isread && ilen > 0) && i == olen-1)
			cmd |= CmdStop;
		r[DataCmd] = cmd;
	}

	for(j = 0; j < ilen; j++){
		cmd = CmdRead;
		if(j == 0 && nwrite > 0)
			cmd |= CmdRestart;
		if(j == ilen-1)
			cmd |= CmdStop;
		if(pollset(r, Status, StatusTfnf, 1) < 0)
			goto fail;
		r[DataCmd] = cmd;
		if(rxready(r) < 0)
			goto fail;
		pkt[olen+j] = r[DataCmd] & 0xff;
	}

	if(pollset(r, RawIntr, IntrStopDet, 1) < 0)
		goto fail;
	USED(r[ClrIntr]);
	if(quick)
		return olen;
	return olen + ilen;

fail:
	/* a probe of an empty address is expected to fail */
	if(!quick)
		print("i2c%s: transfer failed: status %#ux raw %#ux\n",
			c->bus.name, r[Status], r[RawIntr]);
	r[Enable] = 0;
	pollset(r, EnableStatus, 1, 0);
	USED(r[ClrIntr]);
	USED(r[ClrTxAbrt]);
	return -1;
}

void
i2cjh7110link(void)
{
	Ctlr *c;
	int i;

	if(!dtbsocmatch("starfive,jh7110"))
		return;
	for(i = 0; i < nelem(cfg); i++){
		c = &ctlrs[i];
		c->pa = cfg[i].pa;
		c->clk = cfg[i].clk;
		c->rst = cfg[i].rst;
		c->bus.name = cfg[i].name;
		c->bus.speed = 100000;
		c->bus.ctlr = c;
		c->bus.init = dwinit;
		c->bus.io = dwio;
		addi2cbus(&c->bus);
	}
}
