/*
 * StarFive JH7110 SD host (Synopsys DW MSHC), microSD slot.
 *
 * The controller is the Synopsys DesignWare Mobile Storage Host
 * Controller, not SDHCI: registers live at 0x000-0x110 and the data
 * FIFO is separate.  Data moves through the internal DMA controller
 * (IDMAC) using a list of two-buffer descriptors, polled rather than
 * interrupt driven.
 *
 * The card-detect pin is a GPIO in the VF2 device tree; for now the
 * driver assumes the card is present, which is true for a boot with
 * the card inserted.
 *
 * The SDIO1 pads are muxed by u-boot, which probes mmc1 while looking
 * for a boot device, so the driver leaves the pin mux alone.  The CIU
 * clock (SDIO1_SDCARD) runs at 50MHz, as the device tree assigns it.
 */
#include "u.h"
#include "../port/lib.h"
#include "../port/error.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../port/sd.h"

extern void vf2sdclk(void);

/* DW MSHC registers, by u32int index */
enum {
	Ctrl		= 0x000/4,
	Pwren		= 0x004/4,
	Clkdiv		= 0x008/4,
	Clksrc		= 0x00c/4,
	Clkena		= 0x010/4,
	Tmout		= 0x014/4,
	Ctype		= 0x018/4,
	Blksiz		= 0x01c/4,
	Bytcnt		= 0x020/4,
	Intmask		= 0x024/4,
	Cmdarg		= 0x028/4,
	Cmdreg		= 0x02c/4,
	Resp0		= 0x030/4,
	Resp1		= 0x034/4,
	Resp2		= 0x038/4,
	Resp3		= 0x03c/4,
	Mintsts		= 0x040/4,
	Rintsts		= 0x044/4,
	Status		= 0x048/4,
	Fifoth		= 0x04c/4,
	Cdetect		= 0x050/4,
	Wrtprt		= 0x054/4,
	Gpio		= 0x058/4,
	Tcbcnt		= 0x05c/4,
	Tbbcnt		= 0x060/4,
	Debnce		= 0x064/4,
	Usrid		= 0x068/4,
	Verid		= 0x06c/4,
	Hcon		= 0x070/4,
	Uhsreg		= 0x074/4,
	Rstn		= 0x078/4,
	Bmod		= 0x080/4,
	Pldmnd		= 0x084/4,
	Dbaddr		= 0x088/4,
	Idsts		= 0x08c/4,
	Idinten		= 0x090/4,
	Dscaddr		= 0x094/4,
	Bufaddr		= 0x098/4,
	Cdthrctl	= 0x100/4,
	Uhsreg_ext	= 0x108/4,
	Ddr_reg		= 0x10c/4,
};

enum {					/* Ctrl */
	CtrlReset	= 1U << 0,
	CtrlFiforeset	= 1U << 1,
	CtrlDmareset	= 1U << 2,
	CtrlInten	= 1U << 4,
	CtrlDmaen	= 1U << 5,
	CtrlUseidmac	= 1U << 25,
};

enum {					/* Clkena */
	ClkenaEnable	= 1U << 0,
	ClkenaLowpwr	= 1U << 16,
};

enum {					/* Ctype */
	Ctype1bit	= 0,
	Ctype4bit	= 1U << 0,
	Ctype8bit	= 1U << 16,
};

enum {					/* Rintsts / Intmask */
	IntSdio		= 1U << 16,
	IntEbe		= 1U << 15,
	IntAcd		= 1U << 14,
	IntSbe		= 1U << 13,
	IntHle		= 1U << 12,
	IntFrun		= 1U << 11,
	IntHto		= 1U << 10,
	IntDrto		= 1U << 9,
	IntRto		= 1U << 8,
	IntDcrc		= 1U << 7,
	IntRcrc		= 1U << 6,
	IntRxdr		= 1U << 5,
	IntTxdr		= 1U << 4,
	IntDataover	= 1U << 3,
	IntCmddone	= 1U << 2,
	IntResperr	= 1U << 1,
	IntCd		= 1U << 0,

	/* ACD is auto-command done, not an error */
	IntErr		= IntEbe|IntSbe|IntHle|IntFrun|IntHto
			|IntDrto|IntRto|IntDcrc|IntRcrc|IntResperr,
	Allintclr	= 0x1ffff,
};

enum {					/* Cmdreg */
	CmdStart	= 1U << 31,
	CmdUsehold	= 1U << 29,
	CmdVoltswitch	= 1U << 28,
	CmdCcs		= 1U << 23,
	CmdUpdclk	= 1U << 21,
	CmdInit		= 1U << 15,
	CmdStop		= 1U << 14,
	CmdPrvdatwait	= 1U << 13,
	CmdSendstop	= 1U << 12,
	CmdStrmmode	= 1U << 11,
	CmdDatwr	= 1U << 10,
	CmdDatexp	= 1U << 9,
	CmdRespcrc	= 1U << 8,
	CmdResplong	= 1U << 7,
	CmdRespexp	= 1U << 6,
	CmdIndx		= 0x3f,
};

enum {					/* Bmod */
	BmodSwr		= 1U << 0,
	BmodFixedburst	= 1U << 1,
	BmodIdmac	= 1U << 7,
};

enum {					/* Status */
	StatusBusy	= 1U << 9,
	StatusFifocnt	= 0x1fff << 17,
};

enum {
	Msize		= 0x2,		/* FIFO burst size: 8 transfers */
};

enum {					/* Idsts / Idinten */
	IdTxdma		= 1U << 0,	/* host to card complete */
	IdRxdma		= 1U << 1,	/* card to host complete */
	IdFbe		= 1U << 2,	/* fatal bus error */
	IdDu		= 1U << 4,	/* descriptor unavailable */
	IdCes		= 1U << 5,	/* card error summary */
	IdNis		= 1U << 8,
	IdAis		= 1U << 9,
};

enum {					/* descriptor ctl word */
	DscOwn		= 1U << 31,
	DscFirst	= 1U << 3,
	DscLast		= 1U << 2,
	DscNoint	= 1U << 1,

	Dmamax		= 8192,		/* bytes per descriptor, two buffers */
};

#define Setfifoth(m, r, t)	(((m) & 7) << 28 \
				| ((r) & 0xfff) << 16 | ((t) & 0xfff))

typedef struct Desc Desc;
struct Desc {
	u32int	ctl;		/* own, first/last, interrupt */
	u32int	len;		/* buffer 1 size, buffer 2 size at bit 13 */
	u32int	buf1;
	u32int	buf2;		/* second buffer address, 0 if unused */
};

typedef struct Ctlr Ctlr;
struct Ctlr {
	u32int	*regs;
	uvlong	base;
	int	irq;
	ulong	bus_hz;
	u32int	verid;
	int	fifo;		/* FIFO register index */
	int	fifodepth;
	int	width;		/* bus width in bits */
	ulong	speed;		/* current clock in Hz */
	int	cardpresent;
	int	datapending;	/* data command issued, transfer not finished */
	int	pendclk;	/* clock change deferred until the transfer ends */
	ulong	pendspeed;
	int	nerr;
	Desc	*desc;		/* descriptor list, grown as needed */
	int	desclen;
};

static Ctlr sdctlr = {
	.base	= 0x16020000,
	.irq	= 75,
	.bus_hz	= 50000000,
	.fifodepth = 32,
};

static u32int
rd32(Ctlr *c, uintptr reg)
{
	coherence();
	return c->regs[reg];
}

static void
wr32(Ctlr *c, uintptr reg, u32int v)
{
	c->regs[reg] = v;
	coherence();
}

/*
 * Ask the CIU to apply CLKDIV/CLKENA.  There is no response; the
 * command-done bit is only a convenience.
 */
static void
sdhupdclk(Ctlr *c)
{
	u32int i;

	wr32(c, Rintsts, Allintclr);
	wr32(c, Cmdreg, CmdUpdclk | CmdPrvdatwait | CmdStart);
	for(i = 0; i < 1000; i++){
		if(rd32(c, Rintsts) & (IntCmddone|IntErr))
			break;
		microdelay(10);
	}
	wr32(c, Rintsts, Allintclr);
}

static void
sdhclk(Ctlr *c, ulong speed)
{
	u32int div;

	if(speed == 0)
		return;
	/*
	 * Stopping the clock and issuing an update-clock command would
	 * abort a transfer in flight; sdmmc changes the speed between
	 * CMD6 and reading its data payload.  Do it before the next
	 * command instead.
	 */
	if(c->datapending){
		c->pendclk = 1;
		c->pendspeed = speed;
		return;
	}
	if(speed > c->bus_hz)
		speed = c->bus_hz;
	c->speed = speed;
	div = c->bus_hz / speed;
	if(c->bus_hz % speed != 0 && c->bus_hz > speed)
		div++;
	div = c->bus_hz != speed ? (div + 1) / 2 : 0;
	if(div > 0xff)
		div = 0xff;

	wr32(c, Clkena, 0);
	wr32(c, Clksrc, 0);
	sdhupdclk(c);
	wr32(c, Clkdiv, div);
	sdhupdclk(c);
	wr32(c, Clkena, ClkenaEnable);
	sdhupdclk(c);
}

/*
 * Reset the controller after an error.  Clearing HAL is not enough:
 * HLE leaves the controller locked, so reset it and put back the
 * clock and bus width that sdmmc negotiated.  The card itself keeps
 * its state; sdmmc retries the command that failed.
 */
static void
sdhreset(Ctlr *c)
{
	u32int i;

	wr32(c, Clkena, 0);
	wr32(c, Clksrc, 0);
	wr32(c, Ctrl, CtrlReset);
	for(i = 0; i < 1000; i++){
		if((rd32(c, Ctrl) & CtrlReset) == 0)
			break;
		microdelay(100);
	}
	wr32(c, Ctrl, CtrlFiforeset|CtrlDmareset);
	for(i = 0; i < 1000; i++){
		if((rd32(c, Ctrl) & (CtrlFiforeset|CtrlDmareset)) == 0)
			break;
		microdelay(100);
	}
	wr32(c, Bmod, BmodSwr);
	for(i = 0; i < 1000; i++){
		if((rd32(c, Bmod) & BmodSwr) == 0)
			break;
		microdelay(10);
	}
	wr32(c, Idinten, 0);
	wr32(c, Pwren, 1);
	wr32(c, Tmout, 0xffffffff);
	switch(c->width){
	case 4:
		wr32(c, Ctype, Ctype4bit);
		break;
	case 8:
		wr32(c, Ctype, Ctype8bit);
		break;
	default:
		wr32(c, Ctype, Ctype1bit);
		break;
	}
	wr32(c, Intmask, 0);
	wr32(c, Rintsts, Allintclr);
	wr32(c, Fifoth, Setfifoth(Msize, c->fifodepth/2 - 1,
		c->fifodepth/2));
	c->datapending = 0;
	c->pendclk = 0;
	sdhclk(c, c->speed ? c->speed : 400000);
}

static int
sdhinit(SDio *io)
{
	Ctlr *c;

	c = io->aux;
	vf2sdclk();

	c->regs = (u32int*)vmap(c->base, 0x10000);
	if(c->regs == nil){
		print("sdjh7110: vmap(%#llux) failed\n", c->base);
		return -1;
	}

	c->width = 1;
	c->speed = 400000;
	sdhreset(c);

	c->verid = rd32(c, Verid);
	/* 2.40a and later moved the FIFO to 0x200 */
	c->fifo = ((c->verid & 0xffff) < 0x240a ? 0x100 : 0x200) / 4;
	c->cardpresent = 1;

	print("sdjh7110: ver %#ux hcon %#ux fifo @%#ux base %#llux irq %d\n",
		c->verid, rd32(c, Hcon), c->fifo*4, c->base, c->irq);
	return 0;
}

static void
sdhenable(SDio *io)
{
	Ctlr *c;

	c = io->aux;
	c->cardpresent = 1;
}

static void
sdhdisable(SDio *io)
{
	Ctlr *c;

	c = io->aux;
	wr32(c, Clkena, 0);
	wr32(c, Pwren, 0);
}

static int
sdhinquiry(SDio *io, char *buf, int n)
{
	Ctlr *c;

	c = io->aux;
	return snprint(buf, n, "JH7110 DW MSHC ver %#ux", c->verid);
}

static void
sdhfifoabort(Ctlr *c)
{
	u32int i;

	wr32(c, Ctrl, rd32(c, Ctrl) | CtrlFiforeset);
	for(i = 0; i < 1000; i++){
		if((rd32(c, Ctrl) & CtrlFiforeset) == 0)
			break;
		microdelay(10);
	}
	wr32(c, Rintsts, Allintclr);
}

static int
sdhcmd(SDio *io, SDiocmd *cmd, u32int arg, u32int *resp)
{
	Ctlr *c;
	u32int cmdr, i;
	ulong now;
	int n;

	c = io->aux;
	if(c->cardpresent == 0)
		error(Eio);

	for(n = 0; n < 1000; n++){
		if((rd32(c, Status) & StatusBusy) == 0)
			break;
		microdelay(100);
	}
	if(c->pendclk){
		c->pendclk = 0;
		c->datapending = 0;
		sdhclk(c, c->pendspeed);
	}
	wr32(c, Rintsts, Allintclr);

	cmdr = (cmd->index & CmdIndx);
	cmdr |= CmdStart | CmdUsehold;
	/* CMD0 and CMD12 abort whatever transfer the card is in. */
	if(cmd->index == 0 || cmd == &STOP_TRANSMISSION)
		cmdr |= CmdStop;
	switch(cmd->resp){
	case 0:
		break;
	case 2:
		cmdr |= CmdRespexp | CmdResplong | CmdRespcrc;
		break;
	case 3:
		cmdr |= CmdRespexp;
		break;
	default:
		cmdr |= CmdRespexp | CmdRespcrc;
		break;
	}
	if(cmd->busy)
		cmdr |= CmdPrvdatwait;
	if(cmd->data){
		cmdr |= CmdDatexp | CmdPrvdatwait;
		if((cmd->data & 1) == 0)
			cmdr |= CmdDatwr;
	}

	c->datapending = cmd->data != 0;
	wr32(c, Cmdarg, arg);
	wr32(c, Cmdreg, cmdr);

	now = m->ticks;
	for(;;){
		i = rd32(c, Rintsts);
		if(i & (IntCmddone|IntErr))
			break;
		if((long)(m->ticks - now) > HZ)
			break;
		microdelay(10);
	}
	if((i & IntCmddone) == 0 || (i & IntErr)){
		print("sdjh7110: cmd %ux arg %#ux intr %#ux status %#ux\n",
			cmd->index, arg, i, rd32(c, Status));
		c->datapending = 0;
		c->nerr++;
		sdhreset(c);
		error(Eio);
	}
	wr32(c, Rintsts, i & ~(IntRxdr|IntTxdr|IntDataover));

	switch(cmd->resp){
	case 0:
		resp[0] = 0;
		break;
	case 2:
		resp[0] = rd32(c, Resp0);
		resp[1] = rd32(c, Resp1);
		resp[2] = rd32(c, Resp2);
		resp[3] = rd32(c, Resp3);
		break;
	default:
		resp[0] = rd32(c, Resp0);
		break;
	}

	if(cmd->busy){
		now = m->ticks;
		while(rd32(c, Status) & StatusBusy){
			if((long)(m->ticks - now) > 5*HZ)
				break;
			microdelay(100);
		}
	}
	return 0;
}

/*
 * Build a descriptor list for buf, which is physically contiguous:
 * kernel memory is identity mapped, and sdmmc's bounce buffers come
 * from mallocalign.  Each descriptor covers up to two 4K buffers,
 * because the size fields are 13 bits.  The list is not chained; the
 * controller walks it in order and stops at the last descriptor.
 */
static void
sdhdesc(Ctlr *c, uchar *buf, int len)
{
	int n, sz;
	uintptr pa;
	u32int f;
	Desc *d;

	n = (len + Dmamax-1) / Dmamax;
	sz = n * sizeof(Desc);
	if(sz > c->desclen){
		if(c->desc != nil)
			free(c->desc);
		c->desc = mallocalign(sz, BY2PG, 0, 0);
		c->desclen = 0;
		if(c->desc == nil)
			error(Enomem);
		c->desclen = sz;
	}
	pa = PADDR(buf);
	f = DscOwn | DscFirst | DscNoint;
	for(d = c->desc; len > 0; d++){
		if(n-- == 1)
			f = (f & ~DscNoint) | DscLast;
		d->ctl = f;
		f &= ~DscFirst;
		d->buf1 = (u32int)pa;
		if(len <= Dmamax/2){
			d->buf2 = 0;
			d->len = len;
		}else{
			d->buf2 = (u32int)(pa + Dmamax/2);
			d->len = (Dmamax/2) |
				((len <= Dmamax? len - Dmamax/2: Dmamax/2) << 13);
		}
		pa += Dmamax;
		len -= Dmamax;
	}
	cachedwbse(c->desc, sz);
}

static void
sdhiosetup(SDio *io, int write, void *buf, int bsize, int bcount)
{
	Ctlr *c;
	int len;

	c = io->aux;
	len = bsize * bcount;
	wr32(c, Intmask, 0);
	sdhfifoabort(c);
	sdhdesc(c, buf, len);
	if(write)
		cachedwbse(buf, len);
	wr32(c, Idsts, ~0);
	wr32(c, Idinten, (write? IdTxdma: IdRxdma) | IdNis | IdAis);
	wr32(c, Dbaddr, (u32int)PADDR(c->desc));
	wr32(c, Ctrl, rd32(c, Ctrl) | CtrlDmaen | CtrlUseidmac);
	wr32(c, Bmod, BmodFixedburst | BmodIdmac);
	wr32(c, Blksiz, bsize);
	wr32(c, Bytcnt, len);
}

/*
 * Data moves by IDMAC.  Wait for the controller to finish the card
 * side of the transfer (DATAOVER), then for the DMA to drain the last
 * bytes to or from memory.  A CRC error after DATAOVER is the extra
 * block a multi-block read streams before CMD12, not part of what we
 * asked for; the PIO path tolerated it in the same place.
 */
static void
sdhio(SDio *io, int write, uchar *buf, int len)
{
	Ctlr *c;
	u32int id, intr;
	ulong now;

	c = io->aux;
	now = m->ticks;
	for(;;){
		intr = rd32(c, Rintsts);
		id = rd32(c, Idsts);
		if(intr & IntDataover)
			break;
		if(intr & (IntErr & ~IntDcrc))
			goto ioerr;
		if(id & (IdFbe|IdDu))
			goto ioerr;
		if((long)(m->ticks - now) > 5*HZ)
			goto timeout;
		microdelay(10);
	}
	for(;;){
		id = rd32(c, Idsts);
		if(id & (IdTxdma|IdRxdma))
			break;
		if(id & (IdFbe|IdDu))
			goto ioerr;
		if((long)(m->ticks - now) > 5*HZ)
			goto timeout;
		microdelay(10);
	}
	intr = rd32(c, Rintsts);
	id = rd32(c, Idsts);
	wr32(c, Idinten, 0);
	wr32(c, Idsts, ~0);
	if(intr & (IntErr & ~IntDcrc))
		goto ioerr;
	if(intr & IntDcrc)
		sdhfifoabort(c);	/* drop the trailing block */
	else
		wr32(c, Rintsts, Allintclr);
	c->datapending = 0;
	if(!write)
		cachedinvse(buf, len);
	return;

ioerr:
	print("sdjh7110: %s dma error idsts %#ux intr %#ux status %#ux\n",
		write? "write": "read", id, intr, rd32(c, Status));
	c->datapending = 0;
	c->nerr++;
	sdhreset(c);
	error(Eio);

timeout:
	print("sdjh7110: %s dma timeout idsts %#ux intr %#ux status %#ux\n",
		write? "write": "read", rd32(c, Idsts), rd32(c, Rintsts),
		rd32(c, Status));
	c->datapending = 0;
	sdhreset(c);
	error(Eio);
}

static void
sdhbus(SDio *io, int width, int speed)
{
	Ctlr *c;

	c = io->aux;
	/*
	 * A zero width means only the speed is changing; keep the bus
	 * width we last programmed.  sdmmc does this when it switches
	 * a card into high speed after setting the width.
	 */
	if(width != 0){
		c->width = width;
		switch(width){
		case 1:
			wr32(c, Ctype, Ctype1bit);
			break;
		case 4:
			wr32(c, Ctype, Ctype4bit);
			break;
		case 8:
			wr32(c, Ctype, Ctype8bit);
			break;
		}
	}
	if(speed)
		sdhclk(c, speed);
}

static char*
sdhrctl(SDio *io, char *p, char *e)
{
	Ctlr *c;

	c = io->aux;
	return seprint(p, e, "\nerrors %d speed %lud width %d",
		c->nerr, c->speed, c->width);
}

static SDio iosd = {
	.name	= "sd",
	.init	= sdhinit,
	.enable	= sdhenable,
	.inquiry = sdhinquiry,
	.cmd	= sdhcmd,
	.iosetup = sdhiosetup,
	.io	= sdhio,
	.bus	= sdhbus,
	.aux	= &sdctlr,
	.rctl	= sdhrctl,
};

void
sdjh7110link(void)
{
	if(!dtbsocmatch("starfive,jh7110"))
		return;
	addmmcio(&iosd);
}
