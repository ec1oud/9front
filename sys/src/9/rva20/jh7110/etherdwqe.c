/*
 * StarFive JH7110 GMAC (VisionFive 2): a Synopsys DesignWare
 * GMAC 5.20.  The SoC's RAM and DMA are cache-coherent, so the
 * descriptor rings and packet buffers live in ordinary cached
 * memory.  U-boot has already set up the clocks, pins, PHY and
 * RGMII delays; this driver only resets and programs the MAC and
 * its DMA engine.
 *
 * The register and descriptor layout follows the in-tree K3
 * etherdwqe driver, which drives the same DWMAC core.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../port/netif.h"
#include "../port/etherif.h"

#define Rbsz	ROUNDUP(sizeof(Etherpkt)+16, 64)

enum {
	Nrxd		= 512,	/* this IP's ring-length field tops out here */
	Ntxd		= 512,
	Txirqevery	= 64,
	Rxirqevery	= 16,
	Ndwqe		= 2,
};

static int debug;
#define dprint		if(debug) print

extern void	vf2gmacclk(void);
extern int	vf2gmacrmii;

/* GMAC registers */
enum {
	GmacConfig		= 0x0000/4,
	GmacConfigArpen		= (1U << 31),
	GmacConfigIpc		= (1U << 27),
	GmacConfigCst		= (1U << 21),	/* strip CRC for typed pkts */
	GmacConfigAcs		= (1U << 20),	/* strip pad/FCS */
	GmacConfigBe		= (1U << 18),	/* back-off enable */
	GmacConfigJd		= (1U << 17),	/* jabber disable */
	GmacConfigJe		= (1U << 16),	/* jumbo enable */
	GmacConfigPs		= (1U << 15),	/* port select: 1=10/100 MII */
	GmacConfigFes		= (1U << 14),	/* speed: with PS, 100 vs 10 */
	GmacConfigDm		= (1U << 13),	/* full duplex */
	GmacConfigDcrs		= (1U << 9),
	GmacConfigTe		= (1U << 1),	/* transmitter enable */
	GmacConfigRe		= (1U << 0),	/* receiver enable */

	GmacRxqCtrl0		= 0x00a0/4,
	GmacRxqCtrl0Q0Dcb	= (1U << 1),

	GmacPacketFilter	= 0x0008/4,
	GmacPfPr		= (1U << 0),	/* promiscuous */
	GmacPfPm		= (1U << 4),	/* pass all multicast */
	GmacPfHpf		= (1U << 10),	/* hash or perfect filter */
	GmacPfRa		= (1U << 31),	/* receive all */

	GmacIntStatus		= 0x00b0/4,
	GmacIntEn		= 0x00b4/4,

	GmacPhyif		= 0x00f8/4,
	GmacPhyifLud		= (1U << 1),	/* link up */
	GmacPhyifTc		= (1U << 0),	/* transmit config to PHY */

	GmacHwFeature0		= 0x011c/4,
	GmacHwFeature1		= 0x0120/4,

	GmacAddr0Hi		= 0x0300/4,
	GmacAddr0Lo		= 0x0304/4,
};

/* DMA (global) registers */
enum {
	DmaBusMode		= 0x1000/4,
	DmaBusModeSwr		= (1U << 0),

	DmaSysBusMode		= 0x1004/4,
	DmaSysBusMb		= (1U << 14),
	DmaSysBusEame		= (1U << 11),	/* 64-bit descriptors */
	DmaSysBusFb		= (1U << 0),	/* fixed burst */
};

/* DMA per-channel registers (channel 0 only) */
enum {
	DmaChanBase		= 0x1100/4,

	DmaPbl			= 16,		/* burst length, matches the DTB */
	DmaChanControl		= 0x00/4,

	DmaChanTxControl	= 0x04/4,
	DmaControlSt		= (1U << 0),

	DmaChanRxControl	= 0x08/4,
	DmaControlSr		= (1U << 0),
	DmaRbszShift		= 1,
	DmaRbszMask		= 0x7ffe,

	DmaChanTxBaseHi		= 0x10/4,
	DmaChanTxBase		= 0x14/4,
	DmaChanRxBaseHi		= 0x18/4,
	DmaChanRxBase		= 0x1c/4,
	DmaChanTxEnd		= 0x20/4,
	DmaChanRxEnd		= 0x28/4,
	DmaChanTxLen		= 0x2c/4,
	DmaChanRxLen		= 0x30/4,

	DmaChanIntrEna		= 0x34/4,
	DmaIntrNie		= (1U << 16),
	DmaIntrAie		= (1U << 15),
	DmaIntrFbe		= (1U << 12),
	DmaIntrRbu		= (1U << 7),
	DmaIntrRie		= (1U << 6),
	DmaIntrTie		= (1U << 0),

	DmaChanStatus		= 0x60/4,	/* W1C */
	DmaStatusNis		= (1U << 15),
	DmaStatusAis		= (1U << 14),
	DmaStatusFbe		= (1U << 12),
	DmaStatusRbu		= (1U << 7),
	DmaStatusRi		= (1U << 6),
	DmaStatusTi		= (1U << 0),
};

/* MTL (queue) registers */
enum {
	MtlChanBase		= 0x0d00/4,
	MtlTxOpMode		= 0x00/4,
	MtlOpTxqEn		= (1U << 3),
	MtlOpTsf		= (1U << 1),	/* store-and-forward */
	MtlOpTqsMask		= 0x01ff0000,	/* bits [24:16] */

	MtlRxOpMode		= 0x30/4,
	MtlOpRsf		= (1U << 5),
	MtlOpRqsMask		= 0x3ff00000,	/* bits [29:20] */

	GmacHwTxFifoSize	= 0x000007c0,	/* HW_FEATURE1 bits [10:6] */
	GmacHwRxFifoSize	= 0x0000001f,	/* HW_FEATURE1 bits [4:0] */
};

/* MMC counters, at 0x0700; the offsets are relative to it */
enum {
	MmcBase			= 0x0700/4,

	MmcTxOctets		= 0x14/4,
	MmcTxFrames		= 0x18/4,
	MmcTxUnderflow		= 0x48/4,
	MmcTxCarrier		= 0x60/4,

	MmcRxFrames		= 0x80/4,
	MmcRxOctets		= 0x84/4,
	MmcRxCrc		= 0x94/4,
	MmcRxAlign		= 0x98/4,
	MmcRxRun		= 0x9c/4,
	MmcRxLength		= 0xc8/4,
	MmcRxFifoOverflow	= 0xd4/4,
	MmcRxWatchdog		= 0xdc/4,
	MmcRxError		= 0xe0/4,
};

/* Descriptor bits; four u32int words per descriptor. */
enum {
	Tdes2Buf1SizeMask	= 0x3fff,	/* [13:0] */
	Tdes2Ioc		= (1U << 31),

	Tdes3PktSizeMask	= 0x7fff,	/* [14:0] */
	Tdes3Ld			= (1U << 28),
	Tdes3Fd			= (1U << 29),
	Tdes3Own		= (1U << 31),

	Rdes3Buf1v		= (1U << 24),
	Rdes3Ioc		= (1U << 30),
	Rdes3Own		= (1U << 31),

	Rdes3PktSizeMask	= 0x7fff,	/* [14:0] */
	Rdes3Es			= (1U << 15),
	Rdes3Ld			= (1U << 28),
	Rdes3Ctxt		= (1U << 30),
};

/* MDIO (DWMAC4/5) */
enum {
	Mdioaddr	= 0x0200/4,
	Mdiodata	= 0x0204/4,

	Mdiobusy	= 1U << 0,
	Mdioread	= 3U << 2,	/* GOC: clause 22 read */
	Mdiowrite	= 1U << 2,	/* GOC: clause 22 write */
	Mdiocsr		= 4U << 8,	/* 150-250MHz: MDC = csr/102 */
};

typedef struct Ctlr Ctlr;
struct Ctlr {
	u32int	*regs;
	u32int	*rxr, *txr;
	Block	**rxs, **txs;
	int	rxprodi, rxconsi, txi, txcons;
	int	attach;
	int	dmarunning;
	int	rmii;		/* 100M RMII, else 1000M RGMII */
	int	speed;
	int	promisc;
	int	allmulti;
	int	irq;
	Lock	txlock;
	Lock	rxlock;
	u32int	irqseen;
	u32int	irqs;
	u32int	rxframes;
	u32int	txdone;
	int	statstick;
};

/* a register read may only be used to drain a posted write */
static u32int
rd32(u32int *base, uintptr reg)
{
	coherence();
	return base[reg];
}

/* a register write has to be ordered against what follows it */
static void
wreg(u32int *base, uintptr reg, u32int v)
{
	base[reg] = v;
	coherence();
}

/*
 * The JH7110 GMAC DMA is coherent, so these are only store ordering.
 * cached*se is a no-op beyond coherence() on rva20 harts.
 */
static void
dwqecacheflush(void *va, int len)
{
	cachedwbinvse(va, len);
}

static void
dwqecacheinval(void *va, int len)
{
	cachedinvse(va, len);
}

/*
 * Real address filtering: unicast perfect-match against GMAC_ADDR0,
 * broadcast and all multicast.
 */
static void
dwqesetfilter(Ctlr *c, int promisc, int allmulti)
{
	u32int v;

	v = GmacPfHpf;
	if(promisc)
		v |= GmacPfPr;
	if(allmulti)
		v |= GmacPfPm;
	wreg(c->regs, GmacPacketFilter, v);
	c->promisc = promisc;
	c->allmulti = allmulti;
}

/*
 * Read or write a clause 22 PHY register through the DWMAC's MDIO
 * master.  The address register holds the PHY in [25:21], the register
 * in [20:16] and the MDC clock range in [11:8]; bit 0 is busy and bit 1
 * selects a write.
 */
static int
mdio(Ctlr *c, int phy, int reg, int write, u32int *val)
{
	u32int a;
	int i;

	for(i = 0; i < 1000; i++){
		if((rd32(c->regs, Mdioaddr) & Mdiobusy) == 0)
			break;
		microdelay(10);
	}
	if(i == 1000)
		return -1;
	if(write)
		wreg(c->regs, Mdiodata, *val & 0xffff);
	a = (phy & 0x1f) << 21 | (reg & 0x1f) << 16
		| Mdiocsr | (write ? Mdiowrite : Mdioread) | Mdiobusy;
	wreg(c->regs, Mdioaddr, a);
	microdelay(10);
	for(i = 0; i < 1000; i++){
		if((rd32(c->regs, Mdioaddr) & Mdiobusy) == 0)
			break;
		microdelay(10);
	}
	if(i == 1000)
		return -1;
	if(!write && val != nil)
		*val = rd32(c->regs, Mdiodata) & 0xffff;
	return 0;
}

/*
 * Access a Motorcomm extended register: write the register number to
 * the page-select register (0x1e), then read or write the page-data
 * register (0x1f).
 */
static int
phyext(Ctlr *c, int phy, int reg, int write, u32int *val)
{
	u32int r;

	r = reg;
	if(mdio(c, phy, 0x1e, 1, &r) < 0)
		return -1;
	return mdio(c, phy, 0x1f, write, val);
}

/*
 * YT8531 RGMII internal delays.  The DT asks for 1900ps rx and 1350ps
 * tx; the driver's table has no 1900 step and uses the 1950ps default
 * for rx, so only tx changes from the 1950ps power-on default.  The
 * rx delay enable in 0xa001 must stay off when the delay is in 0xa003.
 */
static void
yt8531rgmii(Ctlr *c, int phy)
{
	u32int v;

	if(phyext(c, phy, 0xa001, 0, &v) == 0){
		v &= ~(1U << 8);	/* no separate 1.9ns rxc delay */
		phyext(c, phy, 0xa001, 1, &v);
	}
	if(phyext(c, phy, 0xa003, 0, &v) == 0){
		v &= ~((0xfU << 10) | 0xfU);
		v |= 13U << 10;		/* rx 1950ps */
		v |= 9U;			/* tx 1350ps */
		phyext(c, phy, 0xa003, 1, &v);
		if(phyext(c, phy, 0xa003, 0, &v) == 0)
			print("dwqe: rgmii delays %#04ux (rx 1950ps tx 1350ps)\n", v);
	}
}

/* MAC config speed bits: RMII is 100M, RGMII is 1000M */
static u32int
gmaccfg(Ctlr *c)
{
	u32int v;

	v = GmacConfigDm;
	if(c->rmii)
		v |= GmacConfigPs | GmacConfigFes;
	return v;
}

static void	ethrx(Ether*);
static void	ethtx(Ether*);
static void	ethproc(void*);

/* RX ring -------------------------------------------------------------- */

static int
replenish(Ctlr *c)
{
	Block *bp;
	u32int *r;
	uintptr pa;
	int i;

	ilock(&c->rxlock);

	/*
	 * Leave one slot empty: the RX tail pointer has no separate
	 * "full" indication.
	 */
	while(c->rxs[c->rxprodi] == nil
	    && ((c->rxprodi + 1) & (Nrxd - 1)) != c->rxconsi){
		i = c->rxprodi;
		bp = iallocb(Rbsz);
		if(bp == nil){
			iprint("dwqe: replenish: out of memory (prod=%d cons=%d)\n",
				c->rxprodi, c->rxconsi);
			iunlock(&c->rxlock);
			return -1;
		}
		c->rxs[i] = bp;
		r = &c->rxr[4 * i];
		pa = PADDR(bp->rp);
		r[0] = (u32int)pa;
		r[1] = (u32int)(pa >> 32);
		r[2] = 0;
		coherence();
		r[3] = Rdes3Own | Rdes3Buf1v;
		if((i & (Rxirqevery - 1)) == 0)
			r[3] |= Rdes3Ioc;
		coherence();
		dwqecacheinval(bp->rp, Rbsz);
		c->rxprodi = (c->rxprodi + 1) & (Nrxd - 1);
	}
	/* harmless before DMA is running */
	wreg(c->regs, DmaChanBase + DmaChanRxEnd,
		PADDR(c->rxr) + 16 * c->rxprodi);
	iunlock(&c->rxlock);
	return 0;
}

static void
ethrx(Ether *edev)
{
	Ctlr *c;
	u32int *r, s;
	Block *bp;
	int len;

	c = edev->ctlr;
	for(;;){
		ilock(&c->rxlock);
		r = &c->rxr[4 * c->rxconsi];
		if(r[3] & Rdes3Own){
			iunlock(&c->rxlock);
			break;
		}
		if(r[3] & Rdes3Ctxt){
			c->rxconsi = (c->rxconsi + 1) & (Nrxd - 1);
			iunlock(&c->rxlock);
			continue;
		}
		s = r[3];
		len = s & Rdes3PktSizeMask;
		bp = c->rxs[c->rxconsi];
		c->rxs[c->rxconsi] = nil;
		c->rxconsi = (c->rxconsi + 1) & (Nrxd - 1);
		iunlock(&c->rxlock);

		if(bp != nil && len > 0)
			dwqecacheinval(bp->rp, len);

		if(len < 4 || (s & Rdes3Es) || !(s & Rdes3Ld)){
			dprint("dwqe: RX error slot=%d rdes3=0x%08ux len=%d\n",
				c->rxconsi, s, len);
			if(bp != nil)
				freeb(bp);
		} else {
			bp->wp = bp->rp + len;
			etheriq(edev, bp);
			c->rxframes++;
		}
		replenish(c);
	}
}

static char*
ethifstat(void *arg, char *p, char *e)
{
	Ether *edev = arg;
	Ctlr *c = edev->ctlr;
	int i, ntx, nrx;

	if(p >= e)
		return p;
	ntx = 0;
	for(i = 0; i < Ntxd; i++)
		if(c->txs[i] != nil)
			ntx++;
	nrx = 0;
	for(i = 0; i < Nrxd; i++)
		if(c->rxs[i] != nil)
			nrx++;
	p = seprint(p, e, "tx: prod %d cons %d inflight %d done %ud\n",
		c->txi, c->txcons, ntx, c->txdone);
	p = seprint(p, e, "rx: prod %d cons %d bufs %d frames %ud\n",
		c->rxprodi, c->rxconsi, nrx, c->rxframes);
	p = seprint(p, e, "irq bits seen %#ux irqs %ud status %#ux intren %#ux\n",
		c->irqseen, c->irqs,
		rd32(c->regs, DmaChanBase + DmaChanStatus),
		rd32(c->regs, DmaChanBase + DmaChanIntrEna));
	p = seprint(p, e, "gmac config %#ux\n", rd32(c->regs, GmacConfig));
	p = seprint(p, e, "mmc rx frames %ud octets %ud crc %ud align %ud run %ud\n",
		rd32(c->regs, MmcBase + MmcRxFrames),
		rd32(c->regs, MmcBase + MmcRxOctets),
		rd32(c->regs, MmcBase + MmcRxCrc),
		rd32(c->regs, MmcBase + MmcRxAlign),
		rd32(c->regs, MmcBase + MmcRxRun));
	p = seprint(p, e, "mmc rx len %ud fifo %ud wdog %ud err %ud\n",
		rd32(c->regs, MmcBase + MmcRxLength),
		rd32(c->regs, MmcBase + MmcRxFifoOverflow),
		rd32(c->regs, MmcBase + MmcRxWatchdog),
		rd32(c->regs, MmcBase + MmcRxError));
	p = seprint(p, e, "mmc tx frames %ud octets %ud under %ud carrier %ud\n",
		rd32(c->regs, MmcBase + MmcTxFrames),
		rd32(c->regs, MmcBase + MmcTxOctets),
		rd32(c->regs, MmcBase + MmcTxUnderflow),
		rd32(c->regs, MmcBase + MmcTxCarrier));
	p = seprint(p, e, "filter %#ux promisc=%d allmulti=%d\n",
		rd32(c->regs, GmacPacketFilter), c->promisc, c->allmulti);
	return p;
}

/* TX ring -------------------------------------------------------------- */

static void
ethtx(Ether *edev)
{
	Ctlr *c;
	u32int *r;
	Block *bp;
	uintptr pa;

	c = edev->ctlr;
	ilock(&c->txlock);
	while(c->txs[c->txcons] != nil){
		r = &c->txr[4 * c->txcons];
		if(r[3] & Tdes3Own)
			break;
		freeb(c->txs[c->txcons]);
		c->txs[c->txcons] = nil;
		c->txdone++;
		c->txcons = (c->txcons + 1) & (Ntxd - 1);
	}
	for(;;){
		r = &c->txr[4 * c->txi];
		if(r[3] & Tdes3Own){
			dprint("dwqe: TX ring full (txi=%d)\n", c->txi);
			break;
		}
		if(c->txs[c->txi] != nil){
			freeb(c->txs[c->txi]);
			c->txs[c->txi] = nil;
		}
		bp = qget(edev->oq);
		if(bp == nil)
			break;
		c->txs[c->txi] = bp;
		pa = PADDR(bp->rp);
		dwqecacheflush(bp->rp, BLEN(bp));

		r[0] = (u32int)pa;
		r[1] = (u32int)(pa >> 32);
		r[2] = BLEN(bp) & Tdes2Buf1SizeMask;
		if((c->txi & (Txirqevery - 1)) == 0)
			r[2] |= Tdes2Ioc;
		coherence();
		r[3] = Tdes3Fd | Tdes3Ld
			| (BLEN(bp) & Tdes3PktSizeMask) | Tdes3Own;
		coherence();

		c->txi = (c->txi + 1) & (Ntxd - 1);
		if(c->dmarunning)
			wreg(c->regs, DmaChanBase + DmaChanTxEnd,
				PADDR(c->txr) + 16 * c->txi);
	}
	iunlock(&c->txlock);
}

/* IRQ / polling ------------------------------------------------------------ */

static void
ethirq(Ureg *u, void *arg)
{
	Ether *edev;
	Ctlr *c;
	u32int fl, en;

	edev = arg;
	c = edev->ctlr;

	if(u != nil)
		c->irqs++;

	en = rd32(c->regs, DmaChanBase + DmaChanIntrEna);
	if(en != 0){
		wreg(c->regs, DmaChanBase + DmaChanIntrEna, 0);
		rd32(c->regs, DmaChanBase + DmaChanIntrEna);
	}

	fl = rd32(c->regs, DmaChanBase + DmaChanStatus);
	if(fl != 0){
		wreg(c->regs, DmaChanBase + DmaChanStatus, fl);
		if(fl & DmaStatusRbu){
			iprint("dwqe: %s RX buffer unavailable (status=%#08ux prod=%d cons=%d)\n",
				edev->name, fl, c->rxprodi, c->rxconsi);
			replenish(c);
		}
		if(fl & DmaStatusFbe)
			iprint("dwqe: %s fatal bus error (status=%#08ux)\n", edev->name, fl);
	}

	ethrx(edev);
	ethtx(edev);

	if(en != 0){
		coherence();
		wreg(c->regs, DmaChanBase + DmaChanIntrEna, en);
	}
}

static Ether *dwqeether[Ndwqe];
static Ctlr dwqectlr[Ndwqe];
static int dwqeclockregistered;

static void
etherserve(Ether *edev)
{
	Ctlr *c;
	u32int fl;

	c = edev->ctlr;
	fl = rd32(c->regs, DmaChanBase + DmaChanStatus);
	c->irqseen |= fl;
	ethirq(nil, edev);
}

static void
etherclock(void)
{
	int i;

	for(i = 0; i < Ndwqe; i++)
		if(dwqeether[i] != nil)
			etherserve(dwqeether[i]);
}

static void
ethattach(Ether *edev)
{
	Ctlr *c;

	c = edev->ctlr;
	if(c->attach)
		return;
	c->attach = 1;
	kproc("dwqeproc", ethproc, edev);
}

/* /net/etherN/clone handler ------------------------------------------------ */

enum { CMdebug, CMpromiscuous, CMallmulti };
static Cmdtab dwqectlmsg[] = {
	CMdebug,	"debug",	2,
	CMpromiscuous,	"promisc",	2,
	CMallmulti,	"allmulti",	2,
};

static long
dwqectl(Ether *edev, void *buf, long n)
{
	Ctlr *c;
	Cmdbuf *cb;
	Cmdtab *ct;

	c = edev->ctlr;
	cb = parsecmd(buf, n);
	if(waserror()){
		free(cb);
		nexterror();
	}
	ct = lookupcmd(cb, dwqectlmsg, nelem(dwqectlmsg));
	switch(ct->index){
	case CMpromiscuous:
		dwqesetfilter(c, atoi(cb->f[1]) != 0, c->allmulti);
		break;
	case CMallmulti:
		dwqesetfilter(c, c->promisc, atoi(cb->f[1]) != 0);
		break;
	case CMdebug:
		debug = atoi(cb->f[1]);
		break;
	}
	free(cb);
	poperror();
	return n;
}

/* Core bring-up ------------------------------------------------------------ */

static int
ethinit(Ether *edev)
{
	Ctlr *c;
	u32int feat1, txfifo, rxfifo;
	uvlong txpa, rxpa, txend, rxend;
	int timeout;

	c = edev->ctlr;

	/*
	 * U-boot programmed the MAC address.  Capture it before the DMA
	 * reset, which clears the address registers.
	 */
	{
		static uchar zero[Eaddrlen];

		if(memcmp(edev->ea, zero, Eaddrlen) == 0){
			u32int hi, lo;

			lo = rd32(c->regs, GmacAddr0Lo);
			hi = rd32(c->regs, GmacAddr0Hi);
			edev->ea[0] = lo & 0xff;
			edev->ea[1] = (lo >> 8) & 0xff;
			edev->ea[2] = (lo >> 16) & 0xff;
			edev->ea[3] = (lo >> 24) & 0xff;
			edev->ea[4] = hi & 0xff;
			edev->ea[5] = (hi >> 8) & 0xff;
			print("dwqe: MAC from hardware %02X:%02X:%02X:%02X:%02X:%02X\n",
				edev->ea[0], edev->ea[1], edev->ea[2],
				edev->ea[3], edev->ea[4], edev->ea[5]);
		}
	}

	/* stop everything */
	wreg(c->regs, GmacIntEn, 0);
	wreg(c->regs, GmacConfig, 0);
	wreg(c->regs, DmaChanBase + DmaChanTxControl, 0);
	wreg(c->regs, DmaChanBase + DmaChanRxControl, 0);

	/* DMA software reset */
	wreg(c->regs, DmaBusMode, rd32(c->regs, DmaBusMode) | DmaBusModeSwr);
	for(timeout = 0; timeout < 1000; timeout++){
		if((rd32(c->regs, DmaBusMode) & DmaBusModeSwr) == 0)
			break;
		microdelay(1000);
	}
	if(timeout == 1000){
		print("dwqe: ERROR DMA reset timed out: busmode %#ux, "
			"config %#ux, hwfeat1 %#ux\n",
			rd32(c->regs, DmaBusMode), rd32(c->regs, GmacConfig),
			rd32(c->regs, GmacHwFeature1));
		return -1;
	}

	wreg(c->regs, DmaSysBusMode, DmaSysBusMb | DmaSysBusFb | DmaSysBusEame);

	/* MTL: store-and-forward, size FIFOs from HW_FEATURE1 */
	feat1 = rd32(c->regs, GmacHwFeature1);
	txfifo = 128 << ((feat1 & GmacHwTxFifoSize) >> 6);
	rxfifo = 128 << (feat1 & GmacHwRxFifoSize);
	print("dwqe: HW_FEATURE1=%#08ux txfifo=%ud rxfifo=%ud bytes\n",
		feat1, txfifo, rxfifo);
	wreg(c->regs, MtlChanBase + MtlTxOpMode,
		MtlOpTsf | MtlOpTxqEn
		| (((txfifo / 256 - 1) << 16) & MtlOpTqsMask));
	wreg(c->regs, MtlChanBase + MtlRxOpMode,
		MtlOpRsf | (((rxfifo / 256 - 1) << 20) & MtlOpRqsMask));

	/* MAC address */
	wreg(c->regs, GmacAddr0Hi,
		(1U << 31) | edev->ea[5] << 8 | edev->ea[4]);
	wreg(c->regs, GmacAddr0Lo,
		edev->ea[3] << 24 | edev->ea[2] << 16
		| edev->ea[1] << 8 | edev->ea[0]);
	print("dwqe: MAC %02X:%02X:%02X:%02X:%02X:%02X programmed\n",
		edev->ea[0], edev->ea[1], edev->ea[2],
		edev->ea[3], edev->ea[4], edev->ea[5]);

	wreg(c->regs, GmacRxqCtrl0, GmacRxqCtrl0Q0Dcb);
	dwqesetfilter(c, 1, 1);

	/* speed/duplex from the clock mux; U-boot left the PHY up */
	wreg(c->regs, GmacConfig,
		GmacConfigJd | GmacConfigBe | GmacConfigDcrs
		| GmacConfigAcs | GmacConfigCst | gmaccfg(c));
	wreg(c->regs, GmacPhyif, GmacPhyifLud | GmacPhyifTc);

	/* descriptor rings, cache-line aligned */
	c->rxr = mallocalign(4 * Nrxd * sizeof(u32int), 64, 0, 0);
	c->txr = mallocalign(4 * Ntxd * sizeof(u32int), 64, 0, 0);
	if(c->rxr == nil || c->txr == nil){
		print("dwqe: ERROR ring alloc failed\n");
		return -1;
	}
	memset(c->rxr, 0, 4 * Nrxd * sizeof(u32int));
	memset(c->txr, 0, 4 * Ntxd * sizeof(u32int));
	coherence();

	c->rxs = mallocz(sizeof(Block*) * Nrxd, 1);
	c->txs = mallocz(sizeof(Block*) * Ntxd, 1);
	if(c->rxs == nil || c->txs == nil){
		print("dwqe: ERROR mallocz failed\n");
		return -1;
	}

	c->rxprodi = 0;
	c->rxconsi = 0;
	c->txi = 0;
	c->txcons = 0;

	txpa = PADDR(c->txr);
	rxpa = PADDR(c->rxr);
	txend = txpa + 4 * Ntxd * sizeof(u32int) - 1;
	rxend = rxpa + 4 * Nrxd * sizeof(u32int) - 1;

	/* the tail-pointer registers are 32-bit only */
	if((txpa >> 32) != (txend >> 32) || (rxpa >> 32) != (rxend >> 32)){
		print("dwqe: ERROR ring straddles a 4G boundary "
			"(tx=%#llux..%#llux rx=%#llux..%#llux)\n",
			txpa, txend, rxpa, rxend);
		return -1;
	}

	wreg(c->regs, DmaChanBase + DmaChanTxBaseHi, txpa >> 32);
	wreg(c->regs, DmaChanBase + DmaChanTxBase, (u32int)txpa);
	wreg(c->regs, DmaChanBase + DmaChanRxBaseHi, rxpa >> 32);
	wreg(c->regs, DmaChanBase + DmaChanRxBase, (u32int)rxpa);
	wreg(c->regs, DmaChanBase + DmaChanTxLen, Ntxd - 1);
	wreg(c->regs, DmaChanBase + DmaChanRxLen, Nrxd - 1);
	wreg(c->regs, DmaChanBase + DmaChanTxEnd, (u32int)txpa);

	replenish(c);

	wreg(c->regs, DmaChanBase + DmaChanStatus, ~0U);
	wreg(c->regs, DmaChanBase + DmaChanIntrEna, 0);
	wreg(c->regs, GmacIntEn, 0);
	return 0;
}

/*
 * The PHY is already up (U-boot negotiated the link).  Start the DMA
 * engine and assume the board's PHY speed and full duplex; link
 * changes are not tracked yet.
 */
static void
ethproc(void *ved)
{
	Ether *edev;
	Ctlr *c;
	u32int v;

	edev = ved;
	c = edev->ctlr;

	wreg(c->regs, GmacConfig,
		GmacConfigJd | GmacConfigBe | GmacConfigDcrs
		| GmacConfigAcs | GmacConfigCst | gmaccfg(c)
		| GmacConfigTe | GmacConfigRe);
	wreg(c->regs, DmaChanBase + DmaChanTxControl,
		(DmaPbl << 16) | DmaControlSt);
	v = (DmaPbl << 16)
		| ((Rbsz << DmaRbszShift) & DmaRbszMask);
	wreg(c->regs, DmaChanBase + DmaChanRxControl, v | DmaControlSr);
	c->dmarunning = 1;

	wreg(c->regs, DmaChanBase + DmaChanStatus, ~0U);
	wreg(c->regs, DmaChanBase + DmaChanIntrEna,
		DmaIntrNie | DmaIntrTie | DmaIntrRie
		| DmaIntrRbu | DmaIntrAie | DmaIntrFbe);

	ethersetspeed(edev, c->speed);
	ethersetlink(edev, 1);
	print("dwqe: %s link assumed up %dMbps FD\n",
		edev->name, c->speed);

	for(;;)
		tsleep(&up->sleep, return0, nil, 1000);
}

/* Plug-and-play -------------------------------------------------------- */

static int
etherpnp(Ether *edev)
{
	Ctlr *ct;
	Dtbether *de;
	uvlong base, size;
	int irq, i, k, n;
	static uchar zero[Eaddrlen];

	/* the DT has GMAC0 then GMAC1; etherN follows that order */
	if(edev->ctlrno < 0 || edev->ctlrno >= Ndwqe)
		return -1;
	ct = &dwqectlr[edev->ctlrno];
	if(ct->regs != nil)
		return -1;

	de = nil;
	n = dtbnether();
	for(i = k = 0; i < n; i++){
		Dtbether *d = dtbether(i);

		if(d == nil || !d->ok)
			continue;
		if(strncmp(d->compatible, "starfive,jh7110-", 16) != 0)
			continue;
		if(strstr(d->compatible, "eqos") == nil
		   && strstr(d->compatible, "dwmac") == nil)
			continue;
		if(k++ == edev->ctlrno){
			de = d;
			break;
		}
	}
	if(de == nil){
		dprint("dwqe: no JH7110 GMAC for ether%d\n", edev->ctlrno);
		return -1;
	}

	base = de->base;
	size = de->size ? de->size : 0x10000;
	irq = de->irq;

	vf2gmacclk();
	ct->rmii = base == 0x16040000UL && vf2gmacrmii;
	ct->speed = ct->rmii ? 100 : 1000;

	ct->regs = (u32int*)vmap(base, size);
	if(ct->regs == nil){
		print("dwqe: ERROR vmap(%#llux) failed\n", base);
		return -1;
	}
	ct->irq = irq;

	/*
	 * Both MACs have a Motorcomm YT8531 at MDIO address 0.  On GMAC0
	 * (RGMII) give it the board's tx delay; 0x11 reports the link that
	 * the PHY resolved, which the driver cannot otherwise know.
	 */
	{
		u32int hi, lo, ssr, id;

		if(mdio(ct, 0, 2, 0, &hi) == 0 && mdio(ct, 0, 3, 0, &lo) == 0){
			id = hi << 16 | lo;
			print("dwqe: %s phy id %#08ux\n", edev->name, id);
			if(!ct->rmii && id == 0x4f51e91b)
				yt8531rgmii(ct, 0);
		}
		if(mdio(ct, 0, 0x11, 0, &ssr) == 0)
			print("dwqe: %s ssr %#04ux\n", edev->name, ssr);
	}

	edev->ctlr = ct;
	edev->port = base;
	edev->irq = irq;
	edev->attach = ethattach;
	edev->transmit = ethtx;
	edev->ifstat = ethifstat;
	edev->arg = edev;
	edev->mbps = ct->speed;

	if(de->hasmac && memcmp(de->mac, zero, Eaddrlen) != 0)
		memmove(edev->ea, de->mac, Eaddrlen);

	if(ethinit(edev) < 0){
		ct->regs = nil;
		return -1;
	}

	dwqeether[edev->ctlrno] = edev;
	edev->ctl = dwqectl;

	if(irq > 0){
		intrenable(irq, ethirq, edev, BUSUNKNOWN, edev->name);
		print("dwqe: %s irq-driven on irq %d\n", edev->name, irq);
	}
	if(!dwqeclockregistered){
		addclock0link(etherclock, 1);
		dwqeclockregistered = 1;
	}
	return 0;
}

void
etherdwqelink(void)
{
	addethercard("dwqe", etherpnp);
}
