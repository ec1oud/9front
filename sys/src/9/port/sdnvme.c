#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../port/pci.h"
#include "ureg.h"
#include "../port/error.h"

#include "../port/sd.h"

typedef struct WS WS;
typedef struct CQ CQ;
typedef struct SQ SQ;
typedef struct Ctlr Ctlr;

struct WS
{
	u32int	cdw0;
	ushort	status;
	Rendez	*sleep;
	WS	**link;
	SQ	*queue;
	void	*prp;		/* PRP list for large transfers */
};

struct CQ
{
	u32int	head;
	u32int	mask;
	u32int	shift;
	u32int	*base;
	Ctlr	*ctlr;
};

struct SQ
{
	u32int	tail;
	u32int	mask;
	u32int	shift;
	u32int	*base;
	WS	**wait;
	Ctlr	*ctlr;
	Lock;
};

struct Ctlr
{
	QLock;

	Lock	intr;
	u32int	ints;
	u32int	irqc[2];

	Pcidev	*pci;
	u32int	*reg;

	u64int	cap;
	uchar	*ident;
	u32int	*nsid;
	int	nnsid;

	u32int	mps;		/* mps = 1<<mpsshift */
	u32int	mpsshift;
	u32int	maxxfer;	/* largest transfer in one command */
	u32int	dstrd;

	u32int	nsq;
	int	dead;		/* command timed out, controller stopped */

	CQ	cq[1+1];
	SQ	sq[1+MAXMACH];

	Ctlr	*next;
};

enum {
	Maxxfer		= 1<<20,	/* cap on one command's transfer */
	Nbatch		= 16,		/* commands submitted at once */
	Nwait		= 1000,		/* 10ms ticks before a command is abandoned */
};

/* controller registers */
enum {
	Cap0,
	Cap1,
	Ver,
	IntMs,
	IntMc,
	CCfg,

	CSts = 0x1C/4,
	Nssr,
	AQAttr,
	ASQBase0,
	ASQBase1,
	ACQBase0,
	ACQBase1,

	DBell = 0x1000/4,
};

/*
 * Fill one submission.  pa is the physical address of the first byte;
 * if pas is non-nil it holds the page addresses that follow, else the
 * buffer is assumed physically contiguous from pa.
 */
static u32int*
qfillp(SQ *sq, WS *ws, u32int opc, u32int nsid, u64int pa, u64int *pas, ulong len)
{
	u32int cid, *e, i, npages, off, first;
	u64int q, *pl;
	Ctlr *ctlr;

	ctlr = sq->ctlr;
	/*
	 * Use the queue slot as the command id.  The ZHITAI drive returns
	 * Invalid Field for a command id of 0xffff, which an unbounded
	 * counter reaches every 65536 commands.  The waiter lookup already
	 * masks the id with sq->mask, so the slot works just as well.
	 */
	cid = sq->tail++ & sq->mask;
	e = &sq->base[cid<<4];
	e[0] = opc | cid<<16;
	e[1] = nsid;
	e[2] = 0;
	e[3] = 0;
	e[4] = 0;
	e[5] = 0;
	if(len > 0){
		e[6] = pa;
		e[7] = pa>>32;
		off = pa & (ctlr->mps - 1);
		if(len <= ctlr->mps - off)
			q = 0;
		else if(len <= 2*ctlr->mps - off)
			q = pas != nil ? pas[0] : pa + (ctlr->mps - off);
		else {
			/*
			 * More than two pages: PRP2 must point at a
			 * PRP list.  One list page has mps/8 entries,
			 * enough for the largest transfer we allow.
			 */
			if(ws->prp == nil)
				panic("sdnvme: no prp list");
			first = ctlr->mps - off;
			npages = (len - first + ctlr->mps - 1) / ctlr->mps;
			if(npages > ctlr->mps/sizeof(u64int))
				panic("sdnvme: prp list overflow");
			pl = ws->prp;
			for(i = 0; i < npages; i++)
				pl[i] = pas != nil ? pas[i] :
					pa + first + i*ctlr->mps;
			dmaflush(1, pl, npages*sizeof(u64int));
			q = PCIWADDR(pl);
		}
	} else {
		e[6] = 0;
		e[7] = 0;
		q = 0;
	}
	e[8] = q;
	e[9] = q>>32;
	e[10] = 0;
	e[11] = 0;
	e[12] = 0;
	e[13] = 0;
	e[14] = 0;
	e[15] = 0;
	return e;
}

static u32int*
qfill(SQ *sq, WS *ws, u32int opc, u32int nsid, void *data, ulong len)
{
	if(len > 0)
		dmaflush(1, data, len);
	return qfillp(sq, ws, opc, nsid, len > 0 ? PCIWADDR(data) : 0,
		nil, len);
}

static u32int*
qcmd(WS *ws, Ctlr *ctlr, int adm, u32int opc, u32int nsid, void *data, ulong len)
{
	SQ *sq;

	if(!adm){
	Retry:
		splhi();
		sq = &ctlr->sq[1+(m->machno % ctlr->nsq)];
		lock(sq);
	} else {
		qlock(ctlr);
		sq = &ctlr->sq[0];
	}
	ws->sleep = &up->sleep;
	ws->queue = sq;
	ws->link = &sq->wait[sq->tail & sq->mask];
	while(*ws->link != nil){
		/* should be very rare */
		if(!adm){
			unlock(sq);
			spllo();
			sched();
			goto Retry;
		}
		sched();
	}
	*ws->link = ws;
	return qfill(sq, ws, opc, nsid, data, len);
}

static u32int*
qcmdv(WS *ws, Ctlr *ctlr, u32int opc, u32int nsid, u64int pa, u64int *pas, ulong len)
{
	SQ *sq;

Retry:
	splhi();
	sq = &ctlr->sq[1+(m->machno % ctlr->nsq)];
	lock(sq);
	ws->sleep = &up->sleep;
	ws->queue = sq;
	ws->link = &sq->wait[sq->tail & sq->mask];
	while(*ws->link != nil){
		unlock(sq);
		spllo();
		sched();
		goto Retry;
	}
	*ws->link = ws;
	return qfillp(sq, ws, opc, nsid, pa, pas, len);
}

static void
nvmeintr(Ureg *, void *arg)
{
	u32int phaseshift, *e;
	WS *ws, **wp;
	Ctlr *ctlr;
	SQ *sq;
	CQ *cq;

	ctlr = arg;
	if(ctlr->ints == 0)
		return;

	ilock(&ctlr->intr);
	ctlr->reg[IntMs] = ctlr->ints;
	for(cq = &ctlr->cq[nelem(ctlr->cq)-1]; cq >= ctlr->cq; cq--){
		if(cq->base == nil)
			continue;
		phaseshift = 16 - cq->shift;
		for(;;){
			e = &cq->base[(cq->head & cq->mask)<<2];
			dmaflush(0, e, 16);
			if(((e[3] ^ (cq->head << phaseshift)) & 0x10000) == 0)
				break;

			if(0) iprint("nvmeintr: cq%d [%.4ux] %.8ux %.8ux %.8ux %.8ux\n",
				(int)(cq - ctlr->cq), cq->head & cq->mask,
				e[0], e[1], e[2], e[3]);

			sq = &ctlr->sq[e[2] >> 16];
			/* DW3's low 16 bits are the command ID */
			wp = &sq->wait[e[3] & sq->mask];
			if((ws = *wp) != nil && ws->link == wp){
				Rendez *z = ws->sleep;
				ws->cdw0 = e[0];
				ws->status = e[3]>>17;
				coherence();
				*wp = nil;
				wakeup(z);
			}
			ctlr->reg[DBell + ((cq-ctlr->cq)*2+1 << ctlr->dstrd)] = ++cq->head & cq->mask;
		}
	}
	ctlr->reg[IntMc] = ctlr->ints;
	iunlock(&ctlr->intr);
}

static int
wdone(void *arg)
{
	WS *ws = arg;
	int done;

	done = *ws->link != ws;
	if(done)
		coherence();
	return done;
}

static void
qring(SQ *sq)
{
	Ctlr *ctlr = sq->ctlr;

	coherence();
	ctlr->reg[DBell + ((sq-ctlr->sq)*2+0 << ctlr->dstrd)] = sq->tail & sq->mask;
}

/*
 * A command that never completes means the controller or the translation
 * below it is wedged.  Stop it and wait for it to go not-ready so a late
 * completion cannot touch the waiter, which lives on the caller's stack.
 */
static void
nvmedead(Ctlr *ctlr)
{
	int i;

	ctlr->dead = 1;
	ilock(&ctlr->intr);
	ctlr->ints = 0;
	ctlr->reg[IntMs] = ~0;		/* mask every interrupt */
	ctlr->reg[CCfg] = 0;		/* abort outstanding commands */
	iunlock(&ctlr->intr);
	for(i = 0; i < 1000; i++){
		if((ctlr->reg[CSts] & 1) == 0)
			break;
		delay(1);
	}
}

static u32int
wwait(WS *ws)
{
	Ctlr *ctlr = ws->queue->ctlr;
	int i;

	if(ctlr->dead)
		return 0xffffffff;
	while(waserror())
		;
	for(i = 0; i < Nwait && !ctlr->dead; i++){
		if(wdone(ws))
			break;
		tsleep(ws->sleep, wdone, ws, 10);
		if(!wdone(ws))
			nvmeintr(nil, ctlr);
	}
	poperror();
	if(!wdone(ws)){
		nvmedead(ctlr);
		return 0xffffffff;
	}
	return ws->status;
}

static u32int
wcmd(WS *ws, u32int *e)
{
	SQ *sq = ws->queue;
	Ctlr *ctlr = sq->ctlr;

	if(e != nil)
		dmaflush(1, e, 64);
	qring(sq);
	if(sq > ctlr->sq) {
		assert(sq == &ctlr->sq[1+(m->machno % ctlr->nsq)]);
		unlock(sq);
		spllo();
	} else
		qunlock(sq->ctlr);
	return wwait(ws);
}

void
checkstatus(u32int status, char *info)
{
	if(status == 0)
		return;
	snprint(up->genbuf, sizeof(up->genbuf), "%s: status %ux", info, status);
	error(up->genbuf);
}

static void
nvmeerr(SDunit *u, int write, u32int nsid, uvlong lba, u32int nlb,
	ulong len, u64int pa, u32int dsm, u32int status, u32int cdw0)
{
	Ctlr *ctlr = u->dev->ctlr;

	print("nvme: %s nsid %ux lba %llux nlb %ux len %lud pa %#llux "
		"dsm %ux mps %ux secsize %lud status %ux cdw0 %ux\n",
		write ? "write" : "read", nsid, lba, nlb, len,
		(uvlong)pa, dsm, ctlr->mps, u->secsize, status, cdw0);
}

static long
nvmebio(SDunit *u, int lun, int write, void *a, long count, uvlong lba)
{
	u32int nsid, s, mx, n, *e, sts[Nbatch], bn[Nbatch];
	u64int pa;
	uvlong blba[Nbatch], endlba;
	int i, nb, nbatch;
	Ctlr *ctlr;
	SQ *sq;
	uchar *p, *bp[Nbatch];
	WS ws[Nbatch];

	USED(lun);

	ctlr = u->dev->ctlr;
	if(ctlr->dead)
		error(Eio);
	nsid = ctlr->nsid[u->subno];
	s = u->secsize;
	p = a;
	mx = ctlr->maxxfer / s;
	if(mx == 0)
		mx = 1;
	sq = &ctlr->sq[1+(m->machno % ctlr->nsq)];
	/*
	 * Leave one ring entry free: a full submission queue has the
	 * same doorbell value as an empty one.
	 */
	nbatch = Nbatch;
	if(nbatch > sq->mask)
		nbatch = sq->mask;
	if(nbatch == 0)
		nbatch = 1;
	endlba = lba + count;

	while(count > 0){
		nb = 0;
		if(waserror()){
			for(i = 0; i < nb; i++)
				if(ws[i].prp != nil)
					free(ws[i].prp);
			nexterror();
		}
		while(nb < nbatch && count > 0){
			n = count > mx ? mx : count;
			bp[nb] = p;
			bn[nb] = n;
			blba[nb] = lba;
			ws[nb].prp = nil;
			/*
			 * A transfer spanning more than two pages needs
			 * a PRP list.  Allocate one per command.
			 */
			pa = PCIWADDR(p);
			if(n*s > 2*ctlr->mps - (pa & (ctlr->mps - 1))){
				if((ws[nb].prp = mallocalign(ctlr->mps, ctlr->mps, 0, 0)) == nil)
					error(Enomem);
			}
			p += n*s;
			count -= n;
			lba += n;
			nb++;
		}

		/*
		 * Fill all the commands under the queue lock so another
		 * request cannot take their wait slots.  If the queue is
		 * full, let it drain and try again.
		 */
		for(;;){
			splhi();
			lock(sq);
			for(i = 0; i < nb; i++)
				if(sq->wait[(sq->tail + i) & sq->mask] != nil)
					break;
			if(i == nb)
				break;
			unlock(sq);
			spllo();
			sched();
		}
		poperror();
		for(i = 0; i < nb; i++){
			ws[i].sleep = &up->sleep;
			ws[i].queue = sq;
			ws[i].link = &sq->wait[sq->tail & sq->mask];
			*ws[i].link = &ws[i];
			e = qfill(sq, &ws[i], write ? 0x01 : 0x02, nsid, bp[i], bn[i]*s);
			e[10] = blba[i];
			e[11] = blba[i]>>32;
			e[12] = bn[i]-1;
			e[13] = (blba[i] + bn[i] < endlba)<<6;	/* sequential */
			e[14] = 0;
			e[15] = 0;
			dmaflush(1, e, 64);
		}
		qring(sq);
		unlock(sq);
		spllo();

		for(i = 0; i < nb; i++){
			sts[i] = wwait(&ws[i]);
			if(ws[i].prp != nil){
				free(ws[i].prp);
				ws[i].prp = nil;
			}
		}
		for(i = 0; i < nb; i++){
			if(sts[i] != 0)
				nvmeerr(u, write, nsid, blba[i], bn[i], bn[i]*s,
					PCIWADDR(bp[i]),
					(blba[i] + bn[i] < endlba)<<6,
					sts[i], ws[i].cdw0);
			checkstatus(sts[i], write ? "write" : "read");
		}
	}
	if(!write){
		dmaflush(0, a, p - (uchar*)a);
	}
	return p - (uchar*)a;
}

/*
 * As nvmebio, but the data is described by physical page addresses so
 * a user buffer can be used without a kernel bounce copy.  pa[0] is the
 * page containing the first byte; off is the byte's offset in it.
 */
static long
nvmebiov(SDunit *u, int lun, int write, uvlong *pa, int npa, int off,
	long count, uvlong lba)
{
	u32int nsid, s, mx, n, *e, st;
	uvlong abs, endlba, l, pa0;
	long done, left, len;
	int i, pi, fo, pages;
	Ctlr *ctlr;
	WS ws;

	USED(lun);
	ctlr = u->dev->ctlr;
	if(ctlr->dead || ctlr->mps != BY2PG)
		return -1;
	nsid = ctlr->nsid[u->subno];
	s = u->secsize;
	mx = ctlr->maxxfer / s;
	if(mx == 0)
		mx = 1;
	endlba = lba + count/s;

	l = lba;
	done = 0;
	left = count;
	while(left > 0){
		len = left > mx*s ? mx*s : left;
		abs = off + done;
		pi = abs / BY2PG;
		fo = abs % BY2PG;
		if(pi >= npa)
			error(Eio);
		pa0 = pa[pi] + fo;
		pages = len > BY2PG - fo ?
			(len - (BY2PG - fo) + BY2PG - 1)/BY2PG : 0;
		if(pages > 0 && pi + pages >= npa)
			error(Eio);

		ws.prp = nil;
		if(len > 2*ctlr->mps - fo){
			if((ws.prp = mallocalign(ctlr->mps, ctlr->mps, 0, 0)) == nil)
				error(Enomem);
		}
		if(write)
			for(i = 0; i <= pages; i++)
				dmaflush(1, KADDR((uintptr)pa[pi+i]), BY2PG);

		n = len/s;
		e = qcmdv(&ws, ctlr, write ? 0x01 : 0x02, nsid, pa0,
			pages > 0 ? &pa[pi+1] : nil, len);
		e[10] = l;
		e[11] = l>>32;
		e[12] = n-1;
		e[13] = (l + n < endlba)<<6;	/* sequential */
		e[14] = 0;
		e[15] = 0;
		st = wcmd(&ws, e);

		if(ws.prp != nil){
			free(ws.prp);
			ws.prp = nil;
		}
		if(!write)
			for(i = 0; i <= pages; i++)
				dmaflush(0, KADDR((uintptr)pa[pi+i]), BY2PG);
		if(st != 0)
			nvmeerr(u, write, nsid, l, n, len, pa0,
				(l + n < endlba)<<6, st, ws.cdw0);
		checkstatus(st, write ? "write" : "read");

		l += n;
		done += len;
		left -= len;
	}
	return count;
}

static int
nvmerio(SDreq *r)
{
	int i, count, rw;
	uvlong lba;
	SDunit *u;

	u = r->unit;
	if(r->cmd[0] == 0x35 || r->cmd[0] == 0x91)
		return sdsetsense(r, SDok, 0, 0, 0);
	if((i = sdfakescsi(r)) != SDnostatus)
		return r->status = i;
	if((i = sdfakescsirw(r, &lba, &count, &rw)) != SDnostatus)
		return i;
	r->rlen = nvmebio(u, r->lun, rw == SDwrite, r->data, count, lba);
	return r->status = SDok;
}

static u64int
get64(uchar *p)
{
	return p[0] | p[1]<<8 | p[2]<<16 | p[3]<<24
		| (u64int)p[4]<<32
		| (u64int)p[5]<<40
		| (u64int)p[6]<<48
		| (u64int)p[7]<<56;
}

static long
readsmart(SDunit *u, Chan *, void *a, long n, vlong off)
{
	Ctlr *ctlr = u->dev->ctlr;
	char *buf, *p, *e;
	uchar *info;
	u32int nsid, *q;
	WS ws;

	ws.prp = nil;
	buf = smalloc(READSTR);
	if(waserror()){
		free(buf);
		nexterror();
	}
	p = buf;
	e = buf + READSTR;

	info = mallocalign(0x1000, ctlr->mps, 0, 0);
	if(info == nil)
		error(Enomem);
	if(waserror()){
		free(info);
		nexterror();
	}

	/*
	 * Log Page Attributes (LPA) Bit0: If set to '1' then te controller
	 * supports SMART / Health information log page on a per namespace basis.
	 */
	nsid = (ctlr->ident[261] & 1) != 0 ? ctlr->nsid[u->subno] : 0xffffffff;

	q = qcmd(&ws, ctlr, 1, 0x02, nsid, info, 0x1000);
	q[10] = (512/4)<<16 | 0x2;
	q[11] = 0;
	q[12] = 0;
	q[13] = 0;
	q[14] = 0;
	checkstatus(wcmd(&ws, q), "read SMART/health info");
	dmaflush(0, info, 0x1000);

	p = seprint(p, e, "Critical Warning:\t");
	if(info[0]&(1<<0))
		p = seprint(p, e, "Available Spare,");
	if(info[0]&(1<<1))
		p = seprint(p, e, "Temperature Exceeded,");
	if(info[0]&(1<<2))
		p = seprint(p, e, "Reliability Degraded,");
	if(info[0]&(1<<3))
		p = seprint(p, e, "Read only mode,");
	if(info[0]&(1<<4))
		p = seprint(p, e, "Backup failed,");
	p[-1] = '\n';

	p = seprint(p, e, "Temperature:\t%d\n", (info[2]<<8 | info[1]) - 273);

	p = seprint(p, e, "Available Spare:\t%d%%\n", info[3]);
	p = seprint(p, e, "Available Spare Threshold:\t%d%%\n", info[4]);

	p = seprint(p, e, "Percentage Used:\t%d%%\n", info[5]);

	p = seprint(p, e, "Data Units Read:\t%llud\n", get64(info+32));
	p = seprint(p, e, "Data Units Written:\t%llud\n", get64(info+48));
	p = seprint(p, e, "Host Read Commands:\t%llud\n", get64(info+64));
	p = seprint(p, e, "Host Write Commands:\t%llud\n", get64(info+80));
	p = seprint(p, e, "Controller Busy Time:\t%llud:%.2d\n", get64(info+96)/60, (int)(get64(info+96)%60));
	p = seprint(p, e, "Power Cycles:\t%llud\n", get64(info+112));
	p = seprint(p, e, "Power On Hours:\t%llud\n", get64(info+128));
	p = seprint(p, e, "Unsafe Shutdowns:\t%llud\n", get64(info+144));
	p = seprint(p, e, "Media Errors:\t%llud\n", get64(info+160));
	USED(p);

	free(info);
	poperror();

	n = readstr(off, a, n, buf);
	free(buf);
	poperror();

	return n;
}

static int
nvmeverify(SDunit *u)
{
	Ctlr *ctlr = u->dev->ctlr;

	if(u->subno >= ctlr->nnsid)
		return 0;
	sdaddfile(u, "smart", 0440, eve, readsmart, nil);
	return 1;
}

static int
nvmeonline(SDunit *u)
{
	u32int *e, lbaf;
	uchar *info, *p;
	Ctlr *ctlr;
	WS ws;

	ws.prp = nil;
	if(u->sectors != 0)
		return 1;

	ctlr = u->dev->ctlr;
	if((info = mallocalign(0x1000, ctlr->mps, 0, 0)) == nil)
		return 0;

	e = qcmd(&ws, ctlr, 1, 0x06, ctlr->nsid[u->subno], info, 0x1000);
	e[10] = 0; // identify namespace
	if(wcmd(&ws, e) != 0){
		free(info);
		return 0;
	}
	dmaflush(0, info, 0x1000);
	u->sectors = get64(info);
	p = &info[128 + 4*(info[26]&15)];
	lbaf = p[0] | p[1]<<8 | p[2]<<16 | p[3]<<24;
	u->secsize = 1<<((lbaf>>16)&0xFF);
	free(info);

	memset(u->inquiry, 0, sizeof u->inquiry);
	u->inquiry[2] = 2;
	u->inquiry[3] = 2;
	u->inquiry[4] = sizeof u->inquiry - 4;
	memmove(u->inquiry+8, ctlr->ident+24, 20);

	return 2;
}

static char*
nvmerctl(SDunit *u, char *p, char *e)
{
	Ctlr *ctlr;

	if((ctlr = u->dev->ctlr) == nil || ctlr->ident == nil)
		return p;

	p = seprint(p, e, "model\t%.40s\n", (char*)ctlr->ident+24);
	p = seprint(p, e, "serial\t%.20s\n", (char*)ctlr->ident+4);
	p = seprint(p, e, "firm\t%.8s\n", (char*)ctlr->ident+64);
	p = seprint(p, e, "geometry %llud %lud\n", u->sectors, u->secsize);

	return p;
}

static void*
cqalloc(Ctlr *ctlr, CQ *cq, u32int lgsize)
{
	cq->ctlr = ctlr;
	cq->head = 0;
	cq->shift = lgsize-4;
	cq->mask = (1<<cq->shift)-1;
	if((cq->base = mallocalign(1<<lgsize, ctlr->mps, 0, 0)) == nil)
		error(Enomem);
	memset(cq->base, 0, 1<<lgsize);
	dmaflush(1, cq->base, 1<<lgsize);
	return cq->base;
}

static void*
sqalloc(Ctlr *ctlr, SQ *sq, u32int lgsize)
{
	sq->ctlr = ctlr;
	sq->tail = 0;
	sq->shift = lgsize-6;
	sq->mask = (1<<sq->shift)-1;
	if((sq->base = mallocalign(1<<lgsize, ctlr->mps, 0, 0)) == nil)
		error(Enomem);
	if((sq->wait = mallocz(sizeof(WS*)*(sq->mask+1), 1)) == nil)
		error(Enomem);
	memset(sq->base, 0, 1<<lgsize);
	dmaflush(1, sq->base, 1<<lgsize);
	return sq->base;
}

static void
setupqueues(Ctlr *ctlr)
{
	u32int mqes, lgcqsize, lgsqsize, nsq, st, *e;
	CQ *cq;
	SQ *sq;
	WS ws;
	int i;

	ws.prp = nil;
	mqes = 1 + (ctlr->cap & 0xFFFF);
	if(mqes < 2)
		mqes = 2;
	for(lgsqsize = 0; 1<<lgsqsize < mqes; lgsqsize++)
		;
	if(lgsqsize > 12-6)
		lgsqsize = 12-6;
	nsq = conf.nmach;
	while((lgcqsize = lgsqsize) > 0){
		while(nsq >= 1<<lgcqsize)
			nsq >>= 1;
		while(1<<lgcqsize < nsq<<lgsqsize)
			lgcqsize++;
		if(1<<lgcqsize <= mqes)
			break;
		lgsqsize--;
	}
	lgsqsize += 6;
	lgcqsize += 4;

	/* CQID1: shared completion queue */
	cq = &ctlr->cq[1];
	cqalloc(ctlr, cq, lgcqsize);
	e = qcmd(&ws, ctlr, 1, 0x05, 0, cq->base, 1<<lgcqsize);
	e[10] = (cq - ctlr->cq) | cq->mask<<16;
	e[11] = 3; /* IEN | PC */
	checkstatus(wcmd(&ws, e), "create completion queue");

	st = 0;

	/* SQID[1..nmach]: submission queue per cpu */
	for(i=1; i<=nsq; i++){
		sq = &ctlr->sq[i];
		sqalloc(ctlr, sq, lgsqsize);
		e = qcmd(&ws, ctlr, 1, 0x01, 0, sq->base, 1<<lgsqsize);
		e[10] = i | sq->mask<<16;
		e[11] = (cq - ctlr->cq)<<16 | 1;	/* CQID<<16 | PC */
		st = wcmd(&ws, e);
		if(st != 0){
			free(sq->base);
			free(sq->wait);
			memset(sq, 0, sizeof(*sq));
			break;
		}
	}
	
	ctlr->nsq = i - 1;
	if(ctlr->nsq < 1)
		checkstatus(st, "create submission queues");

	ilock(&ctlr->intr);
	ctlr->ints |= 1<<(cq - ctlr->cq);
	ctlr->reg[IntMc] = ctlr->ints;
	iunlock(&ctlr->intr);
}

static void
identify(Ctlr *ctlr)
{
	u32int *e, mdts;
	WS ws;

	ws.prp = nil;
	if(ctlr->ident == nil)
		if((ctlr->ident = mallocalign(0x1000, ctlr->mps, 0, 0)) == nil)
			error(Enomem);
	if(ctlr->nsid == nil)
		if((ctlr->nsid = mallocalign(0x1000, ctlr->mps, 0, 0)) == nil)
			error(Enomem);

	e = qcmd(&ws, ctlr, 1, 0x06, 0, ctlr->ident, 0x1000);
	e[10] = 1; // identify controller
	checkstatus(wcmd(&ws, e), "identify controller");
	dmaflush(0, ctlr->ident, 0x1000);

	e = qcmd(&ws, ctlr, 1, 0x06, 0, ctlr->nsid, 0x1000);
	e[10] = 2; // namespace list 
	if(wcmd(&ws, e) == 0) {
		dmaflush(0, ctlr->nsid, 0x1000);
	} else
		ctlr->nsid[0] = 1;	/* assume namespace #1 */

	ctlr->nnsid = 0;
	while(ctlr->nnsid < 1024 && ctlr->nsid[ctlr->nnsid] != 0)
		ctlr->nnsid++;

	/* honor the controller's maximum data transfer size */
	mdts = ((uchar*)ctlr->ident)[77];
	if(mdts == 0 || mdts > 12)
		ctlr->maxxfer = Maxxfer;
	else if((1U<<mdts)*ctlr->mps > Maxxfer)
		ctlr->maxxfer = Maxxfer;
	else
		ctlr->maxxfer = (1U<<mdts)*ctlr->mps;
	if(ctlr->maxxfer > (ctlr->mps/sizeof(u64int))*ctlr->mps)
		ctlr->maxxfer = (ctlr->mps/sizeof(u64int))*ctlr->mps;
}

static int
nvmedisable(SDev *sd)
{
	char name[32];
	Ctlr *ctlr;
	int i;

	ctlr = sd->ctlr;

	/* mask interrupts */
	ilock(&ctlr->intr);
	ctlr->ints = 0;
	ctlr->reg[IntMs] = ~ctlr->ints;
	iunlock(&ctlr->intr);

	/* notify normal power off */
	ctlr->reg[CCfg] = (ctlr->reg[CCfg] & ~(3<<14)) | 1<<14;
	for(i = 0; i < 3000; i++){
		if((ctlr->reg[CSts] & 0xc) == 0x8)
			break;
		delay(1);
	}

	/* disable controller */
	ctlr->reg[CCfg] = 0;
	for(i = 0; i < 1000; i++){
		if((ctlr->reg[CSts] & 1) == 0)
			break;
		delay(1);
	}

	snprint(name, sizeof(name), "%s (%s)", sd->name, sd->ifc->name);
	intrdisable(ctlr->pci->intl, nvmeintr, ctlr, ctlr->pci->tbdf, name);

	pciclrbme(ctlr->pci);	/* dma disable */

	for(i=0; i<nelem(ctlr->sq); i++){
		free(ctlr->sq[i].base);
		free(ctlr->sq[i].wait);
	}
	for(i=0; i<nelem(ctlr->cq); i++)
		free(ctlr->cq[i].base);

	memset(ctlr->sq, 0, sizeof(ctlr->sq));
	memset(ctlr->cq, 0, sizeof(ctlr->cq));

	free(ctlr->ident);
	ctlr->ident = nil;
	free(ctlr->nsid);
	ctlr->nsid = nil;
	ctlr->nnsid = 0;

	return 1;
}

static int
nvmeenable(SDev *sd)
{
	char name[32];
	Ctlr *ctlr;
	u64int pa;
	int to;

	ctlr = sd->ctlr;
	ctlr->dead = 0;

	snprint(name, sizeof(name), "%s (%s)", sd->name, sd->ifc->name);
	intrenable(ctlr->pci->intl, nvmeintr, ctlr, ctlr->pci->tbdf, name);

	if(waserror()){
		print("%s: %s\n", name, up->errstr);
		nvmedisable(sd);
		sd->nunit = 0;	/* hack: prevent further probing */
		return 0;
	}
	
	pa = PCIWADDR(cqalloc(ctlr, &ctlr->cq[0], ctlr->mpsshift));
	ctlr->reg[ACQBase0] = pa;
	ctlr->reg[ACQBase1] = pa>>32;

	pa = PCIWADDR(sqalloc(ctlr, &ctlr->sq[0], ctlr->mpsshift));
	ctlr->reg[ASQBase0] = pa;
	ctlr->reg[ASQBase1] = pa>>32;

	ctlr->reg[AQAttr] = ctlr->sq[0].mask | ctlr->cq[0].mask<<16;

	/* dma enable */
	pcisetbme(ctlr->pci);

	/* enable interrupt */
	ilock(&ctlr->intr);
	ctlr->ints = 1;
	ctlr->reg[IntMc] = ctlr->ints;
	iunlock(&ctlr->intr);

	/* enable controller */
	ctlr->reg[CCfg] = 1 | (ctlr->mpsshift-12)<<7 | 6<<16 | 4<<20;

	for(to = (ctlr->cap>>24) & 255; to >= 0; to--){
		tsleep(&up->sleep, return0, nil, 500);
		if((ctlr->reg[CSts] & 3) == 1)
			goto Ready;
	}
	if(ctlr->reg[CSts] & 2)
		error("fatal controller status during initialization");
	error("controller initialization timeout");
Ready:
	identify(ctlr);
	setupqueues(ctlr);
	print("%s: %d submit queues, mps %d maxxfer %d\n", name, ctlr->nsq, ctlr->mps, ctlr->maxxfer);
	poperror();

	return 1;
}

static Ctlr*
nvmepnpctlrs(void)
{
	Ctlr *ctlr, *h, *t;
	Pcidev *p;

	h = t = nil;
	for(p = nil; p = pcimatch(p, 0, 0);){
		if(p->ccrb != 1 || p->ccru != 8 || p->ccrp != 2)
			continue;
		if(p->mem[0].size == 0 || (p->mem[0].bar & 1) != 0)
			continue;
		if((ctlr = malloc(sizeof(*ctlr))) == nil){
			print("nvme: no memory for Ctlr\n");
			break;
		}
		pcienable(p);
		ctlr->pci = p;
		ctlr->reg = vmap(p->mem[0].bar & ~0xF, p->mem[0].size);
		if(ctlr->reg == nil){
			print("nvme: can't vmap bar0\n");
		Bad:
			if(ctlr->reg != nil)
				vunmap(ctlr->reg, p->mem[0].size);
			pcidisable(p);
			free(ctlr);
			continue;
		}
		ctlr->cap = ctlr->reg[Cap0];
		ctlr->cap |= (u64int)ctlr->reg[Cap1]<<32;

		/* mask interrupts */
		ctlr->ints = 0;
		ctlr->reg[IntMs] = ~ctlr->ints;

		/* disable controller */
		ctlr->reg[CCfg] = 0;

		if((ctlr->cap&(1ULL<<37)) == 0){
			print("nvme: doesnt support NVM commactlr set: %ux\n",
				(u32int)(ctlr->cap>>37) & 0xFF);
			goto Bad;
		}

		/*
		 * Use the minimum page size, as Linux and U-Boot do.
		 * This is what MDTS is expressed in, it matches the
		 * host's page size so biopages can be used, and it
		 * avoids relying on larger controller page sizes
		 * that have never been exercised.
		 */
		ctlr->dstrd = (ctlr->cap >> 32) & 15;
		ctlr->mpsshift = 12 + ((ctlr->cap >> 48) & 15);
		ctlr->mps = 1 << ctlr->mpsshift;
		ctlr->maxxfer = 2*ctlr->mps;

		if(h == nil)
			h = ctlr;
		else
			t->next = ctlr;
		t = ctlr;
	}

	return h;
}

SDifc sdnvmeifc;

static SDev*
nvmepnp(void)
{
	SDev *s, *h, *t;
	Ctlr *ctlr;
	int id;

	h = t = nil;

	id = 'N';
	for(ctlr = nvmepnpctlrs(); ctlr != nil; ctlr = ctlr->next){
		if((s = malloc(sizeof(*s))) == nil)
			break;
		s->ctlr = ctlr;
		s->idno = id++;
		s->ifc = &sdnvmeifc;
		s->nunit = 1024;
		if(h)
			t->next = s;
		else
			h = s;
		t = s;
	}

	return h;
}

SDifc sdnvmeifc = {
	.name		= "nvme",
	.pnp		= nvmepnp,
	.enable		= nvmeenable,
	.disable	= nvmedisable,
	.verify		= nvmeverify,
	.online		= nvmeonline,
	.rio		= nvmerio,
	.rctl		= nvmerctl,
	.bio		= nvmebio,
	.biopages	= nvmebiov,
};
