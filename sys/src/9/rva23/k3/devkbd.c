/*
 * Keyboard for the K3 laptop's ChromeOS EC, polled over eSPI.
 *
 * The EC reports an 8x16 key matrix, one byte per column.  The
 * FML13V05 DTB's linux,keymap describes both the normal layer
 * (rows 0-7) and the Fn layer (rows 8-15).
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "k3fns.h"
#include "../port/error.h"

enum {
	Qdir,
	Qscancode,
	Qleds,

	KeyCols		= 16,
	KeyRows		= 8,
	KeyMapRows	= 16,
	KeyFn		= 0x1d0,	/* Linux KEY_FN */

	EcCmdMkbpState	= 0x0060,
	EcCmdMkbpInfo	= 0x0061,
	EcCmdGetNextEvent = 0x0067,
	EcCmdGetCmdVersions = 0x0008,
	EcMkbpInfoCurrent = 2,
	EcMkbpEventKeyMatrix = 0,
	EcMkbpEventMask	= 0x7f,

	ScanDelayMs	= 10,
	RepeatDelayMs	= 500,
	RepeatRateMs	= 100,

	Ext		= 0x80,	/* extended scan code: emit E0 first */
};

enum {
	KbmNone,
	KbmInfo,
	KbmState,
	KbmNext,
};

static Dirtab kbdtab[] = {
	".",		{Qdir, 0, QTDIR},	0,	0555,
	"scancode",	{Qscancode, 0},		0,	0440,
	"leds",		{Qleds, 0},		0,	0220,
};

static struct {
	Ref ref;
} kbd;
static Queue *kbq;
static int kbmmode;
static int kbnextver;
static int kbdstarted;
static uchar oldkb[KeyCols];
static uchar layer[KeyRows][KeyCols];
static int fnactive;
static int repeatrow, repeatcol;
static int repeatsc;
static int repeatdelay, repeatnext;

/*
 * FML13V05 linux,keymap, decoded as (row, col, Linux keycode).
 * Rows 8-15 are the Fn-layer mappings for the base rows 0-7.
 */
static ushort keymap[KeyMapRows][KeyCols] = {
	[0] {
		[0] 0x2e, [1] 0x6f, [2] 0x10, [3] 0x64, [5] 0x2d, [6] 0x2f,
		[7] 0x32, [8] 0x34, [9] 0x36, [10] 0x33, [12] 0x61,
		[13] 0x35, [14] 0x28,
	},
	[1] {
		[3] 0x38, [4] 0x39, [5] 0x2c, [6] 0x30, [7] 0x31, [8] 0x6c,
		[9] 0x2a, [12] 0x1d, [13] 0x67, [14] 0x1c, [15] 0x42,
	},
	[2] {
		[2] 0x1d0, [4] 0x12, [5] 0x3c, [6] 0x22, [7] 0x23, [8] 0x2b,
		[10] 0x41, [13] 0x0c, [15] 0x6a,
	},
	[3] {
		[1] 0x7d, [2] 0x0f, [4] 0x3e, [5] 0x3b, [6] 0x14, [7] 0x15,
		[8] 0x18, [10] 0x40, [11] 0x43, [13] 0x58,
	},
	[4] {
		[2] 0x29, [4] 0x3a, [5] 0x1f, [6] 0x06, [7] 0x07, [8] 0x44,
		[10] 0x3f, [13] 0x0b, [14] 0x0d,
	},
	[5] {
		[2] 0x02, [4] 0x04, [5] 0x03, [6] 0x05, [7] 0x08, [8] 0x0a,
		[10] 0x09, [11] 0x56, [13] 0x19, [14] 0x0e,
	},
	[6] {
		[4] 0x3d, [5] 0x11, [6] 0x13, [7] 0x16, [8] 0x57, [10] 0x17,
		[11] 0x69, [13] 0x1a, [14] 0x1b,
	},
	[7] {
		[2] 0x1e, [5] 0x01, [6] 0x21, [7] 0x24, [8] 0x26, [10] 0x25,
		[13] 0x27, [14] 0x20,
	},
	[8] {
		[1] 0x6e,
	},
	[9] {
		[8] 0x6d, [13] 0x68, [15] 0xe1,
	},
	[10] {
		[5] 0x72, [10] 0xe0, [15] 0x6b,
	},
	[11] {
		[4] 0xa5, [5] 0x71, [10] 0xa3, [11] 0xe3, [13] 0xab,
	},
	[12] {
		[8] 0xf7, [10] 0xa4,
	},
	[14] {
		[4] 0x73, [8] 0x63, [11] 0x66,
	},
};

static int
scanof(int k)
{
	if(k >= 0x01 && k <= 0x58)
		return k;
	switch(k){
	case 0x61:	return Ext|0x1d;	/* right ctrl */
	case 0x64:	return Ext|0x38;	/* right alt */
	case 0x7d:	return Ext|0x5b;	/* left meta */
	case 0x63:	return Ext|0x37;	/* print screen */
	case 0x66:	return Ext|0x47;	/* home */
	case 0x67:	return Ext|0x48;	/* up */
	case 0x68:	return Ext|0x49;	/* page up */
	case 0x69:	return Ext|0x4b;	/* left */
	case 0x6a:	return Ext|0x4d;	/* right */
	case 0x6b:	return Ext|0x4f;	/* end */
	case 0x6c:	return Ext|0x50;	/* down */
	case 0x6d:	return Ext|0x51;	/* page down */
	case 0x6e:	return Ext|0x52;	/* insert */
	case 0x6f:	return Ext|0x53;	/* delete */
	case 0x71:	return Ext|0x20;	/* mute */
	case 0x72:	return Ext|0x2e;	/* volume down */
	case 0x73:	return Ext|0x30;	/* volume up */
	case 0xa3:	return Ext|0x19;	/* next track */
	case 0xa4:	return Ext|0x22;	/* play/pause */
	case 0xa5:	return Ext|0x10;	/* previous track */
	case 0xe0:	return Ext|0x11;	/* brightness down */
	case 0xe1:	return Ext|0x1a;	/* brightness up */
	}
	return 0;
}

static void
emit(int sc, int down)
{
	uchar buf[2];
	int n;

	if(sc == 0 || kbq == nil)
		return;
	n = 0;
	if(sc & Ext){
		buf[n++] = 0xe0;
		sc &= ~Ext;
	}
	buf[n++] = sc | (down? 0: 0x80);
	qproduce(kbq, buf, n);
}

static int
ecdo(int cmd, int ver, void *tx, int txlen, void *rx, int rxlen)
{
	int n;

	if(waserror())
		return -1;
	n = k3eccmd(cmd, ver, tx, txlen, rx, rxlen);
	poperror();
	return n;
}

static int
readmatrix(uchar *m)
{
	uchar req[2] = { EcMkbpInfoCurrent, EcMkbpEventKeyMatrix };
	uchar ev[1+18];
	int n;

	switch(kbmmode){
	case KbmInfo:
		n = ecdo(EcCmdMkbpInfo, 1, req, sizeof req, m, KeyCols);
		return n == KeyCols? 0: -1;
	case KbmState:
		n = ecdo(EcCmdMkbpState, 0, nil, 0, m, KeyCols);
		return n == KeyCols? 0: -1;
	case KbmNext:
		n = ecdo(EcCmdGetNextEvent, kbnextver, nil, 0, ev, sizeof ev);
		if(n < 1 + KeyCols || (ev[0] & EcMkbpEventMask) != EcMkbpEventKeyMatrix)
			return -1;
		memmove(m, ev+1, KeyCols);
		return 0;
	}
	return -1;
}

static int
probe(void)
{
	uchar req[2], m[KeyCols], cv[1], rx[4];
	int n, mask;

	req[0] = EcMkbpInfoCurrent;
	req[1] = EcMkbpEventKeyMatrix;
	n = ecdo(EcCmdMkbpInfo, 1, req, sizeof req, m, sizeof m);
	if(n == KeyCols)
		return KbmInfo;

	n = ecdo(EcCmdMkbpState, 0, nil, 0, m, sizeof m);
	if(n == KeyCols)
		return KbmState;

	cv[0] = EcCmdGetNextEvent;
	n = ecdo(EcCmdGetCmdVersions, 0, cv, sizeof cv, rx, sizeof rx);
	if(n == sizeof rx){
		mask = rx[0] | rx[1]<<8 | rx[2]<<16 | rx[3]<<24;
		if(mask & (1<<3)){
			kbnextver = 3;
			return KbmNext;
		}
		if(mask & (1<<1)){
			kbnextver = 1;
			return KbmNext;
		}
		if(mask & (1<<0)){
			kbnextver = 0;
			return KbmNext;
		}
	}
	return KbmNone;
}

static void
process(uchar *m)
{
	uchar chg;
	int col, row, key, fkey, sc, down;

	for(col = 0; col < KeyCols; col++){
		chg = m[col] ^ oldkb[col];
		if(chg == 0)
			continue;
		for(row = 0; row < KeyRows; row++){
			if((chg & (1<<row)) == 0)
				continue;
			down = (m[col] & (1<<row)) != 0;
			key = keymap[row][col];
			if(key == KeyFn){
				fnactive = down;
				continue;
			}
			fkey = keymap[row + KeyRows][col];
			if(down){
				sc = 0;
				if(fnactive){
					if(fkey != 0)
						sc = scanof(fkey);
					layer[row][col] = sc != 0? 2: 0;
				}else if(key != 0){
					sc = scanof(key);
					layer[row][col] = sc != 0? 1: 0;
				}
				if(sc != 0){
					emit(sc, 1);
					repeatrow = row;
					repeatcol = col;
					repeatsc = sc;
					repeatdelay = RepeatDelayMs;
					repeatnext = 0;
				}
			}else{
				sc = 0;
				if(layer[row][col] == 2 && fkey != 0)
					sc = scanof(fkey);
				else if(layer[row][col] == 1 && key != 0)
					sc = scanof(key);
				if(sc != 0){
					emit(sc, 0);
					if(row == repeatrow && col == repeatcol)
						repeatsc = 0;
				}
				layer[row][col] = 0;
			}
		}
		oldkb[col] = m[col];
	}
}

static void
repeat(void)
{
	if(repeatsc == 0)
		return;
	if(repeatdelay > 0){
		repeatdelay -= ScanDelayMs;
		if(repeatdelay > 0)
			return;
		repeatnext = RepeatRateMs;
	}else{
		repeatnext -= ScanDelayMs;
		if(repeatnext > 0)
			return;
		repeatnext = RepeatRateMs;
	}
	emit(repeatsc, 1);
}

static void
kbdproc(void*)
{
	uchar m[KeyCols];
	int warned;

	warned = 0;
	for(;;){
		if(kbmmode == KbmNone){
			kbmmode = probe();
			if(kbmmode == KbmNone){
				if(!warned){
					print("k3kbd: no supported key matrix command\n");
					warned = 1;
				}
				tsleep(&up->sleep, return0, nil, 1000);
				continue;
			}
			print("k3kbd: key matrix using %s\n",
				kbmmode == KbmInfo? "MKBP_INFO":
				kbmmode == KbmState? "MKBP_STATE":
				"GET_NEXT_EVENT");
			if(readmatrix(m) == 0)
				memmove(oldkb, m, KeyCols);
			else
				memset(oldkb, 0, KeyCols);
		}
		if(readmatrix(m) == 0)
			process(m);
		repeat();
		tsleep(&up->sleep, return0, nil, ScanDelayMs);
	}
}

static Chan*
kbdattach(char *spec)
{
	return devattach(L'b', spec);
}

static Walkqid*
kbdwalk(Chan *c, Chan *nc, char **name, int nname)
{
	return devwalk(c, nc, name, nname, kbdtab, nelem(kbdtab), devgen);
}

static int
kbdstat(Chan *c, uchar *dp, int n)
{
	return devstat(c, dp, n, kbdtab, nelem(kbdtab), devgen);
}

static Chan*
kbdopen(Chan *c, int omode)
{
	if(!iseve())
		error(Eperm);
	if(c->qid.path == Qscancode){
		if(waserror()){
			decref(&kbd.ref);
			nexterror();
		}
		if(incref(&kbd.ref) != 1)
			error(Einuse);
		c = devopen(c, omode, kbdtab, nelem(kbdtab), devgen);
		poperror();
		return c;
	}
	return devopen(c, omode, kbdtab, nelem(kbdtab), devgen);
}

static void
kbdclose(Chan *c)
{
	if((c->flag & COPEN) && c->qid.path == Qscancode)
		decref(&kbd.ref);
}

static Block*
kbdbread(Chan *c, long n, ulong off)
{
	if(c->qid.path == Qscancode)
		return qbread(kbq, n);
	return devbread(c, n, off);
}

static long
kbdread(Chan *c, void *a, long n, vlong)
{
	if(c->qid.path == Qscancode)
		return qread(kbq, a, n);
	if(c->qid.path == Qdir)
		return devdirread(c, a, n, kbdtab, nelem(kbdtab), devgen);
	error(Egreg);
}

static long
kbdwrite(Chan *c, void *a, long n, vlong)
{
	USED(a);
	if(c->qid.path != Qleds)
		error(Egreg);
	return n;
}

static void
kbdreset(void)
{
	kbq = qopen(1024, Qcoalesce, 0, 0);
	if(kbq == nil)
		panic("kbdreset");
	qnoblock(kbq, 1);
}

Dev kbddevtab = {
	L'b',
	"kbd",

	kbdreset,
	devinit,
	devshutdown,
	kbdattach,
	kbdwalk,
	kbdstat,
	kbdopen,
	devcreate,
	kbdclose,
	kbdread,
	kbdbread,
	kbdwrite,
	devbwrite,
	devremove,
	devwstat,
};

void
k3kbdinit(void)
{
	if(kbdstarted)
		return;
	kbdstarted = 1;
	if(!k3espiready()){
		print("k3kbd: eSPI/EC not ready\n");
		return;
	}
	kproc("k3kbd", kbdproc, nil);
}
