/*
 * HID-over-I2C touchpad front-end for the shared gesture engine.
 *
 * Reads the HID descriptor, switches the device to multitouch (Windows
 * Precision Touchpad) input mode, then polls the input register and feeds
 * the active contacts to libtouch.  The device must have been probed by
 * the kernel I2C driver (#J) already.
 */
#include <u.h>
#include <libc.h>
#include <touch.h>

enum {
	Descaddr	= 0x20,
	Descsize	= 30,
	Maxin		= 64,

	InputModeId	= 6,
	InputModeVal	= 3,
	SwitchId	= 7,
	SwitchVal	= 3,
	LatencyId	= 8,
	LatencyVal	= 0,

	PtpId		= 1,
	Ptpslots	= 5,
	Reportlen	= 34,		/* PTP payload without report id */
	Maxx		= 1337,		/* report descriptor logical maxima */
	Maxy		= 876,
};

static int ctlfd;
static int datafd;
static int mousefd;
static int subaddr;
static int debug;
static int Xmax = Maxx;
static int Ymax = Maxy;
static int Flipx;
static int Flipy;

/*
 * Runtime knobs, settable with -D name=value.  The first block lives in
 * libtouch (shared with nusb/kb and tpad); xmax/ymax and flip let us
 * calibrate a touchpad whose descriptor or orientation differs.
 */
static struct {
	char	*name;
	int	*p;
} tunables[] = {
	"gainx",	&Tpgainx,
	"gainy",	&Tpgainy,
	"scroll",	&Scrollthresh,
	"taptime",	&Taptime,
	"taptravel",	&Taptravel,
	"suppress",	&Suppressframes,
	"scrollstart",	&Scrollstart,
	"menutime",	&Menuwindow,
	"jump",		&Jumpthresh,
	"tapclick",	&Tapclick,
	"xmax",		&Xmax,
	"ymax",		&Ymax,
	"flipx",	&Flipx,
	"flipy",	&Flipy,
};

static int
getle(uchar *p)
{
	return p[0] | p[1]<<8;
}

static int
norm(int v, int max)
{
	vlong n;

	if(max <= 0)
		return 0;
	if(v < 0)
		v = 0;
	if(v > max)
		v = max;
	n = ((vlong)v << 31) / max;
	return (int)n;
}

static void
setsub(int n)
{
	if(n == subaddr)
		return;
	if(fprint(ctlfd, "subaddress %d\n", n) < 0)
		sysfatal("subaddress %d: %r", n);
	subaddr = n;
}

static void
setfeature(int id, uchar val, int cmdreg, int datareg)
{
	uchar buf[10];
	int n;

	n = 0;
	buf[n++] = (3<<4) | id;
	buf[n++] = 3;		/* SET_REPORT */
	buf[n++] = datareg;
	buf[n++] = datareg>>8;
	buf[n++] = 4;		/* report length, including report id */
	buf[n++] = 0;
	buf[n++] = id;
	buf[n++] = val;
	setsub(2);
	if(pwrite(datafd, buf, n, cmdreg) != n)
		sysfatal("SET_REPORT %d: %r", id);
	if(debug)
		fprint(2, "feature %d <- %d\n", id, val);
}

/*
 * Decode a PTP input report into a frame for the gesture engine.  A slot
 * with the Tip Switch bit set is a touching finger; hovering slots also
 * carry Confidence but must not become contacts.  HID X/Y increase right
 * and down, matching Plan 9 screen coordinates, so they feed directly
 * after scaling to the 0..2^31 span the gesture engine expects.
 */
static int
ptpdecode(uchar *r, int len, Touch *t)
{
	uchar *f, *p;
	int i, flags, x, y, btn, cc, st;

	memset(t, 0, sizeof *t);
	if(len < 3+Reportlen || r[2] != PtpId)
		return 0;
	p = r+3;
	cc = p[30];
	btn = p[31];
	st = p[32] | p[33]<<8;
	t->button = btn & 1;
	for(i = 0; i < Ptpslots && t->n < Maxcontacts; i++){
		f = p + i*6;
		flags = f[0];
		if((flags & 2) == 0)		/* Tip Switch */
			continue;
		x = f[2] | f[3]<<8;
		y = f[4] | f[5]<<8;
		t->id[t->n] = f[1];
		t->x[t->n] = norm(x, Xmax);
		t->y[t->n] = norm(y, Ymax);
		if(Flipx)
			t->x[t->n] = 0x7fffffff - t->x[t->n];
		if(Flipy)
			t->y[t->n] = 0x7fffffff - t->y[t->n];
		t->n++;
	}
	if(debug){
		fprint(2, "ptp cc=%d b=%d st=%d n=%d", cc, btn, st, t->n);
		for(i = 0; i < t->n; i++)
			fprint(2, " [%d,%d,%d]", t->id[i], t->x[i], t->y[i]);
		fprint(2, "\n");
	}
	return 1;
}

void	usage(void);

static void
settunable(char *s)
{
	char *v;
	int i;

	if((v = strchr(s, '=')) == nil)
		usage();
	*v++ = 0;
	for(i = 0; i < nelem(tunables); i++)
		if(strcmp(tunables[i].name, s) == 0){
			*tunables[i].p = atoi(v);
			return;
		}
	fprint(2, "%s: unknown tunable %q\n", argv0, s);
	usage();
}

static void
printtunables(void)
{
	int i;

	for(i = 0; i < nelem(tunables); i++)
		print("%s %d\n", tunables[i].name, *tunables[i].p);
}

void
usage(void)
{
	fprint(2, "usage: %s [-dp] [-D name=value] ...\n", argv0);
	exits("usage");
}

void
main(int argc, char **argv)
{
	char ctlpath[64], datapath[64];
	uchar desc[Descsize], in[Maxin], last[Maxin];
	int n, maxin, cmdreg, datareg, rlen, lastn;
	Touch t;
	Gesture g;

	ARGBEGIN{
	case 'd':
		debug++;
		break;
	case 'D':
		settunable(EARGF(usage()));
		break;
	case 'p':
		printtunables();
		exits(nil);
	default:
		usage();
	}ARGEND;

	snprint(ctlpath, sizeof ctlpath, "#J/i2c4/i2c.%ux.ctl", 0x2c);
	snprint(datapath, sizeof datapath, "#J/i2c4/i2c.%ux.data", 0x2c);
	ctlfd = open(ctlpath, OWRITE);
	if(ctlfd < 0)
		sysfatal("open %s: %r", ctlpath);
	datafd = open(datapath, ORDWR);
	if(datafd < 0)
		sysfatal("open %s: %r", datapath);
	subaddr = 0;
	setsub(2);

	n = pread(datafd, desc, sizeof desc, Descaddr);
	if(n != sizeof desc)
		sysfatal("HID descriptor: got %d bytes: %r", n);
	if(getle(desc) != Descsize || getle(desc+2) != 0x0100)
		sysfatal("unexpected HID descriptor");
	maxin = getle(desc+10);
	cmdreg = getle(desc+16);
	datareg = getle(desc+18);
	if(maxin <= 0 || maxin > Maxin)
		sysfatal("bad max input length %d", maxin);

	/* #m/mousein, not /dev, which a window system may have mounted over */
	mousefd = open("#m/mousein", OWRITE);
	if(mousefd < 0)
		sysfatal("open #m/mousein: %r");

	setfeature(SwitchId, SwitchVal, cmdreg, datareg);
	setfeature(LatencyId, LatencyVal, cmdreg, datareg);
	setfeature(InputModeId, InputModeVal, cmdreg, datareg);
	sleep(20);
	setsub(0);

	memset(&g, 0, sizeof g);
	lastn = 0;
	for(;;){
		n = pread(datafd, in, maxin, 0);
		if(n < 2){
			sleep(5);
			continue;
		}
		rlen = in[0] | in[1]<<8;
		if(rlen < 3 || rlen > n){
			sleep(5);
			continue;
		}
		if(rlen == lastn && memcmp(in, last, rlen) == 0){
			sleep(5);
			continue;
		}
		memmove(last, in, rlen);
		lastn = rlen;
		if(debug){
			fprint(2, "raw id=%d len=%d:", in[2], rlen);
			for(n = 0; n < rlen; n++)
				fprint(2, " %.2ux", in[n]);
			fprint(2, "\n");
		}
		if(ptpdecode(in, rlen, &t))
			gesture(&g, &t, mousefd);
		else if(debug)
			fprint(2, "unknown report id %d len %d\n", in[2], rlen);
		sleep(5);
	}
}
