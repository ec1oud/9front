/*
 * PS/2 touchpad driver, in userspace, for Synaptics and ALPS DualPoint
 * touchpads.
 *
 * The kernel puts the touchpad into absolute mode (write "synaptic" or
 * "alps" to #m/mousectl) and frames its 6-byte packets, then hands them to
 * us on #m/touchpadraw instead of decoding only a single finger itself.  We
 * decode the packets here and run the shared gesture engine (libtouch),
 * which emits mouse(3) events on #m/mousein -- cursor motion, two-finger
 * scroll, taps and the menu-button gestures.
 *
 * Basic PS/2 Synaptics reports one absolute position plus a width code w
 * that also encodes the finger count (w==0 two fingers, w==1 three), but no
 * per-finger ids or second-finger position.  We synthesise contacts at the
 * one reported position with distinct ids so the gesture engine can still
 * tell a two- from a three-finger tap.  A trackpoint muxed through the pad's
 * pass-through port arrives as w==3 packets, which we forward as relative
 * motion.
 *
 * ALPS V7 DualPoint touchpads use 6-byte packets with two touch coordinates
 * plus a finger count, and their own trackstick packet format.  We try
 * Synaptics mode first and switch the kernel to ALPS if the packets arrive
 * as plain relative PS/2 reports.
 */
#include <u.h>
#include <libc.h>
#include <touch.h>

enum {
	Pktlen	= 6,
};

enum {
	Punknown,
	Psynaptic,
	Palps,
};

enum {
	V7idle,
	V7two,
	V7multi,
	V7new,
	V7unknown,
};

enum {
	Alpsmaxx	= 0xfff,
	Alpsmaxy	= 0x7ff,
};

/*
 * Synaptics absolute coordinate range (pad edges) and thresholds, measured
 * on a Thinkpad T440p.  w is the contact width for a single finger (4..15
 * here, wider near the edges); only w 0/1 mean 2/3 fingers, so the palm
 * cutoff is near the top of the range, not in the middle.
 */
static int Xmin = 1450;
static int Xmax = 5650;
static int Ymin = 1210;
static int Ymax = 4680;
static int Zmin = 40;		/* pressure below this: no finger */
static int Wpalm = 15;		/* width at/above this: palm, ignore */
static int Alpsbuttonpad;	/* p0 bits 5/4 count button-area fingers */

/* trackpoint L/R/M button bits -> mouse(3) button mask */
static uchar tpbtn[8] = { 0, 1, 4, 5, 2, 3, 6, 7 };

static int ctlfd;
static int mousefd;
static int debug;
static int forcealps;
static int proto = Punknown;
static int triedalps;

/*
 * Runtime knobs, settable with -D name=value.  The first block lives in
 * libtouch (shared with nusb/kb); the rest are this driver's Synaptics
 * decode.  tpad restarts cheaply, so re-run it with new values to tune.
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
	"xmin",		&Xmin,
	"xmax",		&Xmax,
	"ymin",		&Ymin,
	"ymax",		&Ymax,
	"zmin",		&Zmin,
	"wpalm",	&Wpalm,
	"alpsbuttonpad",	&Alpsbuttonpad,
};

static int
norm(int v, int lo, int hi)
{
	vlong n;

	if(hi <= lo)
		return 0;
	n = ((vlong)(v - lo) << 31) / (hi - lo);
	if(n < 0)
		n = 0;
	if(n > 0x7fffffff)
		n = 0x7fffffff;
	return (int)n;
}

static void
emitmouse(int x, int y, int buttons)
{
	char buf[64];

	seprint(buf, buf+sizeof buf, "m%11d %11d %11d", x, y, buttons);
	write(mousefd, buf, strlen(buf));
}

static void
trackpoint(uchar *b)
{
	int dx, dy, buttons;

	buttons = tpbtn[b[1] & 7];
	dx = b[4];
	if(b[1] & 0x10)
		dx |= ~0xff;		/* sign-extend */
	dy = b[5];
	if(b[1] & 0x20)
		dy |= ~0xff;
	dy = -dy;
	emitmouse(dx, dy, buttons);
}

static int
alpsstick(uchar *b)
{
	int dx, dy, buttons;

	if(b[0] != 0x48 || (b[4] & 0x47) != 0x06)
		return 0;
	dx = (b[2] & 0xbf) | ((b[3] & 0x10) << 2);
	if(dx & 0x80)
		dx |= ~0xff;
	dy = (b[3] & 0x07) | (b[4] & 0xb8) | ((b[3] & 0x20) << 1);
	if(dy & 0x80)
		dy |= ~0xff;
	dy = -dy;
	buttons = tpbtn[b[1] & 7];
	emitmouse(dx, dy, buttons);
	if(debug)
		fprint(2, "[%.2ux %.2ux %.2ux %.2ux %.2ux %.2ux] "
			"alps stick dx=%d dy=%d b=%d\n",
			b[0], b[1], b[2], b[3], b[4], b[5], dx, dy, buttons);
	return 1;
}

static int
alpspktid(uchar *b)
{
	if(b[4] & 0x40)
		return V7two;
	if(b[4] & 0x01)
		return V7multi;
	if((b[0] & 0x10) && !(b[4] & 0x43))
		return V7new;
	if(b[1] == 0 && b[4] == 0)
		return V7idle;
	return V7unknown;
}

static void
alpsxy(uchar *b, int id, int *x0, int *y0, int *x1, int *y1)
{
	*x0 = ((b[2]&0x80)<<4) | ((b[2]&0x3f)<<5)
		| ((b[3]&0x30)>>1) | (b[3]&0x07);
	*y0 = (b[1]<<3) | (b[0]&0x07);
	*x1 = ((b[3]&0x80)<<4) | ((b[4]&0x80)<<3)
		| ((b[4]&0x3f)<<4);
	*y1 = ((b[5]&0x80)<<3) | ((b[5]&0x3f)<<4);
	switch(id){
	case V7two:
		*x1 &= ~0x000f;
		*y1 |= 0x000f;
		if(*y1 == 0x7ff && *x1 == 0xff0)
			*x1 = 0;
		break;
	case V7multi:
		*x1 &= ~0x003f;
		*y1 &= ~0x0020;
		*y1 |= (b[4]&0x02)<<4;
		*y1 |= 0x001f;
		break;
	case V7new:
		*x1 &= ~0x003f;
		*x1 |= b[0]&0x20;
		*y1 |= 0x000f;
		break;
	}
	*y0 = 0x7ff - *y0;
	*y1 = 0x7ff - *y1;
}

static int
alpsdecode(uchar *b, Touch *t)
{
	int i, n, id, fingers, x0, y0, x1, y1;

	memset(t, 0, sizeof *t);
	if(alpsstick(b))
		return 0;
	if((b[0] & 0x48) != 0x48
	|| (b[2] & 0x40) != 0x40
	|| (b[3] & 0x48) != 0x48
	|| (b[5] & 0x40) != 0){
		if(debug)
			fprint(2, "[%.2ux %.2ux %.2ux %.2ux %.2ux %.2ux] "
				"alps invalid\n",
				b[0], b[1], b[2], b[3], b[4], b[5]);
		return 0;
	}
	id = alpspktid(b);
	if(id == V7new || id == V7unknown)
		return 0;
	t->button = (b[0] & 0x80) ? 1 : 0;
	x0 = y0 = x1 = y1 = 0;
	if(id == V7idle){
		t->button = 0;
		if(debug)
			fprint(2, "[%.2ux %.2ux %.2ux %.2ux %.2ux %.2ux] "
				"alps idle\n",
				b[0], b[1], b[2], b[3], b[4], b[5]);
		return 1;
	}
	alpsxy(b, id, &x0, &y0, &x1, &y1);
	n = 0;
	if(id == V7two){
		if(x0 == 0 && y0 == 0 && (x1 != 0 || y1 != 0)){
			x0 = x1;
			y0 = y1;
			x1 = y1 = 0;
		}
		if(x0 || y0){
			t->id[n] = n;
			t->x[n] = norm(x0, 0, Alpsmaxx);
			t->y[n] = norm(y0, 0, Alpsmaxy);
			n++;
		}
		if(x1 || y1){
			t->id[n] = n;
			t->x[n] = norm(x1, 0, Alpsmaxx);
			t->y[n] = norm(y1, 0, Alpsmaxy);
			n++;
		}
		t->n = n;
	} else {
		/* these are only the first two touch coordinates */
		fingers = 3 + (b[5] & 0x03);
		if(Alpsbuttonpad){
			if(b[0] & 0x20)
				fingers++;
			if(b[0] & 0x10)
				fingers++;
		}
		if(fingers > Maxcontacts)
			fingers = Maxcontacts;
		if(x0 || y0){
			t->id[n] = n;
			t->x[n] = norm(x0, 0, Alpsmaxx);
			t->y[n] = norm(y0, 0, Alpsmaxy);
			n++;
		}
		if(x1 || y1){
			t->id[n] = n;
			t->x[n] = norm(x1, 0, Alpsmaxx);
			t->y[n] = norm(y1, 0, Alpsmaxy);
			n++;
		}
		for(i = n; i < fingers; i++){
			t->id[i] = i;
			if(n > 0){
				t->x[i] = t->x[n-1];
				t->y[i] = t->y[n-1];
			}
		}
		t->n = fingers;
	}
	if(debug)
		fprint(2, "[%.2ux %.2ux %.2ux %.2ux %.2ux %.2ux] "
			"alps pkt=%d x0=%d y0=%d x1=%d y1=%d n=%d b=%d\n",
			b[0], b[1], b[2], b[3], b[4], b[5],
			id, x0, y0, x1, y1, t->n, t->button);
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
	fprint(2, "usage: %s [-adp] [-D name=value] ...\n", argv0);
	exits("usage");
}

void
main(int argc, char **argv)
{
	int fd, i, n, w, z, x, y;
	uchar b[Pktlen];
	Touch t;
	Gesture g;

	ARGBEGIN{
	case 'a':
		forcealps = 1;
		break;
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

	/*
	 * Talk to the kernel mouse device directly via #m, not /dev, which a
	 * window system (rio) may have mounted over: synaptic mode and the raw
	 * packets are kernel-only, and the events must reach the kernel mouse
	 * so every reader (including rio) sees them.
	 */
	ctlfd = open("#m/mousectl", OWRITE);
	if(ctlfd < 0)
		sysfatal("open #m/mousectl: %r");
	if(forcealps){
		if(write(ctlfd, "alps", 4) < 0)
			sysfatal("enable alps mode: %r");
	} else if(write(ctlfd, "synaptic", 8) < 0)
		sysfatal("enable synaptic mode: %r");

	fd = open("#m/touchpadraw", OREAD);
	if(fd < 0)
		sysfatal("open #m/touchpadraw: %r");

	mousefd = open("#m/mousein", OWRITE);
	if(mousefd < 0)
		sysfatal("open #m/mousein: %r");

	memset(&g, 0, sizeof g);
	for(;;){
		n = read(fd, b, sizeof b);
		if(n < 0)
			sysfatal("read touchpadraw: %r");
		if(n < Pktlen)
			continue;

		if(proto == Punknown){
			if((b[0] & 0x48) == 0x48)
				proto = Palps;
			else if((b[0] & 0xc0) == 0x80)
				proto = Psynaptic;
			else if((b[0] & 0xc8) == 0x08 && !triedalps){
				if(write(ctlfd, "alps", 4) < 0)
					sysfatal("enable alps mode: %r");
				triedalps = 1;
				continue;
			} else
				continue;
			if(debug)
				fprint(2, "protocol %s\n",
					proto == Palps ? "alps" : "synaptics");
		}
		if(proto == Palps){
			if(!alpsdecode(b, &t))
				continue;
			gesture(&g, &t, mousefd);
			continue;
		}

		w = (b[3]&0x4)>>2 | (b[0]&0x4)>>1 | (b[0]&0x30)>>2;
		if(w == 3){			/* trackpoint pass-through */
			trackpoint(b);
			continue;
		}

		z = b[2];
		x = b[4] | (b[1]&0xf)<<8;
		if(b[3] & 0x10)
			x |= 1<<12;
		y = b[5] | (b[1]&0xf0)<<4;
		if(b[3] & 0x20)
			y |= 1<<12;

		memset(&t, 0, sizeof t);
		/*
		 * clickpad: the whole pad is one button, reported as the xor of
		 * byte 0 and byte 3 bit 0 (not byte 0's L/R bits, which a
		 * clickpad uses for other data).
		 */
		t.button = ((b[0] ^ b[3]) & 1) ? 1 : 0;
		if(z >= Zmin && w < Wpalm){
			/* finger count from w: 0 => 2 fingers, 1 => 3, else 1 */
			t.n = w==0 ? 2 : (w==1 ? 3 : 1);
			if(t.n > Maxcontacts)
				t.n = Maxcontacts;
			/*
			 * one position, no per-finger ids: place n contacts at
			 * the reported point with distinct ids so the engine
			 * can distinguish 2- from 3-finger gestures.  y is
			 * flipped so finger-up moves the cursor up.
			 */
			for(i = 0; i < t.n; i++){
				t.id[i] = i;
				t.x[i] = norm(x, Xmin, Xmax);
				t.y[i] = 0x7fffffff - norm(y, Ymin, Ymax);
			}
		}
		if(debug)
			fprint(2, "[%.2ux %.2ux %.2ux %.2ux %.2ux %.2ux] "
				"w=%d z=%d x=%d y=%d n=%d b=%d\n",
				b[0], b[1], b[2], b[3], b[4], b[5],
				w, z, x, y, t.n, t.button);
		gesture(&g, &t, mousefd);
	}
}
