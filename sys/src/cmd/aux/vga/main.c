#include <u.h>
#include <libc.h>
#include <bio.h>

#include "pci.h"
#include "vga.h"

Biobuf stdout;

static int iflag, lflag, pflag, rflag, wflag;
static int complete = 1;	/* every head asked for came up */

static char *dbname = "/lib/vgadb";
static char monitordb[128];

static void
dump(Vga* vga)
{
	Ctlr *ctlr;
	Attr *attr;
	int i;
	
	if(vga->mode)
		dbdumpmode(vga->mode);

	for(i = 0; i < vga->nhead; i++)
		Bprint(&stdout, "vga->head[%d]: %dx%d at %ld,%ld\n", i,
			vga->head[i].mode->x, vga->head[i].mode->y,
			vga->head[i].x, vga->head[i].y);

	for(attr = vga->attr; attr; attr = attr->next)
		Bprint(&stdout, "vga->attr: %s=%s\n", attr->attr, attr->val);

	for(ctlr = vga->link; ctlr; ctlr = ctlr->link){
		if(ctlr->dump == 0)
			continue;

		trace("%s->dump\n", ctlr->name);
		if(ctlr->flag && ctlr->flag != Fsnarf){
			printitem(ctlr->name, "flag");
			printflag(ctlr->flag);
			Bprint(&stdout, "\n");
		}
		(*ctlr->dump)(vga, ctlr);
		ctlr->flag |= Fdump;
	}

	for(i=0; i < nelem(vga->edid); i++){
		if(vga->edid[i] == nil)
			continue;
		printitem("edid", "display");
		Bprint(&stdout, "%d\n", i+1);
		printedid(vga->edid[i]);
	}

	Bprint(&stdout, "\n");
}

void
resyncinit(Vga* vga, Ctlr* ctlr, ulong on, ulong off)
{
	Ctlr *link;

	trace("%s->resyncinit on 0x%8.8luX off 0x%8.8luX\n",
		ctlr->name, on, off);

	for(link = vga->link; link; link = link->link){
		link->flag |= on;
		link->flag &= ~off;
		if(link == ctlr)
			continue;

		if(link->init == 0 || (link->flag & Finit) == 0)
			continue;
		link->flag &= ~Finit;
		trace("%s->init 0x%8.8luX\n", link->name, link->flag);
		(*link->init)(vga, link);
	}
}

void
sequencer(Vga* vga, int on)
{
	static uchar seq01;
	static int state = 1;
	char *s;

	if(on)
		s = "on";
	else
		s = "off";
	trace("sequencer->enter %s\n", s);
	if(on){
		if(vga)
			seq01 = vga->sequencer[0x01];
		if(state == 0){
			seq01 |= 0x01;
			vgaxo(Seqx, 0x01, seq01);
			vgaxo(Seqx, 0x00, 0x03);
		}
	}
	else{
		vgaxo(Seqx, 0x00, 0x01);
		seq01 = vgaxi(Seqx, 0x01);
		vgaxo(Seqx, 0x01, seq01|0x20);
	}
	state = on;
	trace("sequencer->leave %s\n", s);
}

static void
linear(Vga* vga)
{
	char buf[256];
	char *p;

	/*
	 * Set up for linear addressing: try to allocate the
	 * kernel memory map then read the base-address back.
	 * vga->linear is a compatibility hack.
	 */
	if(vga->linear == 0){
		vga->ctlr->flag &= ~Ulinear;
		return;
	}
	if(vga->ctlr->flag & Ulinear){
		/*
		 * If there's already an aperture don't bother trying
		 * to set up a new one.
		 */
		vgactlr("addr", buf);
		if(strtoul(buf, 0, 0)==0 && (buf[0]!='p' || buf[1]!=' ' || strtoul(buf+2, 0, 0)==0)){
			sprint(buf, "0x%lux 0x%lux", vga->apz ? vga->apz : vga->vmz, vga->vma);
			vgactlw("linear", buf);
			vgactlr("addr", buf);
		}
		trace("linear->addr %s\n", buf);
		/*
		 * old: addr 0x12345678
		 * new: addr p 0x12345678 v 0x82345678 size 0x123
		 */
		if(buf[0]=='p' && buf[1]==' '){
			vga->vmb = strtoull(buf+2, 0, 0);
			p = strstr(buf, "size");
			if(p)
				vga->apz = strtoul(p+4, 0, 0);
		}else
			vga->vmb = strtoull(buf, 0, 0);
	}
	else
		vgactlw("linear", "0");
}

/*
 * Find a mode the monitor itself says it can do.  Port is the display
 * number a head asked for, or zero to take any monitor's word for it.
 */
static Mode*
dbedidmode(Vga *vga, char *type, char *name, char *size, int port)
{
	char buf[32], *p;
	int i, x, y, z;
	Modelist *l;
	Mode *m;

	z = 32;
	x = y = 0;
	snprint(buf, sizeof(buf), "%s", size);
	if((p = strchr(buf, 'x')) != nil){
		*p++ = 0;
		x = atoi(buf);
		y = atoi(p);
		if((p = strchr(p, 'x')) != nil){
			*p++ = 0;
			z = atoi(p);
		}
	}

	for(i=0; i<nelem(vga->edid); i++){
		if(vga->edid[i] == nil || (port != 0 && i != port-1))
			continue;
		for(l = vga->edid[i]->modelist; l != nil; l = l->next)
			if(strcmp(l->name, name) == 0)
				goto found;
	}
	for(i=0; i<nelem(vga->edid); i++){
		if(vga->edid[i] == nil || (port != 0 && i != port-1))
			continue;
		for(l = vga->edid[i]->modelist; l != nil; l = l->next)
			if((x == 0 || l->x == x) && (y == 0 || l->y == y))
				goto found;
	}
	return nil;

found:
	m = alloc(sizeof(Mode));
	*m = *((Mode*)l);
	m->z = z;
	x = m->x;
	y = m->y;
	snprint(m->type, sizeof(m->type), "%s", type);
	snprint(m->size, sizeof(m->size), "%dx%dx%d", x, y, z);
	return m;
}

/*
 * A monitor whose description was handed to us in the environment
 * overrides the one in the database.
 */
static char*
dbfor(char *type)
{
	if(getenv(type) != nil)
		snprint(monitordb, sizeof monitordb, "/env/%s", type);
	else
		strecpy(monitordb, monitordb+sizeof monitordb, dbname);
	return monitordb;
}

/*
 * The connector a head lands on, worked out the way the driver does
 * it: the display attribute names it, lcd and vga have fixed ones.
 */
static int
headport(Mode *m)
{
	char *val;

	if((val = dbattr(m->attr, "display")) != nil)
		return atoi(val);
	if(dbattr(m->attr, "lcd") != nil)
		return 2;
	return 1;
}

/*
 * The lowest numbered connector with a monitor on it that no head is
 * using yet, so a head can be asked for without knowing the numbers.
 */
static int
nextdisplay(Vga *vga)
{
	int i, j;

	for(i = 1; i <= nelem(vga->edid); i++){
		if(vga->edid[i-1] == nil)
			continue;
		for(j = 0; j < vga->nhead; j++)
			if(headport(vga->head[j].mode) == i)
				break;
		if(j >= vga->nhead)
			return i;
	}
	return 0;
}

/*
 * The connector the monitor with this serial number is on.  Edid
 * carries the serial twice, as the string in the monitor descriptor
 * and as the number in the header; take either, since plenty of
 * monitors fill in only one of them.
 */
static int
serialdisplay(Vga *vga, char *serial)
{
	char buf[16];
	int i;

	for(i = 1; i <= nelem(vga->edid); i++){
		if(vga->edid[i-1] == nil)
			continue;
		if(strcmp(vga->edid[i-1]->serialstr, serial) == 0)
			return i;
		snprint(buf, sizeof buf, "%lud", vga->edid[i-1]->serial);
		if(strcmp(buf, serial) == 0)
			return i;
	}
	return 0;
}

/*
 * Whether one of the other heads has named this display, so that
 * head 0 can leave a monitor alone when it is spoken for.
 */
static int
spokenfor(Vga *vga, char **spec, int nspec, int display)
{
	char buf[256], *f[16], *p;
	int i, j, nf;

	for(i = 0; i < nspec; i++){
		strecpy(buf, buf+sizeof buf, spec[i]);
		nf = tokenize(buf, f, nelem(f));
		for(j = 0; j < nf; j++){
			if((p = strchr(f[j], '=')) == nil)
				continue;
			*p++ = 0;
			if(strcmp(f[j], "display") == 0 && atoi(p) == display)
				return 1;
			if(strcmp(f[j], "serial") == 0
			&& serialdisplay(vga, p) == display)
				return 1;
		}
	}
	return 0;
}

/*
 * The mode for the first head: from the first monitor that can show
 * it and that no other head has named, then from any that can.
 */
static Mode*
head0mode(Vga *vga, char *type, char *size, char **spec, int nspec)
{
	Mode *m;
	int i;

	m = nil;
	for(i = 1; m == nil && nspec > 0 && i <= nelem(vga->edid); i++)
		if(!spokenfor(vga, spec, nspec, i))
			m = dbedidmode(vga, type, type, size, i);
	if(m == nil)
		m = dbedidmode(vga, type, type, size, 0);
	return m;
}

static char*
seriallist(Vga *vga, char *buf, char *e)
{
	char *p;
	Edid *d;
	int i;

	p = buf;
	for(i = 1; i <= nelem(vga->edid); i++){
		if((d = vga->edid[i-1]) == nil)
			continue;
		p = seprint(p, e, "%s#%d=", p == buf ? "" : " ", i);
		if(d->serialstr[0] != 0)
			p = seprint(p, e, "%s", d->serialstr);
		else
			p = seprint(p, e, "%lud", d->serial);
	}
	if(p == buf)
		seprint(p, e, "none");
	return buf;
}

static char*
modelist(Vga *vga, int port, char *buf, char *e)
{
	Modelist *l;
	char *p;

	p = buf;
	if(port >= 1 && port <= nelem(vga->edid) && vga->edid[port-1] != nil)
		for(l = vga->edid[port-1]->modelist; l != nil; l = l->next)
			p = seprint(p, e, "%s%s", p == buf ? "" : " ", l->name);
	if(p == buf)
		seprint(p, e, "none");
	return buf;
}

static char*
displaylist(Vga *vga, char *buf, char *e)
{
	char *p;
	int i;

	p = buf;
	for(i = 1; i <= nelem(vga->edid); i++)
		if(vga->edid[i-1] != nil)
			p = seprint(p, e, "%s#%d", p == buf ? "" : " ", i);
	if(p == buf)
		seprint(p, e, "none");
	return buf;
}

static void
fixmode(Vga *vga, Mode *m)
{
	/*
	 * because vga programs shb/ehb (Crt02, Crt03) the same as
	 * shs/ehs (Crt04, Crt05), only shb/ehb is specified in vgadb
	 * meaning the horizontal sync pulse start and end position.
	 */
	if(m->shs == 0)
		m->shs = m->shb;
	if(m->ehs == 0)
		m->ehs = m->ehb;

	trace("vmf %d vmdf %d vf1 %lud vbw %lud\n",
		m->frequency, m->deffrequency, vga->f[1], m->videobw);
	if(m->frequency == 0 && m->videobw != 0 && vga->f[1] != 0){
		/*
		 * boost clock as much as possible subject
		 * to video and memory bandwidth constraints
		 */
		ulong bytes, freq, membw;
		double rr;

		freq = m->videobw;
		if(freq > vga->f[1])
			freq = vga->f[1];

		rr = (double)freq/(m->ht*m->vt);
		if(rr > 85.0)		/* >85Hz is ridiculous */
			rr = 85.0;

		bytes = (m->x*m->y*m->z)/8;
		membw = rr*bytes;
		if(vga->membw != 0 && membw > vga->membw){
			membw = vga->membw;
			rr = (double)membw/bytes;
		}

		freq = rr*(m->ht*m->vt);
		m->frequency = freq;

		trace("using frequency %lud rr %.2f membw %lud\n",
			freq, rr, membw);
	}
	else if(m->frequency == 0)
		m->frequency = m->deffrequency;
}

/*
 * Add a head from an attribute list: monitor=, size=, mode=,
 * display= and serial= say what is plugged in where, at=x,y where
 * its top left corner lands relative to the head before it.  All of
 * them are optional, so an empty list asks for the next monitor
 * nothing else is using, at defsize or else the mode its edid says
 * it prefers, alongside the last head.  Unnamed attributes are
 * passed on to the driver in the mode, so display= reaches it the
 * same way a vgadb entry's would.
 *
 * Returns why it could not, or nil.  A head that will not come up is
 * not worth losing the screen over: the monitor may simply not be
 * plugged in this time.
 */
static char*
addhead(Vga *vga, char *spec, char *deftype, char *defsize, int defz)
{
	static char err[256];
	char buf[256], sizeb[32], list[256], *f[16], *p, *type, *size, *name;
	int i, nf, display;
	Head *h, *prev;
	Attr *attr, *a;
	Mode *m;

	if(vga->nhead >= nelem(vga->head)){
		snprint(err, sizeof err, "head: no room for more than %d",
			nelem(vga->head));
		return err;
	}

	strecpy(buf, buf+sizeof buf, spec);
	nf = tokenize(buf, f, nelem(f));
	attr = nil;
	for(i = 0; i < nf; i++){
		if((p = strchr(f[i], '=')) == nil){
			snprint(err, sizeof err, "head: %s is not attr=value", f[i]);
			return err;
		}
		*p++ = 0;
		attr = mkattr(attr, f[i], "%s", p);
	}

	h = &vga->head[vga->nhead];
	h->x = h->y = 0;
	if((p = dbattr(attr, "at")) != nil){
		h->x = strtol(p, &p, 0);
		if(*p++ != ','){
			snprint(err, sizeof err, "head: bad origin");
			return err;
		}
		h->y = strtol(p, nil, 0);
	}
	else if(vga->nhead > 0){
		/* alongside the head before it */
		prev = &vga->head[vga->nhead-1];
		h->x = prev->x + prev->mode->x;
		h->y = prev->y;
	}

	if((type = dbattr(attr, "monitor")) == nil)
		type = deftype;
	if((name = dbattr(attr, "mode")) == nil)
		name = type;

	if((p = dbattr(attr, "display")) != nil)
		display = atoi(p);
	else{
		if((p = dbattr(attr, "serial")) != nil){
			if((display = serialdisplay(vga, p)) == 0){
				snprint(err, sizeof err,
					"head: no monitor with serial %s, serials are %s",
					p, seriallist(vga, list, list+sizeof list));
				return err;
			}
		}
		else if((display = nextdisplay(vga)) == 0){
			snprint(err, sizeof err,
				"head: no monitor to spare, displays are %s",
				displaylist(vga, list, list+sizeof list));
			return err;
		}
		attr = mkattr(attr, "display", "%d", display);
	}
	for(i = 0; i < vga->nhead; i++)
		if(headport(vga->head[i].mode) == display){
			snprint(err, sizeof err,
				"head: display #%d is already head %d", display, i);
			return err;
		}

	m = nil;
	if((size = dbattr(attr, "size")) == nil)
		size = defsize;	/* empty: whatever the monitor prefers */
	if(*size != 0){
		if((p = strchr(size, 'x')) == nil || strchr(p+1, 'x') == nil){
			snprint(sizeb, sizeof sizeb, "%sx%d", size, defz);
			size = sizeb;
		}
		m = dbmode(dbfor(type), type, size);
	}
	if(m == nil)
		m = dbedidmode(vga, type, name, size, display);
	if(m == nil){
		if(display < 1 || display > nelem(vga->edid)
		|| vga->edid[display-1] == nil)
			snprint(err, sizeof err,
				"head: no monitor on display #%d, displays are %s",
				display, displaylist(vga, list, list+sizeof list));
		else
			snprint(err, sizeof err, "head: display #%d does %s, not %s",
				display, modelist(vga, display, list, list+sizeof list),
				*size != 0 ? size : name);
		return err;
	}

	for(a = attr; a != nil; a = a->next){
		if(strcmp(a->attr, "monitor") == 0
		|| strcmp(a->attr, "mode") == 0
		|| strcmp(a->attr, "size") == 0
		|| strcmp(a->attr, "serial") == 0
		|| strcmp(a->attr, "at") == 0)
			continue;
		m->attr = mkattr(m->attr, a->attr, "%s", a->val);
	}

	h->mode = m;
	vga->nhead++;
	fixmode(vga, m);

	trace("head %d: display #%d %s at %ld,%ld\n",
		vga->nhead-1, display, m->size, h->x, h->y);
	return nil;
}

/*
 * The connectors that have something plugged into them, as the card
 * can tell without reading any edid.
 */
static ulong
livemask(Vga *vga)
{
	Ctlr *ctlr;
	ulong m;

	m = ~0UL;
	for(ctlr = vga->link; ctlr; ctlr = ctlr->link)
		if(ctlr->hotplug != nil)
			m = (*ctlr->hotplug)(vga, ctlr);
	return m;
}

/*
 * Wait for the monitors that were asked for and did not turn up,
 * and set the screen up again when one of them does.  A fresh vga
 * does that rather than this one going round twice: the drivers
 * snarf the hardware once and are not written to be run through
 * again.  It gives up as soon as a reload says everything came up.
 *
 * A monitor going away is not interesting: the screen it was part
 * of is still the screen, and taking it apart and putting it back
 * as a kvm is switched to and fro would only shuffle the windows
 * around.  So only a connector that has come alive counts, and the
 * mask has to hold still for a poll before it is believed.
 */
static void
watch(Vga *vga, char **argv)
{
	enum { Ntries = 3 };	/* attempts at one arrival */
	ulong now, was, last;
	Waitmsg *w;
	char *p;
	int srv, tries;

	if((was = livemask(vga)) == ~0UL){
		fprint(2, "%s: cannot watch for monitors on this card\n", argv0);
		return;
	}

	/*
	 * One watcher is enough.  Two of them reload at the same
	 * moment and fight over the i2c lines, and then neither can
	 * read an edid off anything.  The name goes away when the
	 * last process holding it exits, and the reloads below drop
	 * it as they exec, so they do not start watchers of their
	 * own and the -w they were given is harmless.
	 */
	if((srv = create("/srv/vgawatch", OWRITE|ORCLOSE|OCEXEC|OEXCL, 0600)) < 0){
		trace("watch: already watching: %r\n");
		return;
	}

	p = argv[0];
	if(*p != '/')
		p = smprint("/bin/%s", p);

	switch(rfork(RFPROC|RFFDG|RFNOTEG|RFNOWAIT)){
	case -1:
		fprint(2, "%s: cannot fork to watch: %r\n", argv0);
		close(srv);
		return;
	default:
		return;
	case 0:
		break;
	}

	for(last = was, tries = 0;;){
		sleep(2000);
		if((now = livemask(vga)) != last){
			last = now;	/* still moving; let it settle */
			continue;
		}
		if((now & ~was) == 0){
			was = now;	/* nothing new, only losses */
			tries = 0;
			continue;
		}
		/*
		 * A connector asserts hot plug detect before it will
		 * answer for its edid, so give it a moment, and longer
		 * each time it turns out not to have been long enough.
		 */
		sleep(1000 << tries);
		/*
		 * Run it in a child rather than becoming it, so that a
		 * reload which cannot do anything -- every monitor
		 * unplugged, say -- does not take the watcher with it.
		 */
		switch(fork()){
		case -1:
			continue;
		case 0:
			exec(p, argv);
			fprint(2, "%s: cannot exec %s: %r\n", argv0, p);
			exits("exec");
		}
		w = wait();
		if(w != nil && w->msg[0] == 0){
			free(w);
			exits(nil);	/* it all came up */
		}
		free(w);
		/*
		 * It did not.  The monitor may just have been slow to
		 * answer for its edid, so try again before taking this
		 * arrival as dealt with; but it may as easily be a head
		 * asked for that is not there, and setting the mode
		 * over and over would be worse than waiting.
		 */
		if(++tries < Ntries)
			continue;
		was = last = livemask(vga);
		tries = 0;
	}
}

char*
chanstr[32+1] = {
[1]	"k1",
[2]	"k2",
[4]	"k4",
[8]	"m8",
[16]	"r5g6b5",
[24]	"r8g8b8",
[32]	"x8r8g8b8",
};

static void
usage(void)
{
	fprint(2, "usage: aux/vga [ -BcdilpvVw ] [ -b bios-id ] [ -m monitor ] [ -x db ] [ -t tilt ] [ -0 head ] [ -H head ] ... [ mode [ virtualsize ] ]\n");
	exits("usage");
}

void
main(int argc, char** argv)
{
	char *bios, buf[256], sizeb[256], *p, *vsize, *psize, *tilt;
	char *type, *vtype, *hspec[Nhead], *h0spec, **oargv;
	int virtual, len, nhspec, i, z;
	long ox, oy;
	Ctlr *ctlr;
	Head *h;
	Vga *vga;

	fmtinstall('H', encodefmt);
	Binit(&stdout, 1, OWRITE);

	tilt = getenv("tiltscreen");
	bios = getenv("vgactlr");
	if((type = getenv("monitor")) == nil)
		type = "vga";
	psize = vsize = "640x480x8";
	nhspec = 0;
	h0spec = nil;
	oargv = argv;

	ARGBEGIN{
	default:
		usage();
		break;
	case '0':
		h0spec = EARGF(usage());
		break;
	case 'b':
		bios = EARGF(usage());
		break;
	case 'B':
		dumpbios(0x10000);
		exits(0);
	case 'c':
		cflag = 1;
		break;
	case 'd':
		dflag = 1;
		break;
	case 'H':
		if(nhspec >= nelem(hspec))
			usage();
		hspec[nhspec++] = EARGF(usage());
		break;
	case 'i':
		iflag = 1;
		break;
	case 'l':
		lflag = 1;
		break;
	case 'm':
		type = EARGF(usage());
		break;
	case 'p':
		pflag = 1;
		break;
	case 'r':
		/*
		 * rflag > 1 means "leave me alone, I know what I'm doing."
		 */
		rflag++;
		break;
	case 't':
		tilt = EARGF(usage());
		break;
	case 'v':
		vflag = 1;
		break;
	case 'w':
		wflag = 1;
		break;
	case 'V':
		vflag = 1;
		Vflag = 1;
		break;
	case 'x':
		dbname = EARGF(usage());
		break;
	}ARGEND

	virtual = 0;
	switch(argc){
	default:
		usage();
		break;
	case 1:
		vsize = psize = argv[0];
		break;
	case 2:
		psize = argv[0];
		vsize = argv[1];
		virtual = 1;
		break;
	case 0:
		break;
	}

	if(lflag && strcmp(vsize, "text") == 0){
		vesatextmode();
		vgactlw("textmode", "");
		exits(0);
	}

	vga = alloc(sizeof(Vga));
	if(bios){
		if((vga->offset = strtol(bios, &p, 0)) == 0 || *p++ != '=')
			error("main: bad BIOS string format - %s\n", bios);
		len = strlen(p);
		vga->bios = alloc(len+1);
		strncpy(vga->bios, p, len);
		trace("main->BIOS %s\n", bios);
	}

	/*
	 * Try to identify the VGA card and grab
	 * registers.  Print them out if requested.
	 * If monitor=vesa or our vga controller can't be found
	 * in vgadb, try vesa modes; failing that, try vga.
	 */
	if(strcmp(type, "vesa") == 0 || dbctlr(dbname, vga) == 0 ||
	    vga->ctlr == 0)
		if(dbvesa(vga) == 0 || vga->ctlr == 0){
			Bprint(&stdout, "%s: controller not in %s, not vesa\n",
				argv0, dbname);
			dumpbios(256);
			type = "vga";
			vsize = psize = "640x480x1";
			virtual = 0;
			vga->ctlr = &generic;
			vga->link = &generic;
		}

	trace("main->snarf\n");
	for(ctlr = vga->link; ctlr; ctlr = ctlr->link){
		if(ctlr->snarf == 0)
			continue;
		trace("%s->snarf\n", ctlr->name);
		(*ctlr->snarf)(vga, ctlr);
	}

	if(pflag)
		dump(vga);

	for(ctlr = vga->link; ctlr; ctlr = ctlr->link)
		if(ctlr->flag & Ferror)
			error("%r\n");

	if(iflag || lflag){
		if((nhspec > 0 || h0spec != nil) && vga->vesa)
			error("vesa cannot drive more than one head\n");

		/*
		 * The mode on the command line drives head 0, on the
		 * first monitor that can show it; -0 says which monitor
		 * that is when it matters.  -H adds the rest around it.
		 */
		z = 32;
		if((p = strchr(psize, 'x')) != nil && (p = strchr(p+1, 'x')) != nil)
			z = atoi(p+1);
		if(h0spec != nil){
			if((p = addhead(vga, h0spec, type, psize, z)) != nil){
				/*
				 * Losing the monitor head 0 asked for is no
				 * reason to have no screen at all.
				 */
				fprint(2, "%s: %s\n", argv0, p);
				h0spec = nil;
				complete = 0;
			}else
				vga->mode = vga->head[0].mode;
		}
		if(h0spec == nil){
			if(vga->vesa){
				strcpy(monitordb, "vesa bios");
				vga->mode = dbvesamode(vga, psize);
			}else {
				vga->mode = dbmode(dbfor(type), type, psize);
				if(vga->mode == nil)
					vga->mode = head0mode(vga, type, psize,
						hspec, nhspec);
				if(vga->mode == nil){
					/*
					 * Nothing attached can show the mode
					 * that was asked for.  A monitor's own
					 * idea of one beats no screen at all,
					 * as long as it is said out loud.
					 */
					snprint(buf, sizeof buf, "0x0x%d", z);
					vga->mode = head0mode(vga, type, buf,
						hspec, nhspec);
					if(vga->mode != nil){
						fprint(2, "%s: no monitor does %s, using %s\n",
							argv0, psize, vga->mode->size);
						complete = 0;
					}
				}
			}
			if(vga->mode == nil){
				for(i = 0; i < nelem(vga->edid); i++)
					if(vga->edid[i] != nil)
						break;
				if(i == nelem(vga->edid))
					error("main: no monitors attached\n");
				error("main: %s@%s not in %s\n", type, psize, monitordb);
			}
			fixmode(vga, vga->mode);
			vga->head[0].mode = vga->mode;
			vga->head[0].x = 0;
			vga->head[0].y = 0;
			vga->nhead = 1;
		}
		for(i = 0; i < nhspec; i++)
			if((p = addhead(vga, hspec[i], type, "", vga->mode->z)) != nil){
				fprint(2, "%s: %s\n", argv0, p);
				complete = 0;
			}

		/*
		 * Origins are relative, so a head may have been put above
		 * or to the left of head 0.  Slide them all back into a
		 * screen whose top left corner is 0,0.
		 */
		ox = oy = 0;
		for(i = 0; i < vga->nhead; i++){
			if(vga->head[i].x < ox)
				ox = vga->head[i].x;
			if(vga->head[i].y < oy)
				oy = vga->head[i].y;
		}
		for(i = 0; i < vga->nhead; i++){
			vga->head[i].x -= ox;
			vga->head[i].y -= oy;
		}

		if(virtual){
			if((p = strchr(vsize, 'x')) == nil)
				error("bad virtual size %s\n", vsize);
			vga->virtx = atoi(vsize);
			vga->virty = atoi(p+1);
			if(vga->virtx < vga->mode->x || vga->virty < vga->mode->y)
				error("virtual size smaller than physical size\n");
		}
		else{
			vga->virtx = vga->mode->x;
			vga->virty = vga->mode->y;
		}

		/* the screen has to hold every head */
		for(i = 0; i < vga->nhead; i++){
			h = &vga->head[i];
			if(virtual && (h->x + h->mode->x > vga->virtx
			|| h->y + h->mode->y > vga->virty))
				error("virtual size smaller than head %d\n", i);
			if(vga->virtx < h->x + h->mode->x)
				vga->virtx = h->x + h->mode->x;
			if(vga->virty < h->y + h->mode->y)
				vga->virty = h->y + h->mode->y;
		}

		for(ctlr = vga->link; ctlr; ctlr = ctlr->link){
			if(ctlr->options == 0)
				continue;
			trace("%s->options\n", ctlr->name);
			(*ctlr->options)(vga, ctlr);
		}

		/*
		 * skip init for vesa - vesa will do the registers for us
		 */
		if(!vga->vesa)
		for(ctlr = vga->link; ctlr; ctlr = ctlr->link){
			if(ctlr->init == 0)
				continue;
			trace("%s->init\n", ctlr->name);
			(*ctlr->init)(vga, ctlr);
		}

		if(strcmp(vga->mode->chan, "") == 0){
			if(vga->mode->z < nelem(chanstr) && chanstr[vga->mode->z])
				strcpy(vga->mode->chan, chanstr[vga->mode->z]);
			else
				error("%s: unknown channel type to use for depth %d\n", vga->ctlr->name, vga->mode->z);
		}

		if(iflag || pflag)
			dump(vga);

		if(lflag){
			trace("main->load\n");
			if(vga->vmz && (vga->virtx*vga->virty*vga->mode->z)/8 > vga->vmz)
				error("%s: not enough video memory - %lud\n",
					vga->ctlr->name, vga->vmz);

			if(vga->ctlr->type)
				vtype = vga->ctlr->type;
			else if(p = strchr(vga->ctlr->name, '-')){
				strncpy(buf, vga->ctlr->name, p - vga->ctlr->name);
				buf[p - vga->ctlr->name] = 0;
				vtype = buf;
			}
			else
				vtype = vga->ctlr->name;

			/*
			 * VESA must be set up before linear.
			 * Set type to vesa for linear.
			 */
			if(vga->vesa){
				vesa.load(vga, vga->vesa);
				if(vga->vesa->flag&Ferror)
					error("vesa load error\n");
				vgactlw("type", vesa.name);
			} else
				vgactlw("type", vtype);

			/*
			 * The new draw device needs linear mode set
			 * before size.
			 */
			linear(vga);

			/*
			 * Linear is over so switch to other driver for
			 * acceleration.
			 */
			if(vga->vesa && strcmp(vesa.name, vtype))
				vgactlw("type", vtype);

			sprint(buf, "%ludx%ludx%d %s",
				vga->virtx, vga->virty,
				vga->mode->z, vga->mode->chan);
			if(rflag){
				vgactlr("size", sizeb);
				if(rflag < 2 && strcmp(buf, sizeb) != 0)
					error("bad refresh: %s != %s\n",
						buf, sizeb);
			}
			else
				vgactlw("size", buf);

			/*
			 * No fiddling with registers if VESA set 
			 * things up already.  Sorry.
			 */
			if(!vga->vesa){
				/*
				 * Turn off the display during the load.
				 */
				sequencer(vga, 0);
	
				for(ctlr = vga->link; ctlr; ctlr = ctlr->link){
					if(ctlr->load == 0 || ctlr == &vesa)
						continue;
					trace("%s->load\n", ctlr->name);
					(*ctlr->load)(vga, ctlr);
				}
	
				sequencer(vga, 1);
			}

			vgactlw("drawinit", "");

			if(vga->hwgc == 0 || cflag)
				vgactlw("hwgc", "soft");
			else
				vgactlw("hwgc", vga->hwgc->name);

			if(vga->nhead == 1
			&& (vga->virtx != vga->mode->x || vga->virty != vga->mode->y)){
				sprint(buf, "%dx%d", vga->mode->x, vga->mode->y);
				vgactlw("actualsize", buf);
			}

			if(tilt != nil && *tilt != '\0')
				vgactlw("tilt", tilt);

			if(pflag)
				dump(vga);

			if(wflag && !complete)
				watch(vga, oargv);
		}
	}

	trace("main->exits\n");
	exits(complete ? nil : "incomplete");
}
