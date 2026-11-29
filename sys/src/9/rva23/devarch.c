/*
 * #P/cputype, shutdown and timing.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "../port/error.h"
#include "riscv64.h"

#include <ctype.h>

enum {
	Qdir = 0,
	Qbase,

	Qmax = 16,
};

typedef long Rdwrfn(Chan*, void*, long, vlong);
extern Socmod* knownsoc[];
Socmod *socmod;

static void archinit(void);

static Rdwrfn *readfn[Qmax];
static Rdwrfn *writefn[Qmax];

static Dirtab archdir[Qmax] = {
	".",		{ Qdir, 0, QTDIR },	0,	0555,
};
Lock archwlock;	/* the lock is only for changing archdir */
int narchdir = Qbase;

extern Dev archdevtab;

/*
 * Add a file to the #P listing.  Once added, you can't delete it.
 * You can't add a file with the same name as one already there,
 * and you get a pointer to the Dirtab entry so you can do things
 * like change the Qid version.  Changing the Qid path is disallowed.
 */
Dirtab*
addarchfile(char *name, int perm, Rdwrfn *rdfn, Rdwrfn *wrfn)
{
	int i;
	Dirtab d;
	Dirtab *dp;

	memset(&d, 0, sizeof d);
	strcpy(d.name, name);
	d.perm = perm;

	lock(&archwlock);
	if(narchdir >= Qmax){
		unlock(&archwlock);
		return nil;
	}

	for(i=0; i<narchdir; i++)
		if(strcmp(archdir[i].name, name) == 0){
			unlock(&archwlock);
			return nil;
		}

	d.qid.path = narchdir;
	archdir[narchdir] = d;
	readfn[narchdir] = rdfn;
	writefn[narchdir] = wrfn;
	dp = &archdir[narchdir++];
	unlock(&archwlock);
	return dp;
}

static Chan*
archattach(char* spec)
{
	return devattach(archdevtab.dc, spec);
}

Walkqid*
archwalk(Chan* c, Chan *nc, char** name, int nname)
{
	return devwalk(c, nc, name, nname, archdir, narchdir, devgen);
}

static int
archstat(Chan* c, uchar* dp, int n)
{
	return devstat(c, dp, n, archdir, narchdir, devgen);
}

static Chan*
archopen(Chan* c, int omode)
{
	return devopen(c, omode, archdir, narchdir, devgen);
}

static void
archclose(Chan*)
{
}

enum
{
	Linelen= 31,
};

static long
archread(Chan *c, void *a, long n, vlong offset)
{
	Rdwrfn *fn;

	switch((ulong)c->qid.path){

	case Qdir:
		return devdirread(c, a, n, archdir, narchdir, devgen);
	default:
		if(c->qid.path < narchdir && (fn = readfn[c->qid.path]))
			return fn(c, a, n, offset);
		error(Eperm);
	}
}

static long
archwrite(Chan *c, void *a, long n, vlong offset)
{
	Rdwrfn *fn;

	switch((ulong)c->qid.path){
	default:
		if(c->qid.path < narchdir && (fn = writefn[c->qid.path]))
			return fn(c, a, n, offset);
		error(Eperm);
	}
}

Dev archdevtab = {
	'P',
	"arch",

	devreset,
	archinit,
	devshutdown,
	archattach,
	archwalk,
	archstat,
	archopen,
	devcreate,
	archclose,
	archread,
	devbread,
	archwrite,
	devbwrite,
	devremove,
	devwstat,
};

void
nop(void)				/* unused */
{
}

vlong
vlabs(vlong vl)				/* unused */
{
	return vl >= 0? vl: -vl;
}

static char vendor[19], arch[19], impid[19];
static char cpuid[sizeof(vendor)+sizeof(arch)+sizeof(impid)];
static char cputype[150];

static long
cputyperead(Chan*, void *a, long n, vlong off)
{
	return readstr(off, a, n, cputype);
}

static long
cpuidread(Chan*, void *a, long n, vlong off)
{
	return readstr(off, a, n, cpuid);
}

static ulong exts[] = {
	0, 1, 2, 3, 4, 5, 6, 7, 8, 0x10,
	HSM,
	's'<<16|'P'<<8|'I',		/* sPI */
	'R'<<24|'F'<<16|'N'<<8|'C',	/* RFNC */
	SRST,
};

static void
sbiext(ulong ext)
{
	char c;

	if (sbiprobeext(ext) == 0)
		return;
	if (ext < 256)
		print(" %#lux", ext);
	else {
		print(" ");
		for (; ext > 0; ext <<= 8) {
			c = ext >> 24;
			if (c && isprint(c))
				print("%c", c);
		}
	}
}

static void
sbiinit(void)
{
	int i;

	if (!bootmachmode && !nosbi) {
		soc.havesbihsm  = sbiprobeext(HSM) != 0;
		soc.havesbisrst = sbiprobeext(SRST) != 0;
		if (!soc.newmach)
			return;
		print("sbi extensions present:");
		for (i = 0; i < nelem(exts); i++)
			sbiext(exts[i]);
		print("\n");
	}
}

static long
pmctlwrite(Chan*, void *a, long n, vlong)
{
	Cmdbuf *cb;

	cb = parsecmd(a, n);
	if(waserror()){
		free(cb);
		nexterror();
	}
	if(cb->nf >= 2 && strcmp(cb->f[0], "power") == 0
	   && strcmp(cb->f[1], "off") == 0){
		print("powering off\n");
		poweroff();
	}
	error(Ebadctl);
}

static long
dtbread(Chan*, void *a, long n, vlong off)
{
	uchar *p;
	long tot;

	tot = dtbblob(&p);
	if(tot < 0)
		error("no dtb");
	if(off >= tot)
		return 0;
	if(off + n > tot)
		n = tot - off;
	memmove(a, p + off, n);
	return n;
}

static long
archctlread(Chan*, void *a, long n, vlong off)
{
	char buf[128];

	if(socmod == nil)
		snprint(buf, sizeof buf, "soc none\n");
	else
		snprint(buf, sizeof buf, "soc %s %s\n", socmod->id, socmod->compat);
	return readstr(off, a, n, buf);
}

static void
archinit(void)
{
	Socmod **p;

	snprint(vendor, sizeof(vendor), "0x%016ullx", sbigetmvendorid());
	snprint(arch, sizeof(arch), "0x%016ullx", sbigetmarchid());
	snprint(impid, sizeof(impid), "0x%016ullx", sbigetmimpid());
	snprint(cpuid, sizeof(cpuid), "%s %s %s", vendor, arch, impid);
	/* cputype is a bit un-plan9-like for /dev, it has English words in it */
	snprint(cputype, sizeof(cputype), "riscv64 %ud\next %s\nidle %s %ssending IPIs over %lld ns\nvendor %s arch %s impid %s\n", m->cpumhz, "wfi", soc.idlewake? "": "not ", "hi",  (uvlong)0, vendor, arch, impid);
	addarchfile("cputype", 0444, cputyperead, nil);
	addarchfile("cpuid", 0444, cpuidread, nil);
	addarchfile("pmctl", 0220, nil, pmctlwrite);
	addarchfile("archctl", 0444, archctlread, nil);
	addarchfile("dtb", 0444, dtbread, nil);
	sbiinit();

	for(p = knownsoc; *p != nil; p++)
		if(dtbsocmatch((*p)->compat)
		&& ((*p)->model == nil || dtbmodelmatch((*p)->model))){
			socmod = *p;
			break;
		}
	if(socmod != nil){
		print("soc: %s\n", socmod->id);
		if(socmod->init != nil)
			socmod->init();
	}
}

static void
cacheflush(void){
	print("cacheflush\n");
	panic("cacheflush");
}

static void
halt(void)
{
	print("halt\n");
	panic("halt");

}
/*
 * attempt to reset the whole system.
 * failing that, just hang.
 */
void
archreset(void)
{
	iprint("archreset...");
	cacheflush();
	spllo();
	delay(20);
	if (m->machno == 0 && prstackmax)
		prstackmax();
	delay(20);
iprint("arch-specific reset...");
	if(socmod != nil && socmod->reset != nil)
		socmod->reset();
	if (!nosbi && m->machno == 0) {
		if (soc.havesbisrst) {
			iprint("sbi cold reboot...");
			delay(20);
			sbireset(SRSTCOLD, 0);
			sbireset(SRSTWARM, 0);
			/* shouldn't get here */
		}
		iprint("trying sbi shutdown.\n");
		delay(20);
		sbishutdown();			/* shuts down all cpus */
	}
	iprint("last resort for reset: into wfi.\n");
	delay(20);
	for (;;)
		halt();
}

static void
haltsys(void)
{
	panic("mpshutdown: cpu%d: %d active cpus", m->machno, sys->nonline);
#ifdef xxx
	int i;

	devtabshutdown();
	splhi();

	/* paranoia: wait for other cpus */
	for (i = 100; i > 0 && sys->nonline > 1; i--) {
		iprint(" %d", sys->nonline);
		delay(100);
	}
	/* we can now use the uniprocessor reset */
	archreset();
	notreached();
#endif
}

/*
 * secondary cpus should all idle (here or in shutdown, called from reboot).
 * for a true shutdown, reset and boot, cpu 0 should then reset itself or the
 * system as a whole.  if plan 9 is rebooting (loading a new kernel and
 * starting it), cpu 0 needs to keep running to do that work, so we return
 * in that case only.
 *
 * we assume shutdown has previously been called on this cpu.
 */
void
mpshutdown(void)
{
	//void (*tramp)(Reboot *);

		panic("implement all this mpshutdown jazz");
#ifdef xxx
	if(m->machno == 0) {
		static QLock mpshutdownlock;

		qlock(&mpshutdownlock);
		/* we are the first proc on cpu0 to begin shutdown */
		if(!active.rebooting) {
			haltsys();
			notreached();
		}
	} else {
		/*
		 * we're secondary, we should go into sys->reboottramp to enter
		 * wfi.  if idling, sys->Reboot won't be set and that's okay.
		 */
		cacheflush();
		mmulowidmap();			/* disables user mapping too */
		usephysdevaddrs();

		/* await populated sys->Reboot */
		/* secstall is cleared by schedcpus, settrampargs from reboot */
		while (sys->secstall == RBFLAGSET)
			coherence();
		//tramp = (void (*)(Reboot *))PADDR(sys->reboottramp);
		//(*tramp)(&sys->Reboot);
		panic("mpshutdown FIXME");
	}
#endif
}
