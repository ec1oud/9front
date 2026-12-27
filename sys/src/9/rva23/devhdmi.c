/*
 * #v: the display, in the shape the pc's aux/vga and scripts expect.
 *
 *	#v/vgactl	read: type, size, mode, blank, frames, brightness
 *			write: size <w>x<h>x<d> [chan]	a mode from the EDID
 *			       mode <w> <h> <kHz> <hfp> <hs> <hbp> <vfp> <vs> <vbp>
 *			       blank on|off
 *			       brightness <percent>
 *			       tilt none|left|inverted|right
 *			       drawinit		accepted, nothing to do
 *	#v/edid		the monitor's EDID block, if it could be read
 *	#v/modes	the modes the EDID lists, one per line, with the
 *			vgactl command that selects each
 *
 * Mode tables belong in userspace (/lib/vgadb); the kernel only knows how
 * to program a timing it is handed.  The board's display driver registers
 * a Screenops so this file does not need to know which SoC it is on.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "../port/error.h"

#define	Image	IMAGE
#include <draw.h>
#include <memdraw.h>
#include <cursor.h>
#include "screen.h"

enum {
	Qdir,
	Qvgactl,
	Qedid,
	Qmodes,
};

static Dirtab vgadir[] = {
	".",		{ Qdir, 0, QTDIR },	0,	0550,
	"vgactl",	{ Qvgactl, 0 },		0,	0660,
	"edid",		{ Qedid, 0 },		0,	0444,
	"modes",	{ Qmodes, 0 },		0,	0444,
};

enum {
	CMsize,
	CMmode,
	CMblank,
	CMbrightness,
	CMdrawinit,
	CMtilt,
};

static Cmdtab vgactlmsg[] = {
	CMsize,		"size",		0,
	CMmode,		"mode",		0,
	CMblank,	"blank",	2,
	CMbrightness,	"brightness",	2,
	CMdrawinit,	"drawinit",	1,
	CMtilt,		"tilt",		2,
};

static Chan*
vgaattach(char *spec)
{
	if(gscreen == nil || screenops == nil)
		error(Enonexist);
	return devattach('v', spec);
}

static Walkqid*
vgawalk(Chan *c, Chan *nc, char **name, int nname)
{
	return devwalk(c, nc, name, nname, vgadir, nelem(vgadir), devgen);
}

static int
vgastat(Chan *c, uchar *dp, int n)
{
	return devstat(c, dp, n, vgadir, nelem(vgadir), devgen);
}

static Chan*
vgaopen(Chan *c, int omode)
{
	return devopen(c, omode, vgadir, nelem(vgadir), devgen);
}

static void
vgaclose(Chan*)
{
}

static int
sametiming(Mode *a, Mode *b)
{
	return a->clock == b->clock && a->w == b->w && a->h == b->h
		&& a->hfp == b->hfp && a->hs == b->hs && a->hbp == b->hbp
		&& a->vfp == b->vfp && a->vs == b->vs && a->vbp == b->vbp;
}

/* the refresh a timing produces, for the human-readable column */
static int
refresh(Mode *m)
{
	vlong h, v;

	h = (vlong)m->w + m->hfp + m->hs + m->hbp;
	v = (vlong)m->h + m->vfp + m->vs + m->vbp;
	if(h <= 0 || v <= 0)
		return 0;
	return ((vlong)m->clock*1000 + h*v/2) / (h*v);
}

static long
vgaread(Chan *c, void *a, long n, vlong off)
{
	char *s, *p, *e, chbuf[30];
	uchar edid[256];
	Mode modes[16], *m;
	int i, j, nm;

	switch((ulong)c->qid.path){
	case Qdir:
		return devdirread(c, a, n, vgadir, nelem(vgadir), devgen);
	case Qedid:
		if((nm = screenops->edid(edid, sizeof edid)) < 0)
			error(Eio);
		if(off >= nm)
			return 0;
		if(off + n > nm)
			n = nm - off;
		memmove(a, edid + off, n);
		return n;
	case Qmodes:
		s = smalloc(READSTR);
		if(waserror()){
			free(s);
			nexterror();
		}
		p = s;
		e = s + READSTR;
		nm = screenops->modes(modes, nelem(modes));
		for(i = 0; i < nm; i++){
			for(j = 0; j < i; j++)
				if(sametiming(&modes[i], &modes[j]))
					break;
			if(j < i)
				continue;
			p = seprint(p, e, "%dx%d@%d\tmode %d %d %d %d %d %d %d %d %d\n",
				modes[i].w, modes[i].h, refresh(&modes[i]),
				modes[i].w, modes[i].h, modes[i].clock,
				modes[i].hfp, modes[i].hs, modes[i].hbp,
				modes[i].vfp, modes[i].vs, modes[i].vbp);
		}
		USED(p);
		n = readstr(off, a, n, s);
		poperror();
		free(s);
		return n;
	case Qvgactl:
		s = smalloc(READSTR);
		if(waserror()){
			free(s);
			nexterror();
		}
		p = s;
		e = s + READSTR;
		p = seprint(p, e, "type %s\n", screenops->type);
		if(gscreen != nil)
			p = seprint(p, e, "size %dx%dx%d %s\n", Dx(gscreen->r), Dy(gscreen->r),
				gscreen->depth, chantostr(chbuf, gscreen->chan));
		if((m = screenops->curmode()) != nil && m->clock != 0)
			p = seprint(p, e, "mode %d %d %d %d %d %d %d %d %d\n",
				m->w, m->h, m->clock, m->hfp, m->hs, m->hbp, m->vfp, m->vs, m->vbp);
		p = seprint(p, e, "tilt %s\n", tiltstr[screentilt()]);
		if(screenops->blanked != nil)
			p = seprint(p, e, "blank %s\n", screenops->blanked()? "on": "off");
		if(screenops->brightness != nil)
			p = seprint(p, e, "brightness %d\n", screenops->brightness(0));
		if(screenops->frames != nil)
			p = seprint(p, e, "frames %lud\n", screenops->frames());
		p = seprint(p, e, "softscreen on\n");
		USED(p);
		n = readstr(off, a, n, s);
		poperror();
		free(s);
		return n;
	}
	error(Egreg);
}

static void
setmode(Mode *m)
{
	char *err;

	qlock(&drawlock);
	if(waserror()){
		qunlock(&drawlock);
		nexterror();
	}
	if((err = screenops->setmode(m)) != nil)
		error(err);
	poperror();
	qunlock(&drawlock);
}

static long
vgawrite(Chan *c, void *a, long n, vlong)
{
	Cmdbuf *cb;
	Cmdtab *ct;
	Mode m, list[16];
	char *p;
	int i, w, h, nm;
	ulong z;

	if((ulong)c->qid.path != Qvgactl)
		error(Eperm);
	cb = parsecmd(a, n);
	if(waserror()){
		free(cb);
		nexterror();
	}
	ct = lookupcmd(cb, vgactlmsg, nelem(vgactlmsg));
	switch(ct->index){
	case CMsize:
		if(cb->nf < 2)
			error(Ebadarg);
		w = strtoul(cb->f[1], &p, 0);
		h = *p == 'x'? strtoul(p+1, &p, 0): 0;
		if(*p == 'x' && strtoul(p+1, nil, 0) != 32)
			error("only 32 bits per pixel");
		nm = screenops->modes(list, nelem(list));
		for(i = 0; i < nm; i++)
			if(list[i].w == w && list[i].h == h)
				break;
		if(i == nm)
			error("not among the EDID's modes; give the timing with mode");
		setmode(&list[i]);
		break;
	case CMmode:
		if(cb->nf != 10)
			error("usage: mode width height kHz hfp hsync hbp vfp vsync vbp");
		m.w = strtol(cb->f[1], nil, 0);
		m.h = strtol(cb->f[2], nil, 0);
		m.clock = strtol(cb->f[3], nil, 0);
		m.hfp = strtol(cb->f[4], nil, 0);
		m.hs = strtol(cb->f[5], nil, 0);
		m.hbp = strtol(cb->f[6], nil, 0);
		m.vfp = strtol(cb->f[7], nil, 0);
		m.vs = strtol(cb->f[8], nil, 0);
		m.vbp = strtol(cb->f[9], nil, 0);
		setmode(&m);
		break;
	case CMblank:
		if(screenops->blank == nil)
			error("blank not supported");
		if(cistrcmp(cb->f[1], "on") == 0)
			screenops->blank(1);
		else if(cistrcmp(cb->f[1], "off") == 0)
			screenops->blank(0);
		else
			error(Ebadarg);
		break;
	case CMbrightness:
		if(screenops->brightness == nil)
			error("no brightness control");
		z = strtoul(cb->f[1], &p, 0);
		if(*p || z < 1 || z > 100)
			error(Ebadarg);
		screenops->brightness(z);
		break;
	case CMdrawinit:
		break;
	case CMtilt:
		qlock(&drawlock);
		if(waserror()){
			qunlock(&drawlock);
			nexterror();
		}
		if((p = screensettilt(cb->f[1])) != nil)
			error(p);
		poperror();
		qunlock(&drawlock);
		break;
	}
	poperror();
	free(cb);
	return n;
}

Dev hdmidevtab = {
	'v',
	"vga",

	devreset,
	devinit,
	devshutdown,
	vgaattach,
	vgawalk,
	vgastat,
	vgaopen,
	devcreate,
	vgaclose,
	vgaread,
	devbread,
	vgawrite,
	devbwrite,
	devremove,
	devwstat,
};
