/*
 * #v: the display, in the shape the pc's aux/vga and scripts expect.
 *
 *	#v/vgactl	read: type, size, mode, blank, frames
 *			write: size <w>x<h>x<d> [chan]	a mode from the EDID
 *			       mode <w> <h> <kHz> <hfp> <hs> <hbp> <vfp> <vs> <vbp>
 *			       blank on|off
 *			       tilt none|left|inverted|right
 *			       drawinit		accepted, nothing to do
 *	#v/edid		the monitor's EDID block, if it could be read
 *
 * Mode tables belong in userspace (/lib/vgadb); the kernel only knows how
 * to program a timing it is handed.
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
#include "k1/k1screen.h"

enum {
	Qdir,
	Qvgactl,
	Qedid,
};

static Dirtab vgadir[] = {
	".",		{ Qdir, 0, QTDIR },	0,	0550,
	"vgactl",	{ Qvgactl, 0 },		0,	0660,
	"edid",		{ Qedid, 0 },		0,	0444,
};

enum {
	CMsize,
	CMmode,
	CMblank,
	CMdrawinit,
	CMtilt,
};

static Cmdtab vgactlmsg[] = {
	CMsize,		"size",		0,
	CMmode,		"mode",		0,
	CMblank,	"blank",	2,
	CMdrawinit,	"drawinit",	1,
	CMtilt,		"tilt",		2,
};

static Chan*
vgaattach(char *spec)
{
	if(gscreen == nil || !dtbsocmatch("spacemit,k1"))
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

static long
vgaread(Chan *c, void *a, long n, vlong off)
{
	char *s, *p, *e, chbuf[30];
	uchar edid[128];
	Mode *m;

	switch((ulong)c->qid.path){
	case Qdir:
		return devdirread(c, a, n, vgadir, nelem(vgadir), devgen);
	case Qedid:
		if(off >= sizeof edid)
			return 0;
		if(screenedid(edid, sizeof edid) < 0)
			error(Eio);
		if(off + n > sizeof edid)
			n = sizeof edid - off;
		memmove(a, edid + off, n);
		return n;
	case Qvgactl:
		s = smalloc(READSTR);
		if(waserror()){
			free(s);
			nexterror();
		}
		p = s;
		e = s + READSTR;
		p = seprint(p, e, "type spacemit-dpu\n");
		if(gscreen != nil)
			p = seprint(p, e, "size %dx%dx%d %s\n", Dx(gscreen->r), Dy(gscreen->r),
				gscreen->depth, chantostr(chbuf, gscreen->chan));
		m = &hdmimode;
		if(m->clock != 0)
			p = seprint(p, e, "mode %d %d %d %d %d %d %d %d %d\n",
				m->w, m->h, m->clock, m->hfp, m->hs, m->hbp, m->vfp, m->vs, m->vbp);
		p = seprint(p, e, "tilt %s\n", tiltstr[screentilt()]);
		p = seprint(p, e, "blank %s\n", hdmiblanked()? "on": "off");
		p = seprint(p, e, "frames %lud\n", hdmiframes());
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
	if((err = screensize(m)) != nil)
		error(err);
	poperror();
	qunlock(&drawlock);
}

static long
vgawrite(Chan *c, void *a, long n, vlong)
{
	Cmdbuf *cb;
	Cmdtab *ct;
	Mode m, list[4];
	char *p;
	int i, w, h, nm;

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
		nm = screenmodes(list, nelem(list));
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
		if(cistrcmp(cb->f[1], "on") == 0)
			hdmiblank(1);
		else if(cistrcmp(cb->f[1], "off") == 0)
			hdmiblank(0);
		else
			error(Ebadarg);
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
