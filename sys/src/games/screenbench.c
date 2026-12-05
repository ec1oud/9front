/*
 * screenbench - measure whole-screen drawing and flush throughput
 *
 * The test rectangle is repainted in full every frame, so the
 * framebuffer update path does the same work as a real redraw, but
 * a couple of slowly drifting dark bands are easier on the eyes
 * than alternating black and white frames.
 */
#include <u.h>
#include <libc.h>
#include <draw.h>

enum {
	Nband = 2,	/* number of bands on screen */
	Step = 3,	/* band movement, pixels per frame */
};

static void
usage(void)
{
	fprint(2, "usage: screenbench [-n frames] [-r x0 y0 x1 y1]\n");
	exits("usage");
}

void
main(int argc, char **argv)
{
	Display *d;
	Image *scr, *bg, *band;
	Rectangle r, br;
	int n, i, k, bh, span, gap, y;
	uvlong t0, t1;
	double sec, mib;

	n = 60;
	r = Rect(0, 0, 0, 0);
	ARGBEGIN {
	case 'n':
		n = atoi(EARGF(usage()));
		break;
	case 'r':
		r.min.x = atoi(EARGF(usage()));
		r.min.y = atoi(EARGF(usage()));
		r.max.x = atoi(EARGF(usage()));
		r.max.y = atoi(EARGF(usage()));
		break;
	default:
		usage();
	} ARGEND;
	if(n <= 0)
		usage();
	if(initdraw(nil, nil, "screenbench") < 0)
		sysfatal("initdraw: %r");
	d = display;
	scr = d->screenimage;
	if(eqrect(r, Rect(0, 0, 0, 0)))
		r = scr->r;
	if(!rectinrect(r, scr->r))
		sysfatal("rect not on screen");
	bg = allocimage(d, Rect(0, 0, 1, 1), RGBA32, 1, 0x0a0e14ff);
	if(bg == nil)
		sysfatal("allocimage: %r");
	band = allocimage(d, Rect(0, 0, 1, 1), RGBA32, 1, 0x1c2833ff);
	if(band == nil)
		sysfatal("allocimage: %r");
	bh = Dy(r) / 16;
	if(bh < 4)
		bh = 4;
	span = Dy(r) + bh;
	gap = span / Nband;

	t0 = nsec();
	for(i = 0; i < n; i++){
		draw(scr, r, bg, nil, ZP);
		for(k = 0; k < Nband; k++){
			y = (i * Step + k * gap) % span;
			br = Rect(r.min.x, r.min.y + y, r.max.x, r.min.y + y + bh);
			if(rectclip(&br, r))
				draw(scr, br, band, nil, ZP);
		}
		flushimage(d, 1);
	}
	t1 = nsec();
	sec = (t1 - t0) / 1e9;
	mib = (double)Dx(r) * Dy(r) * 4 * n / (1024. * 1024.);
	print("%dx%d %d frames in %.3fs: %.3f ms/frame, %.1f MiB/s\n",
		Dx(r), Dy(r), n, sec, sec * 1000 / n, mib / sec);
	closedisplay(d);
	exits(0);
}
