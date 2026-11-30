/*
 * EDID detailed timings, shared by the board display drivers.
 * Included once per translation unit, before k1screen.h or screen.h.
 */
typedef struct Mode Mode;
struct Mode
{
	int	clock;		/* kHz */
	int	w, hfp, hs, hbp;
	int	h, vfp, vs, vbp;
};
extern int	edidmodes(uchar*, Mode*, int);
extern int	edidcea(uchar*, int, Mode*, int);
