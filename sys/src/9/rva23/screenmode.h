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

/*
 * The board's side of #v.  The driver that programmed the display
 * registers this before screenfb(), so devhdmi.c stays board-neutral:
 * #v reads the current timing, lists the EDID's modes and asks the
 * board to program a new one through here.  A nil function means the
 * board has no such operation.
 */
typedef struct Screenops Screenops;
struct Screenops
{
	char	*type;			/* #v/vgactl "type" line */
	int	(*edid)(uchar*, int);
	int	(*modes)(Mode*, int);
	Mode*	(*curmode)(void);
	char*	(*setmode)(Mode*);
	ulong	(*frames)(void);
	int	(*blanked)(void);
	void	(*blank)(int);
	int	(*brightness)(int);	/* panel light, percent: set if > 0; returns it */
};

extern Screenops *screenops;
