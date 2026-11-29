/*
 * K1 HDMI display: the mode and EDID interface shared by the board
 * driver, hdmi.c and #v.
 */
typedef struct Mode Mode;
struct Mode
{
	int	clock;		/* kHz */
	int	w, hfp, hs, hbp;
	int	h, vfp, vs, vbp;
};
extern Mode	hdmimode;
extern int	edidmodes(uchar*, Mode*, int);
extern int	hdmisetmode(Mode*, uvlong);
extern void	hdmiframeon(void);
extern ulong	hdmiframes(void);
extern void	hdmiwaitframe(void);
extern void	hdmiblank(int);
extern int	hdmiblanked(void);

/* i2cddc.c */
extern int	ddcread(uchar*, int);

/* screenbpif3.c */
extern char*	screensize(Mode*);
extern int	screenedid(uchar*, int);
extern int	screenmodes(Mode*, int);
