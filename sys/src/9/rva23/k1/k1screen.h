/*
 * K1 HDMI display: the mode and EDID interface shared by the board
 * driver, hdmi.c and #v.  Mode comes from screenmode.h, which the
 * including file must include first.
 */

extern Mode	hdmimode;
extern int	hdmiclockok(int);
extern int	hdmireadmode(Mode*);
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
