/* k3 */
extern void k3init(void);
extern void gpiok3init(void);
extern void k3thermalinit(void);
extern void k3wdtreset(void);

/* eSPI and cros_ec host commands, brought up on first use */
extern int k3espiready(void);
extern int k3eccmd(int cmd, int ver, void *tx, int txlen, void *rx, int rxlen);
extern int k3ecmemmapread(int off, void *buf, int n);
extern void k3ecfaninit(void);
extern void k3kbdinit(void);

/* CTF2301 fan controller of the CoM260 family, over i2c */
extern void i2ck3faninit(void);

/* DP1 framebuffer: Pico-ITX, and the CoM260 IFX carrier */
extern void dpuk3(void);
extern uvlong dpuk3fbaddr(int, int, int);
extern void* dpuk3fbkaddr(void);
extern void dpuk3com260(void);

/* eDP0 framebuffer: FML13V05 laptop panel */
extern void dpuk3edp0(void);

/*
 * Framebuffer reservation (dpuk3fbaddr).  3840x2160 XRGB8888 needs
 * ~31.6MiB; reserve enough for the largest mode the DPU can scan out,
 * with headroom.
 */
enum {
	FbReserve	= 64*1024*1024,
};
