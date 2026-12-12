/* k1 */
extern int k1pmicread(int reg);
extern int k1pmicwrite(int reg, int val);
extern void k1reset(void);
extern void k1poweroff(void);
extern void k1thermalinit(void);
extern void screenbpif3(void);

/* gpiok1 */
extern void k1gpioinit(void);
extern int k1gpioin(uint);
extern void k1gpioout(uint, int);
extern void k1gpiorelease(uint);
extern int k1pinmux(uint, int);
extern ulong k1mfpr(uint);

/* dpu */
extern void dpuinit(void);

/* pciek1x */
extern void pciek1xinit(void);
