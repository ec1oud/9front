/*
 * screenedp0.c -- DeepComputing FML13V05 (Framework 13) eDP0 display.
 *
 * The laptop panel is driven by DPU0 at 0xc0340000 and the inno eDP0
 * controller at 0xcac84000.  Panel power and backlight enable are
 * GPIOs 101 and 118, and the backlight is PWM18 on pin 106.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "k3fns.h"
#include "../screenmode.h"
#include "../port/error.h"

typedef struct Pixpll Pixpll;
struct Pixpll
{
	int		prediv;
	int		fbdiv;
	int		frac;
	int		frac_pd;
	int		div5en;
	int		divm;
	int		divaux;
	int		divp;
};

typedef struct Linkcfg Linkcfg;
struct Linkcfg
{
	int	rate;		/* kHz */
	int	lanes;
	int	bw;		/* DPCD link bandwidth code */
	int	phyrate;
};

static void dpuk3pwron(void);
static void dpuk3init(void);
static void dpuk3edppxclkmux(void);
static int lcdpxclk(int);
static void dpuk3devinit(void);
static void dpuk3dp(void);
static int dpuk3linktrain(void);
static int dpuk3auxread(ulong, uchar*, int);
static int dpuk3auxwrite(ulong, uchar*, int);
static void dpuk3mode(uvlong, ulong);
static void dpuk3choosemode(void);
static int dpuk3setlink(int);
static char* k3setmode(Mode*);
static void k3screenops(void);
static void dpuk3monitor(void*);
static void edp0pads(void);

/*
 * A timing is selectable when we can synthesise its pixel clock and
 * carry it over the panel's 2.7 GHz x4 link.
 */
static Mode dpumode = {
	235690, 2256, 48, 16, 80, 1504, 8, 4, 120
};

static uchar k3edid[256];
static int k3edidn;
static Mode k3modes[8];
static int k3nmodes;

static Linkcfg linktab[] = {
	{ 1620000, 1, 0x06, 0 },
	{ 2700000, 1, 0x0A, 1 },
	{ 1620000, 2, 0x06, 0 },
	{ 2700000, 2, 0x0A, 1 },
	{ 1620000, 4, 0x06, 0 },
	{ 2700000, 4, 0x0A, 1 },
	{ 5400000, 2, 0x14, 2 },
	{ 5400000, 4, 0x14, 2 },
};

static int	linkrate = 2700000;
static int	linkbw = 0x0A;
static int	phyrate = 1;
static int	lanes = 2;
static Pixpll	pixpll = { 1, 99, 0, 3, 0, 0, 8, 1 };
static int	coreprediv = 2;
static int	corefbdiv = 225;
static int	corevcodiv8 = 1;
static int	corepostdiven = 1;
static int	coreclk16m = 21;
static QLock	linklock;
static int	dpuk3retries;
static int	dpuk3quiet;

/* Power domain, DPU0 clock/reset and panel control registers */
enum {
	ApmuPhys	= 0xD4282800ull,
	ApmuSize	= 0x1000,

	PmuaPwrBlkTmr	= 0x00DC,
	CiuLcdConfig	= 0x052C,
	 CiuLcdEdpMuxEn	= 1<<8,

	Lcd0PwrCtrl	= 0x0380,
	 Lcd0AutoPwrOn	= 1<<0,
	 Lcd0HwMode	= 1<<4,

	ApmuPowerStatus	= 0x00F0,
	 Lcd0PwrStat	= 1<<4,
	 Lcd0HwPwrStat	= 1<<12,

	PwrOnDelayUs	= 310,
	PollTries	= 10000,
	PollDelayUs	= 6,

	/* MPMU/APBS clock gates for the LCD/PWM parents */
	MpmuPhys	= 0xD4050000ull,
	MpmuSize	= 0x2000,
	MpmuAcgr	= 0x1024,
	MpmuGates	= (1<<0)|(1<<3)|(1<<11)|(1<<13)|(1<<15)|(1<<21),
	ApbsPhys	= 0xD4090000ull,
	ApbsSize	= 0x1000,
	Pll1Swcr2	= 0x104,
	Pll1Gates	= (1<<3)|(1<<4)|(1<<5)|(1<<7),

	ApmuLcdClkResCtrl1	= 0x044,
	 LcdPxclkFc		= 1<<30,
	 LcdMclkFc		= 1<<29,
	 LcdDscclkFc		= 1<<26,
	 LcdHclkEn		= 1<<5,
	 LcdSwRst		= 1<<4,
	 DsiEscRst		= 1<<3,
	 DsiEscEn		= 1<<2,
	 DsiEscSelMask		= 3<<0,

	ApmuLcdClkResCtrl2	= 0x04C,
	 LcdPxclkMuxShift	= 21,
	 LcdPxclkMuxMask	= 7<<21,
	 LcdPxclkDivShift	= 17,
	 LcdPxclkDivMask	= 7<<17,
	 LcdPxclkEn		= 1<<16,
	 LcdDscclkRst		= 1<<15,
	 LcdDscclkEn		= 1<<14,
	 LcdMclkRst		= 1<<9,
	 LcdMclkMuxShift	= 5,
	 LcdMclkMuxMask		= 7<<5,
	 LcdMclkDivShift	= 1,
	 LcdMclkDivMask		= 0xF<<1,
	 LcdMclkEn		= 1<<0,
	 LcdDscclkMuxShift	= 29,
	 LcdDscclkMuxMask	= 7<<29,
	 LcdDscclkDivShift	= 25,
	 LcdDscclkDivMask	= 7<<25,

	ApmuLcdClkResCtrl5	= 0x274,
	 DpuAclkFc		= 1<<31,
	 DpuAclkMuxShift	= 20,
	 DpuAclkMuxMask		= 7<<20,
	 DpuAclkDivShift	= 17,
	 DpuAclkDivMask		= 7<<17,
	 DpuAclkEn		= 1<<16,
	 DpuAclkRst		= 1<<15,

	ApmuLcdEdpCtrl	= 0x23C,
	 Edp0Prstn	= 1<<0,
	 Edp0PclkEn	= 1<<1,
	 Edp0PxclkMux	= 1<<2,

	/* panel power, backlight enable and HPD pads */
	PinctrlPhys	= 0xD401E000ull,
	PinctrlSize	= 0x1000,
	PadMux		= 7,
	PadDriveShift	= 9,
	PadDriveMask	= 0xF<<9,
	PadPullMask	= 7<<13,
	PadPullUp	= (1<<14)|(1<<15),
	PadDrive25mA	= 8,	/* K3 3.3V table: 25mA */

	PinHpd		= 23,
	PinPower	= 101,
	PinPwm		= 106,
	PinEnable	= 118,

	/* backlight: APBC PWM18 clock and PXA PWM registers */
	ApbcPhys	= 0xD4015000ull,
	ApbcSize	= 0x1000,
	ApbcPwm18	= 0xE0,
	 ApbcBusEn	= 1<<0,
	 ApbcFuncEn	= 1<<1,
	 ApbcReset	= 1<<2,
	 ApbcMuxMask	= 7<<4,

	PwmPhys		= 0xD4022800ull,
	PwmSize		= 0x1000,
	PwmCr		= 0x00,
	PwmDcr		= 0x04,
	PwmPcr		= 0x08,
	 PwmSd		= 1<<6,
	PwmClk		= 12800000,
	PwmPeriodNs	= 20000,
	BrightDefault	= 63,	/* DTB default level 128: 161 of 255 */
};

/* DP/eDP controller registers, all relative to DpBase */
enum {
	DpBase			= 0xCAC84000ull,
	DpSize			= 0x4000,

	DpMiscCtrl		= 0x0018,
	 ScramblerDisableBit	= 1<<31,
	 EnhanceFramingEnBit	= 1<<30,
	 FastLinkTrainEnBit	= 1<<29,
	 ForceHpdBit		= 1<<27,
	 EnableEdpBit		= 1<<4,

	DpResetCtrl		= 0x001C,
	 ControllerResetBit	= 1<<31,
	 PhyResetBit		= 1<<30,
	 HdcpResetBit		= 1<<29,
	 AudioResetBit		= 1<<28,
	 AuxResetBit		= 1<<27,
	 VideoResetMask		= 0xF,
	 AllResetsMask		= ControllerResetBit|PhyResetBit|HdcpResetBit|
				  AudioResetBit|AuxResetBit|VideoResetMask,

	RegVidClkSel		= 0x0028,
	 RegVidClkSelBit	= 1<<0,

	DpAuxIntSta		= 0x0080,
	 AuxReplyEventBit	= 1<<16,

	DpIntMsk		= 0x0084,
	 HpdIntMskBit		= 1<<17,
	 AuxReplyMskBit		= 1<<16,
	 HdcpIntMskBit		= 1<<15,
	 IllegalAuxMskBit	= 1<<14,
	 TypeCEventMskBit	= 1<<13,
	 DscEventMskBit		= 1<<12,
	 SdpS3MskBit		= 1<<11,
	 SdpS2MskBit		= 1<<10,
	 SdpS1MskBit		= 1<<9,
	 SdpS0MskBit		= 1<<8,
	 FifoS3MskBit		= 1<<7,
	 FifoS2MskBit		= 1<<6,
	 FifoS1MskBit		= 1<<5,
	 FifoS0MskBit		= 1<<4,

	DpHpdStatus		= 0x0088,
	 HpdInStatus		= 1<<26,

	HotplugMsk		= 0x008C,
	 SinkIrqMskBit		= 1<<31,
	 HotPlugMskBit		= 1<<29,
	 HotUnplugMskBit	= 1<<28,
	 SinkUnplugErrMskBit	= 1<<27,

	DpPhyifCtrl		= 0x0100,
	 PhyBusyBypBit		= 1<<31,
	 TpsSelShift		= 25,
	 TpsSelMask		= 0xF<<25,
	 XmitEnableShift	= 17,
	 XmitEnableMask		= 0xF<<17,
	 PhySscDisBit		= 1<<8,
	 NumLanesShift		= 5,
	 NumLanesMask		= 3<<5,
	 PhyRateShift		= 0,
	 PhyRateMask		= 3,

	CorePll0		= 0x0180,
	 MpllPdBit		= 1<<0,
	 MpllDsmPdBit		= 1<<4,
	 MpllDacPdBit		= 1<<5,
	 CorePllLockBit		= 1<<7,
	 MpllPredivShift	= 8,
	 MpllFbdivHiShift	= 16,
	 MpllFbdivLoShift	= 24,
	 MpllDownspreadBit	= 1<<20,
	 MpllDisableSscgBit	= 1<<21,

	CorePll1		= 0x0184,
	CorePll2		= 0x0188,
	 MpllVcoclkDiv8EnBit	= 1<<16,
	 MpllPostdivEnBit	= 1<<11,
	 MpllPostdivShift	= 8,

	PrePll0			= 0x0190,
	 PllPdBit		= 1<<0,
	 PllOutputNormalBit	= 1<<1,
	 PllDsmPdBit		= 1<<4,
	 PllDacPdBit		= 1<<5,
	 PixelPllLockBit	= 1<<7,
	 PllPredivShift		= 8,
	 PllFbdivHiShift	= 16,
	 PllFbdivLoShift	= 24,
	 PllDownspreadBit	= 1<<20,
	 PllDisableSscgBit	= 1<<21,

	PrePll1			= 0x0194,
	 PllDivmShift		= 16,
	 PllDivauxShift		= 8,

	PrePll2			= 0x0198,
	 PllDiv5EnBit		= 1<<31,
	 PllDivpShift		= 24,
	 PrePllLockBypenBit	= 1<<17,
	 PrePllDpEnBit		= 1<<8,

	PrePll3			= 0x019C,

	CorePll3		= 0x01A0,
	 MpllClkdiv16mShift	= 8,

	/* analog TX calibration */
	AnaRtcal		= 0x01C0,
	 RtcalBgSelShift	= 25,
	 RtcalFreqdivLShift	= 16,
	 RtcalBypassBit		= 1<<15,
	 RtcalFreqdivHShift	= 8,
	 AnaTxRtm		= 0x01C4,
	 TxRtmD3Shift		= 24,
	 TxRtmD2Shift		= 16,
	 TxRtmD1Shift		= 8,
	 AnaTxIselDrvHi		= 0x01A4,
	 TxIselD3Shift		= 28,
	 TxIselD2Shift		= 24,
	 AnaTxMainselIselLo	= 0x01A8,
	 TxMainselD2Shift	= 24,
	 TxMainselD3Shift	= 16,
	 TxIselD1Shift		= 4,
	 TxIselD0Shift		= 0,
	 AnaTxPostselMainsel	= 0x01AC,
	 TxPostselD1Shift	= 28,
	 TxPostselD0Shift	= 24,
	 TxPostselD3Shift	= 20,
	 TxPostselD2Shift	= 16,
	 TxMainselD0Shift	= 8,
	 TxMainselD1Shift	= 0,
	 AnaTxModePresel	= 0x01B0,
	 TxModeD3Shift		= 27,
	 TxModeD2Shift		= 26,
	 TxModeD1Shift		= 25,
	 TxModeD0Shift		= 24,
	 TxPreselD1Shift	= 12,
	 TxPreselD0Shift	= 8,
	 TxPreselD3Shift	= 4,
	 TxPreselD2Shift	= 0,
	 AnaTxAuxRxVsel		= 0x01D0,
	 AuxRxVselShift		= 12,

	AnaTxEnLdo		= 0x01A4,
	 EnLdoD3Shift		= 11,
	 EnLdoD2Shift		= 10,
	 EnLdoD1Shift		= 9,
	 EnLdoD0Shift		= 8,
	 EnDrvD3Shift		= 3,
	 EnDrvD2Shift		= 2,
	 EnDrvD1Shift		= 1,
	 EnDrvD0Shift		= 0,
	AnaTxEnP2s		= 0x01B0,
	 EnP2sD3Shift		= 31,
	 EnP2sD2Shift		= 30,
	 EnP2sD1Shift		= 29,
	 EnP2sD0Shift		= 28,
	AnaBgEn			= 0x01BC,
	 BgEnShift		= 2,
	AnaBgEnRcalShift	= 27,
	AnaTxPostselPreMode	= 0x01DC,
	 TxPostselPreD3Shift	= 20,
	 TxPostselPreD2Shift	= 16,
	 TxPostselPreD1Shift	= 12,
	 TxPostselPreD0Shift	= 8,
	 TxModeDeD3Shift	= 7,
	 TxModeDeD2Shift	= 6,
	 TxModeDeD1Shift	= 5,
	 TxModeDeD0Shift	= 4,
	 TxModePreD3Shift	= 3,
	 TxModePreD2Shift	= 2,
	 TxModePreD1Shift	= 1,
	 TxModePreD0Shift	= 0,

	 MIsel			= 0x5,
	 MMainsel		= 0x19,
	 MPre			= 0x0,
	 MPost			= 0x2,
	 TxMode			= 0x1,
	 TxPre			= 0x0,
	 ClkDiv			= 240,

	DpVideoCtrl		= 0x0200,
	 StreamEncEnBit		= 1<<18,
	 VideoMappingShift	= 22,
	 VideoMappingMask	= 0x1F<<22,
	 MapRgb8bit		= 1,
	 VideoStreamEnBit	= 1<<28,

	DpPolarity		= 0x020C,
	 VsyncPolarity		= 1<<28,
	 HsyncPolarity		= 1<<29,

	DpVactiveVblank		= 0x0210,
	DpHblankHactive		= 0x0214,
	DpTuReg			= 0x0218,
	 TuIntShift		= 25,
	 TuFracShift		= 21,
	 InitThreshShift	= 10,
	DpFrontHsync		= 0x021C,
	DpFrontVsync		= 0x0220,
	DpStartxy		= 0x0224,
	DpMisc0			= 0x0228,
	 Misc0Rgb8bit		= 0x20,
	DpNvidMisc1		= 0x022C,
	DpHblankInterval	= 0x0230,
	 HblankIntervalShift	= 16,
	VidBistEn		= 0x0238,

	/* AUX channel */
	DpAuxReply		= 0x0400,
	 AuxReplyStatusShift	= 24,
	 AuxReplyStatusMask	= 0xFF<<24,
	  AuxAck		= 0,
	 AuxErrCodeShift	= 4,
	 AuxErrCodeMask		= 7<<4,
	 AuxCmdWrite		= 8,
	 AuxCmdRead		= 9,
	 AuxCmdI2cWrite		= 0,
	 AuxCmdI2cRead		= 1,

	DpAuxCfg		= 0x0404,
	 AuxLenShift		= 24,
	 AuxAddrShift		= 4,
	 AuxCmdMask		= 0xF,

	DpAuxStart		= 0x0408,
	 AuxStartBit		= 1<<31,

	DpAuxData4		= 0x040C,
	DpAuxData3		= 0x0410,
	DpAuxData2		= 0x0414,
	DpAuxData1		= 0x0418,

	AuxMaxLen		= 16,
	AuxTimeoutMs		= 200,

	/* DPCD */
	DpcdLane01Status	= 0x202,
	DpcdLaneAlignStatusUpdated = 0x204,
	 InterlaneAlignDoneBit	= 1<<0,
	DpcdAdjustRequestLane01	= 0x206,
	DpcdTrainingAuxRdInterval = 0x0E,
	DpcdMaxLaneCount	= 0x02,
	 Tps3SupportedBit	= 1<<6,
	DpcdLinkBwSet		= 0x100,
	DpcdTrainingPatternSet	= 0x102,
	DpcdTrainingLane0Set	= 0x103,
	DpcdEdpConfigSet	= 0x10A,

	TrainPreEmphasisShift	= 3,
	StatusCrDoneBit		= 1<<0,
	StatusChannelEqDoneBit	= 1<<1,
	StatusSymbolLockedBit	= 1<<2,
	TpDisable		= 0,
	Tp1			= 1,
	Tp2			= 2,
	Tp3			= 3,
	MaxTrainRetries		= 8,
};

/* DPU0 registers */
enum {
	SaturnPhys		= 0xC0340000ull,
	SaturnSize		= 0x54000,

	Cmp1Base		= 0x30000,
	 CmpEnable		= 0x00,
	 CmpDstSize		= 0x04,
	 CmpLayer00AreaLr	= 0x20,
	 CmpLayer00AreaTb	= 0x24,
	 CmpLayer00Ctrl		= 0x38,
	 PostPipeBypass		= 0x300,
	 PostPipeSize		= 0x334,

	Rdma0Base		= 0x1000,
	 Rdma0Mode		= 0x00,
	 Rdma0Addr0Lo		= 0x24,
	 Rdma0Addr0Hi		= 0x28,
	 Rdma0Stride		= 0x3C,
	 Rdma0ImgSize		= 0x40,
	 Rdma0BboxStart		= 0x44,
	 Rdma0BboxEnd		= 0x48,
	 Rdma0Fmt		= 0x74,
	  FmtXrgb8888		= 8,
	 Rdma0FbcMode		= 0x78,
	 Rdma0Fbc		= 0x7C,
	 DmaTopTune		= 0x284,

	Tmg0Base		= 0x51200,
	 TmgCtrl		= 0x00,
	  TmgCtrlVal		= (1<<2)|(1<<7)|(1<<8),
	 TmgUser		= 0x08,
	  OutfmtRgb888		= 2,
	 TmgHfp			= 0x0C,
	 TmgHsBp		= 0x10,
	 TmgVfpVs		= 0x14,
	 TmgVbpHact		= 0x18,
	 TmgVact		= 0x1C,
	 TmgVsAlignHs		= 0x3C,

	SceneCtrlBase		= 0x340,
	 SceneCtrl0		= 0x00,
	  SceneCtrl0Val		= 0x1040001,
	 SceneCtrl2		= 0x08,
	 SceneCtrl3		= 0x0C,
	  SceneCtrl3Val		= 0x821,
	 SceneCtrl4		= 0x10,
};

static uchar *apmu;
static uchar *dp;
static uchar *saturn;
static u32int *pinctrl;

static ulong
apmurd(int off)
{
	return *(ulong*)(apmu + off);
}

static void
apmuwr(int off, ulong v)
{
	*(ulong*)(apmu + off) = v;
	coherence();
}

static int
mappedapmu(void)
{
	u32int *mpmu, *apbs;

	if(apmu != nil)
		return 1;
	apmu = vmap(ApmuPhys, ApmuSize);
	if(apmu == nil){
		print("dpuk3edp0: vmap %#llux failed\n", ApmuPhys);
		return 0;
	}
	mpmu = vmap(MpmuPhys, MpmuSize);
	if(mpmu != nil){
		mpmu[MpmuAcgr/4] |= MpmuGates;
		coherence();
		vunmap(mpmu, MpmuSize);
	}
	apbs = vmap(ApbsPhys, ApbsSize);
	if(apbs != nil){
		apbs[Pll1Swcr2/4] |= Pll1Gates;
		coherence();
		vunmap(apbs, ApbsSize);
	}
	return 1;
}

static void
waitfc(int off, ulong bit)
{
	int i;

	for(i = 0; i < 10000 && (apmurd(off) & bit) != 0; i++)
		;
	if(i == 10000)
		print("dpuk3edp0: waitfc TIMED OUT reg %#x bit %#lux\n", off, bit);
}

static ulong
dprd(int off)
{
	return *(ulong*)(dp + off);
}

static void
dpwr(int off, ulong v)
{
	*(ulong*)(dp + off) = v;
	coherence();
}

static void
dpbits(int off, ulong mask, ulong val)
{
	dpwr(off, (dprd(off) & ~mask) | (val & mask));
}

static int
mappeddp(void)
{
	if(dp != nil)
		return 1;
	dp = vmap(DpBase, DpSize);
	if(dp == nil)
		print("dpuk3edp0: vmap %#llux failed\n", DpBase);
	return dp != nil;
}

static void
edp0pad(int pin, int func, int drive, int pull)
{
	u32int v;

	if(pinctrl == nil)
		pinctrl = vmap(PinctrlPhys, PinctrlSize);
	if(pinctrl == nil){
		print("dpuk3edp0: vmap pinctrl failed\n");
		return;
	}
	v = pinctrl[pin];
	v &= ~(PadMux | PadDriveMask | PadPullMask);
	v |= (func & PadMux) | ((drive & 0xf) << PadDriveShift) | (pull & PadPullMask);
	pinctrl[pin] = v;
	coherence();
}

static void
edp0pads(void)
{
	edp0pad(PinHpd, 6, PadDrive25mA, 0);
	edp0pad(PinPwm, 6, PadDrive25mA, PadPullUp);
	edp0pad(PinPower, 0, PadDrive25mA, 0);
	edp0pad(PinEnable, 0, PadDrive25mA, 0);
}

static int	backlightpct;
static int	backlightok;

static int
edp0pwm(int pct)
{
	u32int *pwm;
	uvlong cycles;
	ulong prescale, pv, dc;

	pwm = vmap(PwmPhys, PwmSize);
	if(pwm == nil){
		print("dpuk3edp0: vmap pwm failed\n");
		return -1;
	}
	cycles = (uvlong)PwmClk * PwmPeriodNs / 1000000000ULL;
	if(cycles < 1)
		cycles = 1;
	prescale = (cycles - 1) / 1024;
	pv = cycles / (prescale + 1) - 1;
	dc = (pv + 1) * pct / 100;
	pwm[PwmCr/4] = (u32int)(prescale | PwmSd);
	pwm[PwmDcr/4] = (u32int)dc;
	pwm[PwmPcr/4] = (u32int)pv;
	coherence();
	vunmap(pwm, PwmSize);
	if(!backlightok)
		print("dpuk3edp0: pwm cycles %llud pv %lud dc %lud\n", cycles, pv, dc);
	backlightpct = pct;
	backlightok = 1;
	return 0;
}

static void
edp0backlight(void)
{
	u32int *apbc, v;

	apbc = vmap(ApbcPhys, ApbcSize);
	if(apbc == nil){
		print("dpuk3edp0: vmap apbc failed\n");
		return;
	}
	v = apbc[ApbcPwm18/4];
	v &= ~(ApbcReset | ApbcMuxMask);
	v |= ApbcBusEn | ApbcFuncEn;
	apbc[ApbcPwm18/4] = v;
	coherence();
	vunmap(apbc, ApbcSize);
	delay(1);
	edp0pwm(BrightDefault);
}

static int
edp0brightness(int pct)
{
	if(!backlightok)
		return 0;
	if(pct > 0)
		edp0pwm(pct);
	return backlightpct;
}

static void
dpuk3pwron(void)
{
	ulong v;
	int tries;

	if(!mappedapmu())
		return;

	apmuwr(PmuaPwrBlkTmr, 0xFFFFFFFF);
	apmuwr(CiuLcdConfig, apmurd(CiuLcdConfig) | CiuLcdEdpMuxEn);

	v = apmurd(ApmuPowerStatus);
	if(v & Lcd0PwrStat){
		print("dpuk3edp0: LCD0 already on (status %#lux)\n", v);
		return;
	}

	v = apmurd(Lcd0PwrCtrl);
	v |= Lcd0AutoPwrOn | Lcd0HwMode;
	apmuwr(Lcd0PwrCtrl, v);
	microdelay(PwrOnDelayUs);

	for(tries = PollTries; tries > 0; tries--){
		v = apmurd(ApmuPowerStatus);
		if(v & Lcd0HwPwrStat)
			break;
		microdelay(PollDelayUs);
	}
	if(tries == 0)
		print("dpuk3edp0: LCD0 power-on TIMED OUT (status %#lux)\n", v);
	else
		print("dpuk3edp0: LCD0 on (status %#lux)\n", v);
}

/*
 * Pick the closest lcd_pxclk parent/divider for the requested pixel
 * clock.  The 3-bit divider is value+1.
 */
static int
lcdpxclk(int clock)
{
	static int parents[] = {
		614400, 491520, 560000, 533333,
		428571, 750000, 51200, 375000,
	};
	int i, j, bestmux, bestdiv, bestdiff, bestrate, diff, rate;
	ulong v;

	if(apmu == nil)
		return -1;
	bestmux = 0;
	bestdiv = 1;
	bestdiff = 0x7fffffff;
	bestrate = parents[0];
	for(i = 0; i < nelem(parents); i++){
		for(j = 1; j <= 8; j++){
			rate = (parents[i] + j/2) / j;
			diff = rate > clock ? rate - clock : clock - rate;
			if(diff < bestdiff){
				bestdiff = diff;
				bestmux = i;
				bestdiv = j;
				bestrate = rate;
			}
		}
	}
	v = apmurd(ApmuLcdClkResCtrl2);
	v &= ~(LcdPxclkMuxMask | LcdPxclkDivMask);
	v |= (ulong)bestmux << LcdPxclkMuxShift;
	v |= (ulong)(bestdiv - 1) << LcdPxclkDivShift;
	apmuwr(ApmuLcdClkResCtrl2, v);
	apmuwr(ApmuLcdClkResCtrl1, apmurd(ApmuLcdClkResCtrl1) | LcdPxclkFc);
	waitfc(ApmuLcdClkResCtrl1, LcdPxclkFc);
	print("dpuk3edp0: pxclk %d kHz -> parent %d /%d = %d kHz\n",
		clock, bestmux, bestdiv, bestrate);
	return 0;
}

static void
dpuk3init(void)
{
	ulong v;

	if(!mappedapmu())
		return;

	waitfc(ApmuLcdClkResCtrl1, LcdPxclkFc|LcdMclkFc|LcdDscclkFc);
	waitfc(ApmuLcdClkResCtrl5, DpuAclkFc);

	v = apmurd(ApmuLcdClkResCtrl1);
	v |= LcdSwRst | DsiEscRst | DsiEscEn | LcdHclkEn;
	v &= ~DsiEscSelMask;
	apmuwr(ApmuLcdClkResCtrl1, v);

	v = apmurd(ApmuLcdClkResCtrl2);
	v |= LcdMclkRst | LcdDscclkRst | LcdMclkEn | LcdDscclkEn | LcdPxclkEn;
	apmuwr(ApmuLcdClkResCtrl2, v);

	v = apmurd(ApmuLcdClkResCtrl5);
	v |= DpuAclkRst | DpuAclkEn;
	apmuwr(ApmuLcdClkResCtrl5, v);

	/* fixed rates: mclk 307.2, dscclk 614.4, aclk 409.6, escclk 51.2 */
	v = apmurd(ApmuLcdClkResCtrl2);
	v &= ~(LcdMclkMuxMask | LcdMclkDivMask | LcdDscclkMuxMask | LcdDscclkDivMask);
	v |= 3 << LcdMclkMuxShift;
	v |= 0 << LcdDscclkMuxShift;
	apmuwr(ApmuLcdClkResCtrl2, v);
	apmuwr(ApmuLcdClkResCtrl1, apmurd(ApmuLcdClkResCtrl1) | LcdMclkFc);
	waitfc(ApmuLcdClkResCtrl1, LcdMclkFc);
	apmuwr(ApmuLcdClkResCtrl1, apmurd(ApmuLcdClkResCtrl1) | LcdDscclkFc);
	waitfc(ApmuLcdClkResCtrl1, LcdDscclkFc);

	v = apmurd(ApmuLcdClkResCtrl5);
	v &= ~(DpuAclkMuxMask | DpuAclkDivMask);
	apmuwr(ApmuLcdClkResCtrl5, v);
	apmuwr(ApmuLcdClkResCtrl5, apmurd(ApmuLcdClkResCtrl5) | DpuAclkFc);
	waitfc(ApmuLcdClkResCtrl5, DpuAclkFc);

	lcdpxclk(dpumode.clock);

	v = apmurd(ApmuLcdEdpCtrl);
	v |= Edp0Prstn | Edp0PclkEn | Edp0PxclkMux;
	apmuwr(ApmuLcdEdpCtrl, v);

	print("dpuk3edp0: clocks Ctrl1 %#lux Ctrl2 %#lux Ctrl5 %#lux EdpCtrl %#lux\n",
		apmurd(ApmuLcdClkResCtrl1), apmurd(ApmuLcdClkResCtrl2),
		apmurd(ApmuLcdClkResCtrl5), apmurd(ApmuLcdEdpCtrl));
}

static void
dpuk3edppxclkmux(void)
{
	if(apmu != nil)
		apmuwr(ApmuLcdEdpCtrl, apmurd(ApmuLcdEdpCtrl) | Edp0PxclkMux);
}

/* Pixel PLL calculation, matching the vendor driver's solver. */
static uvlong
vabs(uvlong a, uvlong b)
{
	return a > b ? a - b : b - a;
}

static uvlong
pllrate(int pre, int fb, int frac, int ref, int total)
{
	uvlong reff, ip, fp, vco;

	reff = (uvlong)ref * 1000;
	ip = reff * fb;
	ip = (ip + pre/2) / pre;
	fp = reff * frac;
	fp = (fp + pre/2) / pre;
	fp = (fp + (1<<24)/2) / (1<<24);
	vco = ip + fp;
	vco = (vco + total/2) / total;
	return (vco + 500) / 1000;
}

static int
pllsolve(int vco, int ref, int *pre, int *fb, int *frac)
{
	uvlong minerr, target, refhz, num, den, rem, fbv, fracv;
	uvlong vcoint, vcofrac, actual, diff;
	int p, bestpre, bestfb, bestfrac, bestint, isint, found;

	minerr = ~0ULL;
	target = (uvlong)vco * 1000;
	refhz = (uvlong)ref * 1000;
	found = 0;
	bestpre = 1;
	bestfb = 0;
	bestfrac = 0;
	bestint = 0;
	for(p = 1; p <= 63; p++){
		num = target * p;
		den = refhz;
		fbv = num / den;
		rem = num % den;
		if(fbv > 4095)
			continue;
		fracv = (rem * (1<<24) + den/2) / den;
		if(fracv > 0xFFFFFF)
			fracv = 0xFFFFFF;
		vcoint = (refhz * fbv) / p;
		vcofrac = ((refhz * fracv) / p) / (1<<24);
		actual = vcoint + vcofrac;
		diff = vabs(actual, target);
		isint = fracv == 0;
		if(diff < minerr || (diff == minerr && isint && !bestint)){
			minerr = diff;
			bestpre = p;
			bestfb = (int)fbv;
			bestfrac = (int)fracv;
			bestint = isint;
			found = 1;
		}
	}
	if(!found)
		return -1;
	*pre = bestpre;
	*fb = bestfb;
	*frac = bestfrac;
	return 0;
}

static int
pllbetter(int valid, int isint, int pre, int vco,
	  int bvalid, int bisint, int bpre, int bvco)
{
	if(!valid)
		return 0;
	if(!bvalid)
		return 1;
	if(isint && !bisint)
		return 1;
	if(!isint && bisint)
		return 0;
	if(pre < bpre)
		return 1;
	if(pre > bpre)
		return 0;
	if(vco > bvco)
		return 1;
	return 0;
}

static int
pixpllcalc(Pixpll *best, int target)
{
	static int mfac[] = { 1, 2, 3, 5 };
	static int mreg[] = { 0, 1, 2, 3 };
	Pixpll cur;
	vlong tv;
	int i, pclkdiv, aux, pre, fb, frac, isint, vco, actual, divtotal;
	int bvalid, bisint, bpre, bvco;

	bvalid = 0;
	bisint = 0;
	bpre = 0;
	bvco = 0;

	/* div5 path */
	tv = (vlong)target * 5;
	if(tv >= 1000000 && tv <= 3000000){
		vco = (int)tv;
		if(pllsolve(vco, 24000, &pre, &fb, &frac) == 0){
			actual = (int)pllrate(pre, fb, frac, 24000, 5);
			if(vabs(actual, target) <= 10){
				cur.prediv = pre;
				cur.fbdiv = fb;
				cur.frac = frac;
				cur.frac_pd = frac == 0 ? 3 : 0;
				cur.div5en = 1;
				cur.divm = 0;
				cur.divaux = 0;
				cur.divp = 0;
				isint = frac == 0;
				if(pllbetter(1, isint, pre, vco, bvalid, bisint, bpre, bvco)){
					*best = cur;
					bvalid = 1;
					bisint = isint;
					bpre = pre;
					bvco = vco;
				}
			}
		}
	}

	for(pclkdiv = 1; pclkdiv <= 31; pclkdiv++){
		/* divm path */
		for(i = 0; i < 4; i++){
			divtotal = 2 * mfac[i] * pclkdiv;
			tv = (vlong)target * divtotal;
			if(tv < 1000000 || tv > 3000000)
				continue;
			vco = (int)tv;
			if(pllsolve(vco, 24000, &pre, &fb, &frac) != 0)
				continue;
			actual = (int)pllrate(pre, fb, frac, 24000, divtotal);
			if(vabs(actual, target) > 10)
				continue;
			cur.prediv = pre;
			cur.fbdiv = fb;
			cur.frac = frac;
			cur.frac_pd = frac == 0 ? 3 : 0;
			cur.div5en = 0;
			cur.divm = mreg[i];
			cur.divaux = 1;
			cur.divp = pclkdiv;
			isint = frac == 0;
			if(pllbetter(1, isint, pre, vco, bvalid, bisint, bpre, bvco)){
				*best = cur;
				bvalid = 1;
				bisint = isint;
				bpre = pre;
				bvco = vco;
			}
		}
		/* divaux path */
		for(aux = 2; aux <= 31; aux++){
			divtotal = 2 * aux * pclkdiv;
			tv = (vlong)target * divtotal;
			if(tv < 1000000 || tv > 3000000)
				continue;
			vco = (int)tv;
			if(pllsolve(vco, 24000, &pre, &fb, &frac) != 0)
				continue;
			actual = (int)pllrate(pre, fb, frac, 24000, divtotal);
			if(vabs(actual, target) > 10)
				continue;
			cur.prediv = pre;
			cur.fbdiv = fb;
			cur.frac = frac;
			cur.frac_pd = frac == 0 ? 3 : 0;
			cur.div5en = 0;
			cur.divm = 0;
			cur.divaux = aux;
			cur.divp = pclkdiv;
			isint = frac == 0;
			if(pllbetter(1, isint, pre, vco, bvalid, bisint, bpre, bvco)){
				*best = cur;
				bvalid = 1;
				bisint = isint;
				bpre = pre;
				bvco = vco;
			}
		}
	}
	if(!bvalid)
		return -1;
	return 0;
}

static int
linkfits(int clock)
{
	int i;
	vlong cap;
	Linkcfg *cfg;

	for(i = 0; i < nelem(linktab); i++){
		cfg = &linktab[i];
		cap = (vlong)cfg->rate * cfg->lanes * 8 / 10;
		if(cap >= (vlong)clock * 24)
			return 1;
	}
	return 0;
}

static int
linkchoose(int clock)
{
	int i;
	vlong cap;
	Linkcfg *cfg;

	for(i = 0; i < nelem(linktab); i++){
		cfg = &linktab[i];
		if(cfg->rate > 2700000 || cfg->lanes > 4)
			continue;
		cap = (vlong)cfg->rate * cfg->lanes * 8 / 10;
		if(cap < (vlong)clock * 24)
			continue;
		linkrate = cfg->rate;
		lanes = cfg->lanes;
		linkbw = cfg->bw;
		phyrate = cfg->phyrate;
		switch(linkrate){
		case 1620000:
			coreprediv = 2;
			corefbdiv = 0x87;
			corevcodiv8 = 1;
			corepostdiven = 1;
			coreclk16m = 12;
			break;
		case 2700000:
			coreprediv = 2;
			corefbdiv = 0xE1;
			corevcodiv8 = 1;
			corepostdiven = 1;
			coreclk16m = 21;
			break;
		default:
			coreprediv = 2;
			corefbdiv = 0xE1;
			corevcodiv8 = 0;
			corepostdiven = 0;
			coreclk16m = 42;
			break;
		}
		return 0;
	}
	return -1;
}

static void
dpuk3devinit(void)
{
	int tries;
	ulong v;

	if(!mappeddp())
		return;

	dpbits(DpPhyifCtrl, XmitEnableMask, 0);
	delay(2);
	dpbits(CorePll0, MpllPdBit, MpllPdBit);
	dpbits(PrePll0, PllPdBit, PllPdBit);
	delay(2);

	/* U-Boot's reset pulse excludes PHY_RESET */
	dpwr(DpResetCtrl, dprd(DpResetCtrl) |
		(AllResetsMask & ~PhyResetBit));
	delay(5);
	dpwr(DpResetCtrl, dprd(DpResetCtrl) &
		~(AllResetsMask & ~PhyResetBit));
	delay(2);

	dpwr(DpAuxIntSta, AuxReplyEventBit);

	dpbits(DpMiscCtrl, FastLinkTrainEnBit, 0);
	dpbits(DpMiscCtrl, ScramblerDisableBit, 0);
	dpbits(DpPhyifCtrl, XmitEnableMask, 0);
	dpbits(DpVideoCtrl, VideoStreamEnBit, 0);

	dpbits(DpIntMsk, AuxReplyMskBit, 0);
	dpbits(DpIntMsk, IllegalAuxMskBit, 0);
	dpbits(DpIntMsk, TypeCEventMskBit, 0);
	dpbits(DpIntMsk, DscEventMskBit, 0);
	dpbits(DpIntMsk, SdpS3MskBit, 0);
	dpbits(DpIntMsk, SdpS2MskBit, 0);
	dpbits(DpIntMsk, SdpS1MskBit, 0);
	dpbits(DpIntMsk, SdpS0MskBit, 0);
	dpbits(DpIntMsk, FifoS3MskBit, 0);
	dpbits(DpIntMsk, FifoS2MskBit, 0);
	dpbits(DpIntMsk, FifoS1MskBit, 0);
	dpbits(DpIntMsk, FifoS0MskBit, 0);
	dpbits(DpIntMsk, HpdIntMskBit, 0);
	dpbits(HotplugMsk, SinkIrqMskBit, 0);
	dpbits(HotplugMsk, HotPlugMskBit, 0);
	dpbits(HotplugMsk, HotUnplugMskBit, 0);
	dpbits(HotplugMsk, SinkUnplugErrMskBit, 0);
	delay(2);

	dpbits(DpPhyifCtrl, PhyBusyBypBit, PhyBusyBypBit);
	dpbits(DpMiscCtrl, EnhanceFramingEnBit, EnhanceFramingEnBit);
	dpbits(DpPhyifCtrl, NumLanesMask, 1<<NumLanesShift);
	dpbits(DpPhyifCtrl, PhyRateMask, 1<<PhyRateShift);

	/* initial pixel PLL: 148.5MHz, core PLL: 2.7Gbps */
	v = (1 << PllPredivShift)
		| ((99 & 0xFF) << PllFbdivLoShift)
		| (((99 >> 8) & 0xF) << PllFbdivHiShift)
		| PllDacPdBit | PllDsmPdBit
		| PllDownspreadBit | PllDisableSscgBit;
	dpwr(PrePll0, v);
	dpwr(PrePll1, (0 << PllDivmShift) | (8 << PllDivauxShift));
	dpwr(PrePll2, (1 << PllDivpShift) | PrePllDpEnBit);
	dpwr(PrePll3, 0);
	dpwr(PrePll0, v | PllOutputNormalBit);

	v = (2 << MpllPredivShift)
		| ((225 & 0xFF) << MpllFbdivLoShift)
		| (((225 >> 8) & 0xF) << MpllFbdivHiShift)
		| MpllDacPdBit | MpllDsmPdBit
		| MpllDownspreadBit | MpllDisableSscgBit;
	dpwr(CorePll0, v | MpllPdBit);
	delay(2);
	dpwr(CorePll1, 0);
	dpwr(CorePll2, MpllVcoclkDiv8EnBit | MpllPostdivEnBit);
	dpwr(CorePll3, 21 << MpllClkdiv16mShift);
	dpwr(PrePll2, dprd(PrePll2) | PrePllLockBypenBit);
	dpwr(CorePll0, v);
	delay(2);

	dpbits(DpPhyifCtrl, XmitEnableMask, 3<<XmitEnableShift);
	delay(2);

	for(tries = 1000; tries > 0; tries--){
		if((dprd(PrePll0) & PixelPllLockBit) &&
		   (dprd(CorePll0) & CorePllLockBit))
			break;
		microdelay(100);
	}
	if(tries == 0)
		print("dpuk3edp0: PLL lock TIMED OUT: pixel=%d core=%d\n",
			(dprd(PrePll0) & PixelPllLockBit) != 0,
			(dprd(CorePll0) & CorePllLockBit) != 0);

	/* analog TX calibration */
	dpwr(AnaTxModePresel, 0);
	dpbits(AnaRtcal, 0x7F<<RtcalFreqdivHShift,
		((ClkDiv>>8)&0x7F)<<RtcalFreqdivHShift);
	dpbits(AnaRtcal, RtcalBypassBit, RtcalBypassBit);
	dpbits(AnaRtcal, 0xFF<<RtcalFreqdivLShift,
		(ClkDiv&0xFF)<<RtcalFreqdivLShift);
	dpbits(AnaRtcal, 3<<RtcalBgSelShift, 0);

	dpwr(AnaTxRtm, 0);
	dpbits(AnaRtcal, RtcalBypassBit, RtcalBypassBit);
	dpbits(AnaRtcal, RtcalBypassBit, 0);
	delay(100);

	dpbits(AnaTxPostselPreMode,
		(1<<TxModePreD3Shift)|(1<<TxModePreD2Shift)|
		(1<<TxModePreD1Shift)|(1<<TxModePreD0Shift)|
		(1<<TxModeDeD3Shift)|(1<<TxModeDeD2Shift)|
		(1<<TxModeDeD1Shift)|(1<<TxModeDeD0Shift)|
		(TxPre<<TxPostselPreD3Shift)|(TxPre<<TxPostselPreD2Shift)|
		(TxPre<<TxPostselPreD1Shift)|(TxPre<<TxPostselPreD0Shift),
		(1<<TxModePreD3Shift)|(1<<TxModePreD2Shift)|
		(1<<TxModePreD1Shift)|(1<<TxModePreD0Shift)|
		(1<<TxModeDeD3Shift)|(1<<TxModeDeD2Shift)|
		(1<<TxModeDeD1Shift)|(1<<TxModeDeD0Shift)|
		(TxPre<<TxPostselPreD3Shift)|(TxPre<<TxPostselPreD2Shift)|
		(TxPre<<TxPostselPreD1Shift)|(TxPre<<TxPostselPreD0Shift));

	dpwr(AnaTxIselDrvHi,
		(MIsel<<TxIselD3Shift)|(MIsel<<TxIselD2Shift));
	dpbits(AnaTxMainselIselLo,
		(0x1F<<TxMainselD2Shift)|(0x1F<<TxMainselD3Shift)|
		(0xF<<TxIselD1Shift)|(0xF<<TxIselD0Shift),
		(MMainsel<<TxMainselD2Shift)|(MMainsel<<TxMainselD3Shift)|
		(MIsel<<TxIselD1Shift)|(MIsel<<TxIselD0Shift));
	dpbits(AnaTxPostselMainsel,
		(0xF<<TxPostselD1Shift)|(0xF<<TxPostselD0Shift)|
		(0xF<<TxPostselD3Shift)|(0xF<<TxPostselD2Shift)|
		(0x1F<<TxMainselD0Shift)|(0x1F<<TxMainselD1Shift),
		(MPost<<TxPostselD1Shift)|(MPost<<TxPostselD0Shift)|
		(MPost<<TxPostselD3Shift)|(MPost<<TxPostselD2Shift)|
		(MMainsel<<TxMainselD0Shift)|(MMainsel<<TxMainselD1Shift));
	dpbits(AnaTxModePresel,
		(1<<TxModeD3Shift)|(1<<TxModeD2Shift)|
		(1<<TxModeD1Shift)|(1<<TxModeD0Shift)|
		(7<<TxPreselD1Shift)|(7<<TxPreselD0Shift)|
		(7<<TxPreselD3Shift)|(7<<TxPreselD2Shift),
		(TxMode<<TxModeD3Shift)|(TxMode<<TxModeD2Shift)|
		(TxMode<<TxModeD1Shift)|(TxMode<<TxModeD0Shift)|
		(MPre<<TxPreselD1Shift)|(MPre<<TxPreselD0Shift)|
		(MPre<<TxPreselD3Shift)|(MPre<<TxPreselD2Shift));

	dpbits(AnaTxAuxRxVsel, 3<<AuxRxVselShift, 0);

	dpbits(AnaTxEnLdo,
		(1<<EnLdoD3Shift)|(1<<EnLdoD2Shift)|
		(1<<EnLdoD1Shift)|(1<<EnLdoD0Shift)|
		(1<<EnDrvD3Shift)|(1<<EnDrvD2Shift)|
		(1<<EnDrvD1Shift)|(1<<EnDrvD0Shift),
		(1<<EnLdoD3Shift)|(1<<EnLdoD2Shift)|
		(1<<EnLdoD1Shift)|(1<<EnLdoD0Shift)|
		(1<<EnDrvD3Shift)|(1<<EnDrvD2Shift)|
		(1<<EnDrvD1Shift)|(1<<EnDrvD0Shift));
	dpbits(AnaTxEnP2s,
		(1<<EnP2sD3Shift)|(1<<EnP2sD2Shift)|
		(1<<EnP2sD1Shift)|(1<<EnP2sD0Shift),
		(1<<EnP2sD3Shift)|(1<<EnP2sD2Shift)|
		(1<<EnP2sD1Shift)|(1<<EnP2sD0Shift));
	dpbits(AnaBgEn, 1<<BgEnShift, 1<<BgEnShift);
	dpbits(AnaRtcal, 1<<AnaBgEnRcalShift, 1<<AnaBgEnRcalShift);

	/* leave the PHY powered down until the mode is configured */
	dpbits(DpVideoCtrl, VideoStreamEnBit, 0);
	dpbits(DpPhyifCtrl, XmitEnableMask, 0);
	delay(2);
	dpbits(PrePll0, PllPdBit, PllPdBit);
	delay(2);
	dpbits(DpResetCtrl, AuxResetBit, AuxResetBit);
	delay(5);
	dpbits(DpResetCtrl, AuxResetBit, 0);
	delay(2);
	print("dpuk3edp0: devinit done\n");
}

static void
dpuk3phycycle(void)
{
	ulong v;
	int tries, lc;

	dpuk3edppxclkmux();

	dpbits(DpVideoCtrl, VideoStreamEnBit, 0);
	dpbits(DpPhyifCtrl, XmitEnableMask, 0);
	delay(2);
	dpbits(PrePll0, PllPdBit, PllPdBit);
	delay(2);
	dpbits(DpResetCtrl, AuxResetBit, AuxResetBit);
	delay(5);
	dpbits(DpResetCtrl, AuxResetBit, 0);
	delay(2);

	lc = lanes == 4 ? 2 : lanes == 2 ? 1 : 0;
	v = dprd(DpPhyifCtrl);
	v = (v & ~NumLanesMask) | ((ulong)lc << NumLanesShift);
	v = (v & ~PhyRateMask) | ((ulong)phyrate << PhyRateShift);
	dpwr(DpPhyifCtrl, v);

	v = ((ulong)pixpll.prediv << PllPredivShift)
		| ((ulong)(pixpll.fbdiv & 0xFF) << PllFbdivLoShift)
		| ((ulong)((pixpll.fbdiv >> 8) & 0xF) << PllFbdivHiShift)
		| ((pixpll.frac_pd & 2) ? PllDacPdBit : 0)
		| ((pixpll.frac_pd & 1) ? PllDsmPdBit : 0)
		| PllDownspreadBit | PllDisableSscgBit;
	dpwr(PrePll0, v);
	dpwr(PrePll1, ((ulong)pixpll.divm << PllDivmShift)
		| ((ulong)pixpll.divaux << PllDivauxShift));
	dpwr(PrePll2, (pixpll.div5en ? PllDiv5EnBit : 0)
		| ((ulong)pixpll.divp << PllDivpShift)
		| PrePllDpEnBit);
	dpwr(PrePll3,
		((ulong)(pixpll.frac & 0xFF) << 16)
		| ((ulong)((pixpll.frac >> 8) & 0xFF) << 8)
		| (ulong)((pixpll.frac >> 16) & 0xFF));
	dpwr(PrePll0, v | PllOutputNormalBit);

	v = ((ulong)coreprediv << MpllPredivShift)
		| ((ulong)(corefbdiv & 0xFF) << MpllFbdivLoShift)
		| ((ulong)((corefbdiv >> 8) & 0xF) << MpllFbdivHiShift)
		| MpllDacPdBit | MpllDsmPdBit
		| MpllDownspreadBit | MpllDisableSscgBit;
	dpwr(CorePll0, v | MpllPdBit);
	delay(2);
	dpwr(CorePll1, 0);
	dpwr(CorePll2, (corevcodiv8 ? MpllVcoclkDiv8EnBit : 0)
		| (corepostdiven ? MpllPostdivEnBit : 0));
	dpwr(CorePll3, (ulong)coreclk16m << MpllClkdiv16mShift);
	dpwr(PrePll2, dprd(PrePll2) | PrePllLockBypenBit);
	dpwr(CorePll0, v);
	delay(2);

	v = dprd(DpPhyifCtrl);
	v = (v & ~XmitEnableMask) | (((1<<lanes)-1) << XmitEnableShift);
	dpwr(DpPhyifCtrl, v);
	delay(2);

	for(tries = 1000; tries > 0; tries--){
		if((dprd(PrePll0) & PixelPllLockBit) &&
		   (dprd(CorePll0) & CorePllLockBit))
			break;
		microdelay(100);
	}
	if(!dpuk3quiet)
		print("dpuk3edp0: phy cycle lock pixel=%d core=%d\n",
			(dprd(PrePll0) & PixelPllLockBit) != 0,
			(dprd(CorePll0) & CorePllLockBit) != 0);
}

static void
dpuk3dp(void)
{
	vlong tu, hbnum;
	int hblank, tuint, tufrac, inithresh, tries, nlanes;
	ulong hpd, phyif;
	uchar edpcfg;

	if(dp == nil && !mappeddp())
		return;

	hpd = 0;
	for(tries = 300; tries > 0; tries--){
		hpd = dprd(DpHpdStatus) & HpdInStatus;
		if(hpd != 0)
			break;
		delay(10);
	}
	if(hpd == 0)
		dpbits(DpMiscCtrl, ForceHpdBit, ForceHpdBit);

	phyif = dprd(DpPhyifCtrl);
	switch((phyif & NumLanesMask) >> NumLanesShift){
	case 0: nlanes = 1; break;
	case 1: nlanes = 2; break;
	case 2: nlanes = 4; break;
	default: nlanes = 0; break;
	}
	if(nlanes > 0){
		phyif = (phyif & ~XmitEnableMask)
			| (((1<<nlanes)-1) << XmitEnableShift);
		dpwr(DpPhyifCtrl, phyif);
	}

	dpuk3phycycle();

	/* eDP mode and the panel's eDP configuration */
	dpbits(DpMiscCtrl, EnableEdpBit, EnableEdpBit);
	dpbits(DpVideoCtrl, StreamEncEnBit, StreamEncEnBit);
	if(dpuk3auxread(DpcdEdpConfigSet, &edpcfg, 1) == 0){
		edpcfg |= 1;
		if(dpuk3auxwrite(DpcdEdpConfigSet, &edpcfg, 1) < 0 && !dpuk3quiet)
			print("dpuk3edp0: eDP configuration write failed\n");
	}else if(!dpuk3quiet)
		print("dpuk3edp0: eDP configuration read failed\n");

	if(dpuk3linktrain() < 0 && !dpuk3quiet)
		print("dpuk3edp0: link training did not complete, proceeding to MSA\n");

	dpwr(DpVideoCtrl, (dprd(DpVideoCtrl) & ~VideoMappingMask)
		| (MapRgb8bit << VideoMappingShift));
	dpwr(DpPolarity, (dprd(DpPolarity) & ~(VsyncPolarity|HsyncPolarity))
		| VsyncPolarity | HsyncPolarity);

	dpwr(DpVactiveVblank, (dpumode.h<<16)
		| (dpumode.vfp+dpumode.vs+dpumode.vbp));
	hblank = dpumode.hfp + dpumode.hs + dpumode.hbp;
	dpwr(DpHblankHactive, (hblank<<16) | dpumode.w);
	dpwr(DpFrontHsync, (dpumode.hfp<<16) | dpumode.hs);
	dpwr(DpFrontVsync, (dpumode.vfp<<16) | dpumode.vs);
	dpwr(DpStartxy, ((dpumode.hs+dpumode.hbp)<<16)
		| (dpumode.vs+dpumode.vbp));

	dpwr(DpMisc0, Misc0Rgb8bit);
	dpwr(DpNvidMisc1, 0);

	tu = (vlong)dpumode.clock*24*800 / ((vlong)lanes*linkrate);
	tuint = tu/10;
	tufrac = tu%10;
	inithresh = tuint < 6 ? 32 : (hblank < 80 ? 12 : 16);
	hbnum = (vlong)hblank*linkrate / (40*dpumode.clock);
	dpwr(DpTuReg,
		(dprd(DpTuReg) & ~((0x7Ful<<TuIntShift)|(0xFul<<TuFracShift)
					|(0x1FFul<<InitThreshShift)))
		| (tuint<<TuIntShift) | (tufrac<<TuFracShift)
		| (inithresh<<InitThreshShift));
	dpwr(DpHblankInterval,
		(dprd(DpHblankInterval) & ~(0xFFFFul<<HblankIntervalShift))
		| ((ulong)hbnum<<HblankIntervalShift));

	dpwr(DpPhyifCtrl, dprd(DpPhyifCtrl) | PhySscDisBit);
	dpwr(RegVidClkSel, dprd(RegVidClkSel) & ~RegVidClkSelBit);
	dpwr(VidBistEn, 0);

	dpwr(DpVideoCtrl, dprd(DpVideoCtrl) | VideoStreamEnBit);
	if(!dpuk3quiet)
		print("dpuk3edp0: video on\n");
}

/* AUX channel and DPCD access */
static int
auxxfer(int cmd, ulong addr, uchar *buf, int len)
{
	ulong data[4], v;
	int i, tries, iswr, isrd;

	if(len < 1 || len > AuxMaxLen)
		return -1;
	if(!mappeddp())
		return -1;
	iswr = cmd == AuxCmdWrite || cmd == AuxCmdI2cWrite;
	isrd = cmd == AuxCmdRead || cmd == AuxCmdI2cRead;

	if(iswr){
		memset(data, 0, sizeof data);
		for(i = 0; i < len; i++)
			data[i/4] |= (ulong)buf[i] << ((i%4)*8);
		dpwr(DpAuxData1, data[0]);
		dpwr(DpAuxData2, data[1]);
		dpwr(DpAuxData3, data[2]);
		dpwr(DpAuxData4, data[3]);
	}

	dpwr(DpAuxCfg, (dprd(DpAuxCfg) & ~(0xFul<<AuxLenShift))
		| ((ulong)(len-1)<<AuxLenShift));
	dpwr(DpAuxCfg, (dprd(DpAuxCfg) & ~(0xFFFFFul<<AuxAddrShift))
		| (addr<<AuxAddrShift));
	dpwr(DpAuxCfg, (dprd(DpAuxCfg) & ~AuxCmdMask) | (cmd&AuxCmdMask));
	dpwr(DpAuxStart, 0);
	dpwr(DpAuxStart, AuxStartBit);

	for(tries = AuxTimeoutMs*10; tries > 0; tries--){
		if(dprd(DpAuxIntSta) & AuxReplyEventBit)
			break;
		microdelay(100);
	}
	if(tries == 0){
		if(!dpuk3quiet)
			print("dpuk3edp0: aux timeout cmd %d addr %#lux len %d\n",
				cmd, addr, len);
		return -1;
	}

	v = dprd(DpAuxReply);
	dpwr(DpAuxIntSta, AuxReplyEventBit);
	if(((v & AuxReplyStatusMask) >> AuxReplyStatusShift) != AuxAck){
		if(!dpuk3quiet)
			print("dpuk3edp0: aux reply %#lux cmd %d addr %#lux len %d\n",
				v, cmd, addr, len);
		return -1;
	}
	if(isrd){
		data[0] = dprd(DpAuxData1);
		data[1] = dprd(DpAuxData2);
		data[2] = dprd(DpAuxData3);
		data[3] = dprd(DpAuxData4);
		for(i = 0; i < len; i++)
			buf[i] = (data[i/4] >> ((i%4)*8)) & 0xFF;
	}
	return 0;
}

static int
dpuk3auxread(ulong addr, uchar *buf, int len)
{
	return auxxfer(AuxCmdRead, addr, buf, len);
}

static int
dpuk3auxwrite(ulong addr, uchar *buf, int len)
{
	return auxxfer(AuxCmdWrite, addr, buf, len);
}

static int
dpuk3i2cread(uchar dev, uchar off, uchar *buf, int len)
{
	int i;

	for(i = 0; i < 3; i++){
		if(auxxfer(AuxCmdI2cWrite, dev, &off, 1) == 0
		&& auxxfer(AuxCmdI2cRead, dev, buf, len) == 0)
			return 0;
		delay(10);
	}
	return -1;
}

static int
dpuk3edidread(uchar *edid, int n)
{
	int off, chunk, tries;

	if(n > 256)
		n = 256;
	for(tries = 0; tries < 3; tries++){
		for(off = 0; off < n; off += chunk){
			chunk = n - off;
			if(chunk > 16)
				chunk = 16;
			if(dpuk3i2cread(0x50, off, edid+off, chunk) < 0)
				break;
		}
		if(off == n && edid[0] == 0 && edid[1] == 0xFF
		   && edid[7] == 0)
			return n;
		delay(50);
	}
	return -1;
}

static int
modefits(Mode *m)
{
	Pixpll tmp;

	if(m->w <= 0 || m->h <= 0 || m->clock <= 0)
		return 0;
	if((uvlong)m->w*m->h*4 > FbReserve)
		return 0;
	if(!linkfits(m->clock))
		return 0;
	return pixpllcalc(&tmp, m->clock) == 0;
}

static void
dpuk3choosemode(void)
{
	int i, n;

	if((k3edidn = dpuk3edidread(k3edid, sizeof k3edid)) < 0){
		k3edidn = 0;
		print("dpuk3edp0: no EDID; using %dx%d@%d\n",
			dpumode.w, dpumode.h, dpumode.clock);
		return;
	}
	n = edidmodes(k3edid, k3modes, nelem(k3modes));
	n += edidcea(k3edid, sizeof k3edid, k3modes+n,
		nelem(k3modes)-n);
	k3nmodes = n;
	print("dpuk3edp0: EDID %d timing(s):", n);
	for(i = 0; i < n; i++)
		print(" %dx%d@%d", k3modes[i].w, k3modes[i].h, k3modes[i].clock);
	print("\n");
	for(i = 0; i < n; i++){
		if(modefits(&k3modes[i])){
			dpumode = k3modes[i];
			print("dpuk3edp0: selected %dx%d@%d\n",
				dpumode.w, dpumode.h, dpumode.clock);
			return;
		}
	}
	print("dpuk3edp0: no usable timing; using %dx%d@%d\n",
		dpumode.w, dpumode.h, dpumode.clock);
}

static int
k3edidread(uchar *buf, int n)
{
	if(k3edidn <= 0)
		return -1;
	if(n > k3edidn)
		n = k3edidn;
	memmove(buf, k3edid, n);
	return n;
}

static int
k3modesread(Mode *m, int max)
{
	int i, n;

	n = 0;
	for(i = 0; i < k3nmodes && n < max; i++)
		if(modefits(&k3modes[i]))
			m[n++] = k3modes[i];
	return n;
}

static Mode*
k3curmode(void)
{
	return &dpumode;
}

static int
dpuk3setlink(int clock)
{
	if(pixpllcalc(&pixpll, clock) < 0)
		return -1;
	if(linkchoose(clock) < 0)
		return -1;
	lcdpxclk(clock);
	if(!dpuk3quiet)
		print("dpuk3edp0: clock %d kHz: pre %d fb %d frac %d divm %d divaux %d divp %d; link %d kHz x %d\n",
			clock, pixpll.prediv, pixpll.fbdiv, pixpll.frac,
			pixpll.divm, pixpll.divaux, pixpll.divp,
			linkrate, lanes);
	return 0;
}

static char*
k3setmode(Mode *m)
{
	char *err;
	uvlong fb;

	if(!modefits(m))
		return "mode not supported";
	qlock(&linklock);
	err = screenresize(m->w, m->h, m->w*4);
	if(err == nil){
		if(dpuk3setlink(m->clock) < 0)
			err = "no pixel clock";
		else {
			dpumode = *m;
			fb = dpuk3fbaddr(m->w, m->h, m->w*4);
			dpuk3mode(fb, m->w*4);
			dpuk3dp();
		}
	}
	qunlock(&linklock);
	return err;
}

static Screenops k3ops = {
	"spacemit-dpu",
	k3edidread,
	k3modesread,
	k3curmode,
	k3setmode,
	nil,
	nil,
	nil,
	edp0brightness,
};

static void
k3screenops(void)
{
	screenops = &k3ops;
}

/* Link training */
static void
settrainingpattern(int tp)
{
	uchar dpcdpat;
	ulong v;

	v = dprd(DpPhyifCtrl);
	v = (v & ~TpsSelMask) | ((ulong)tp<<TpsSelShift);
	dpwr(DpPhyifCtrl, v);

	if(tp == TpDisable)
		dpbits(DpMiscCtrl, ScramblerDisableBit, 0);
	else
		dpbits(DpMiscCtrl, ScramblerDisableBit, ScramblerDisableBit);

	dpcdpat = tp;
	if(tp != TpDisable)
		dpcdpat |= 1<<5;
	dpuk3auxwrite(DpcdTrainingPatternSet, &dpcdpat, 1);
}

static void
traindelay(uchar rdinterval, int defaultus)
{
	int interval;

	interval = rdinterval & 0x7F;
	if(interval == 0)
		microdelay(defaultus);
	else if(interval <= 4)
		microdelay(interval*4000);
	else
		microdelay(defaultus);
}

static uchar
lanestatus(uchar *status, int lane)
{
	return (status[lane/2] >> ((lane%2)*4)) & 0xF;
}

static int
alllanes(uchar *status, int bits)
{
	int lane;

	for(lane = 0; lane < lanes; lane++)
		if((lanestatus(status, lane) & bits) != bits)
			return 0;
	return 1;
}

static int
clockrecovery(uchar *dpcd)
{
	uchar trainset[4] = {0, 0, 0, 0};
	uchar status[2], adj[2];
	uchar v, p;
	int lane, retries;

	if(dpuk3auxwrite(DpcdTrainingLane0Set, trainset, lanes) < 0)
		return -1;
	settrainingpattern(Tp1);

	for(retries = 0; retries < MaxTrainRetries; retries++){
		traindelay(dpcd[DpcdTrainingAuxRdInterval], 100);
		if(dpuk3auxread(DpcdLane01Status, status, (lanes+1)/2) < 0){
			settrainingpattern(TpDisable);
			return -1;
		}
		if(alllanes(status, StatusCrDoneBit))
			return 0;
		if(dpuk3auxread(DpcdAdjustRequestLane01, adj, (lanes+1)/2) < 0){
			settrainingpattern(TpDisable);
			return -1;
		}
		for(lane = 0; lane < lanes; lane++){
			v = lanestatus(adj, lane) & 0x3;
			p = (lanestatus(adj, lane) >> 2) & 0x3;
			trainset[lane] = v | (p<<TrainPreEmphasisShift);
		}
		if(dpuk3auxwrite(DpcdTrainingLane0Set, trainset, lanes) < 0){
			settrainingpattern(TpDisable);
			return -1;
		}
	}
	if(!dpuk3quiet)
		print("dpuk3edp0: clock recovery failed\n");
	settrainingpattern(TpDisable);
	return -1;
}

static int
channeleq(uchar *dpcd)
{
	uchar trainset[4] = {0, 0, 0, 0};
	uchar status[3], adj[2];
	uchar v, p;
	int lane, retries, tp;

	tp = (dpcd[DpcdMaxLaneCount] & Tps3SupportedBit) ? Tp3 : Tp2;
	if(!dpuk3quiet)
		print("dpuk3edp0: channel eq using TPS%d\n", tp);
	settrainingpattern(tp);

	for(retries = 0; retries < MaxTrainRetries; retries++){
		traindelay(dpcd[DpcdTrainingAuxRdInterval], 400);
		if(dpuk3auxread(DpcdLane01Status, status, (lanes+1)/2) < 0){
			settrainingpattern(TpDisable);
			return -1;
		}
		if(dpuk3auxread(DpcdLaneAlignStatusUpdated, &status[2], 1) < 0){
			settrainingpattern(TpDisable);
			return -1;
		}
		if(alllanes(status, StatusCrDoneBit|StatusChannelEqDoneBit|
						StatusSymbolLockedBit)
		   && (status[2] & InterlaneAlignDoneBit)){
			settrainingpattern(TpDisable);
			return 0;
		}
		if(dpuk3auxread(DpcdAdjustRequestLane01, adj, (lanes+1)/2) < 0){
			settrainingpattern(TpDisable);
			return -1;
		}
		for(lane = 0; lane < lanes; lane++){
			v = lanestatus(adj, lane) & 0x3;
			p = (lanestatus(adj, lane) >> 2) & 0x3;
			trainset[lane] = v | (p<<TrainPreEmphasisShift);
		}
		if(dpuk3auxwrite(DpcdTrainingLane0Set, trainset, lanes) < 0){
			settrainingpattern(TpDisable);
			return -1;
		}
	}
	if(!dpuk3quiet)
		print("dpuk3edp0: channel eq failed\n");
	settrainingpattern(TpDisable);
	return -1;
}

static int
dpuk3linktrain(void)
{
	uchar dpcd[16], linkcfg[2];

	if(!mappeddp())
		return -1;
	if(dpuk3auxread(0x0000, dpcd, sizeof dpcd) < 0){
		if(!dpuk3quiet)
			print("dpuk3edp0: receiver cap read failed\n");
		return -1;
	}
	if(!dpuk3quiet)
		print("dpuk3edp0: DPCD rev %#ux max_rate %#ux max_lanes %#ux\n",
			dpcd[0], dpcd[1], dpcd[2]&0x1F);

	linkcfg[0] = linkbw;
	linkcfg[1] = lanes | (dpcd[DpcdMaxLaneCount] & 0x80);
	if(dpuk3auxwrite(DpcdLinkBwSet, linkcfg, 2) < 0){
		if(!dpuk3quiet)
			print("dpuk3edp0: link config write failed\n");
		return -1;
	}
	if(!dpuk3quiet)
		print("dpuk3edp0: link %#ux, %d lanes\n", linkcfg[0], lanes);
	if(clockrecovery(dpcd) < 0)
		return -1;
	if(channeleq(dpcd) < 0)
		return -1;
	if(!dpuk3quiet)
		print("dpuk3edp0: link training successful\n");
	return 0;
}

static void
dpuk3mode(uvlong addr, ulong stride)
{
	if(saturn == nil){
		saturn = vmap(SaturnPhys, SaturnSize);
		if(saturn == nil){
			print("dpuk3edp0: vmap %#llux failed\n", SaturnPhys);
			return;
		}
	}
	*(ulong*)(saturn + Cmp1Base + CmpEnable) = 1;
	*(ulong*)(saturn + Tmg0Base + TmgHfp) = dpumode.hfp<<16;
	*(ulong*)(saturn + Tmg0Base + TmgHsBp) = dpumode.hs | (dpumode.hbp<<16);
	*(ulong*)(saturn + Tmg0Base + TmgVfpVs) = dpumode.vfp | (dpumode.vs<<16);
	*(ulong*)(saturn + Tmg0Base + TmgVbpHact) = dpumode.vbp | (dpumode.w<<16);
	*(ulong*)(saturn + Tmg0Base + TmgVact) = dpumode.h;
	*(ulong*)(saturn + Tmg0Base + TmgCtrl) = TmgCtrlVal;
	*(ulong*)(saturn + Tmg0Base + TmgUser) = OutfmtRgb888<<12;
	*(ulong*)(saturn + Tmg0Base + TmgVsAlignHs) = 1;

	*(ulong*)(saturn + Rdma0Base + DmaTopTune) = 0x840;
	*(ulong*)(saturn + Rdma0Base + Rdma0Mode) = 0xf00217c;
	*(ulong*)(saturn + Rdma0Base + Rdma0Addr0Lo) = (ulong)addr;
	*(ulong*)(saturn + Rdma0Base + Rdma0Addr0Hi) = (addr>>32) & 3;
	*(ulong*)(saturn + Rdma0Base + Rdma0Stride) = stride & 0xFFFF;
	*(ulong*)(saturn + Rdma0Base + Rdma0ImgSize) = dpumode.w | (dpumode.h<<16);
	*(ulong*)(saturn + Rdma0Base + Rdma0BboxStart) = 0;
	*(ulong*)(saturn + Rdma0Base + Rdma0BboxEnd) =
		(dpumode.w-1) | ((dpumode.h-1)<<16);
	*(ulong*)(saturn + Rdma0Base + Rdma0Fmt) = FmtXrgb8888;
	*(ulong*)(saturn + Rdma0Base + Rdma0FbcMode) = 0;
	*(ulong*)(saturn + Rdma0Base + Rdma0Fbc) = 0x100001e0;

	*(ulong*)(saturn + Cmp1Base + CmpDstSize) = dpumode.w | (dpumode.h<<16);
	*(ulong*)(saturn + Cmp1Base + CmpLayer00AreaLr) = (dpumode.w-1)<<16;
	*(ulong*)(saturn + Cmp1Base + CmpLayer00AreaTb) = (dpumode.h-1)<<16;
	*(ulong*)(saturn + Cmp1Base + CmpLayer00Ctrl) = 0xff03;
	*(ulong*)(saturn + Cmp1Base + PostPipeBypass) = 0;
	*(ulong*)(saturn + Cmp1Base + PostPipeSize) = dpumode.w | (dpumode.h<<16);

	*(ulong*)(saturn + SceneCtrlBase + SceneCtrl0) = SceneCtrl0Val;
	*(ulong*)(saturn + SceneCtrlBase + SceneCtrl3) = SceneCtrl3Val;
	*(ulong*)(saturn + SceneCtrlBase + SceneCtrl2) = 1;
	*(ulong*)(saturn + SceneCtrlBase + SceneCtrl4) = 1;
	coherence();

	print("dpuk3edp0: mode %dx%d@%d hfp %d hs %d hbp %d vfp %d vs %d vbp %d fb %#llux\n",
		dpumode.w, dpumode.h, dpumode.clock,
		dpumode.hfp, dpumode.hs, dpumode.hbp,
		dpumode.vfp, dpumode.vs, dpumode.vbp, addr);
}

static void
dpuk3monitor(void*)
{
	uchar dpcd[6];

	dpuk3retries = 0;
	dpuk3quiet = 1;
	for(;;){
		delay(1000);
		qlock(&linklock);
		if(dpuk3auxread(0x200, dpcd, sizeof dpcd) < 0
		   || dpcd[2] == 0){
			if(dpuk3retries == 0)
				print("dpuk3edp0: link lost, retraining\n");
			if(dpuk3retries < MaxTrainRetries){
				dpuk3dp();
				dpuk3retries++;
			}else{
				print("dpuk3edp0: link down, giving up\n");
				qunlock(&linklock);
				return;
			}
		}else if(dpuk3retries != 0){
			print("dpuk3edp0: link restored\n");
			dpuk3retries = 0;
		}
		qunlock(&linklock);
	}
}

void
dpuk3edp0(void)
{
	uvlong fbaddr;

	gpiok3init();
	edp0pads();
	gpioout(PinPower, 1);
	delay(50);
	edp0backlight();
	dpuk3pwron();
	dpuk3init();
	dpuk3devinit();
	dpuk3choosemode();
	if(dpuk3setlink(dpumode.clock) < 0)
		print("dpuk3edp0: no link config for %d kHz\n", dpumode.clock);
	fbaddr = dpuk3fbaddr(dpumode.w, dpumode.h, dpumode.w*4);
	dpuk3mode(fbaddr, dpumode.w*4);
	dpuk3dp();
	gpioout(PinEnable, 1);
	k3screenops();
	kproc("dpuk3mon", dpuk3monitor, nil);
}
