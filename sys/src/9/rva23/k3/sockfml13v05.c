/*
 * DeepComputing FML13V05 (Framework 13 with a K3 mainboard)
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "k3fns.h"

/* i2c4 and touchpad interrupt pads from the DTB */
enum {
	PinctrlPhys	= 0xD401E000,
	PinctrlSize	= 0x1000,
	PadMux		= 7,
	PadDriveShift	= 9,
	PadDriveMask	= 0xf << PadDriveShift,
	PadPullMask	= 7 << 13,
	PadPullUp	= (1 << 14) | (1 << 15),
	PadDrive25mA	= 10,	/* 1.8V table */
	PadDrive25mA3v3	= 8,	/* 3.3V table */

	I2c4Scl		= 50,
	I2c4Sda		= 51,
	I2c4Func	= 5,
	Touchpadint	= 26,
	VccCamDmic	= 100,
};

static Gpiopin fml13v05pins[] = {
{23,	"SOC_eDP0_HPD"},
{26,	"TOUCHPAD_INT"},
{35,	"WLAN_DISABLE"},
{41,	"WIFI_PWR_EN"},
{76,	"PCIE_E_PERSTn"},
{77,	"PCIE_E_WAKEn"},
{78,	"PCIE_E_CLKREQn"},
{100,	"VCC_CAM_DMIC"},
{101,	"SOC_eDP0_PWR_EN"},
{106,	"SOC_eDP0_BL_PWM"},
{118,	"SOC_eDP0_BL_EN"},
};

static void
fml13v05pad(u32int *pinctrl, int pin, int mux, int drive, int pull)
{
	u32int v;

	v = pinctrl[pin];
	v &= ~(PadMux | PadDriveMask | PadPullMask);
	v |= (mux & PadMux) | ((drive & 0xf) << PadDriveShift) | (pull & PadPullMask);
	pinctrl[pin] = v;
}

static void
fml13v05pads(void)
{
	u32int *pinctrl;

	pinctrl = vmap(PinctrlPhys, PinctrlSize);
	if(pinctrl == nil){
		print("fml13v05: vmap pinctrl failed\n");
		return;
	}
	fml13v05pad(pinctrl, I2c4Scl, I2c4Func, PadDrive25mA, PadPullUp);
	fml13v05pad(pinctrl, I2c4Sda, I2c4Func, PadDrive25mA, PadPullUp);
	fml13v05pad(pinctrl, Touchpadint, 0, PadDrive25mA3v3, PadPullUp);
	fml13v05pad(pinctrl, VccCamDmic, 0, PadDrive25mA3v3, PadPullUp);
	coherence();
	vunmap(pinctrl, PinctrlSize);
	/* VCC_CAM_DMIC also powers the CM32183 ALS on i2c4 */
	gpioout(VccCamDmic, 1);
}

static void
fml13v05init(void)
{
	k3init();
	gpionames(fml13v05pins, nelem(fml13v05pins));
	fml13v05pads();
	dpuk3edp0();
	k3kbdinit();
}

Socmod sockfml13v05 = {
	"fml13v05",
	"deepcomputing,fml13v05",
	fml13v05init,
	k3wdtreset,
};
