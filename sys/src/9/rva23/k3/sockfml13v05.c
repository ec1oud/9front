/*
 * DeepComputing FML13V05 (Framework 13 with a K3 mainboard)
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "k3fns.h"

static Gpiopin fml13v05pins[] = {
{23,	"SOC_eDP0_HPD"},
{35,	"WLAN_DISABLE"},
{41,	"WIFI_PWR_EN"},
{76,	"PCIE_E_PERSTn"},
{77,	"PCIE_E_WAKEn"},
{78,	"PCIE_E_CLKREQn"},
{101,	"SOC_eDP0_PWR_EN"},
{106,	"SOC_eDP0_BL_PWM"},
{118,	"SOC_eDP0_BL_EN"},
};

static void
fml13v05init(void)
{
	k3init();
	gpionames(fml13v05pins, nelem(fml13v05pins));
	dpuk3edp0();
	k3kbdinit();
}

Socmod sockfml13v05 = {
	"fml13v05",
	"deepcomputing,fml13v05",
	fml13v05init,
	k3wdtreset,
};
