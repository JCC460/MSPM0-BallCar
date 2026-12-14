#include "electromagnet.h"
#include "ti_msp_dl_config.h"

static bool g_electromagnetOn = false;


void Electromagnet_Init(void)
{
    /*
     * MOSFET????????
     * ????????,?????????
     */
    DL_GPIO_clearPins(
        MAGNET_PORT,
        MAGNET_CTRL_PIN
    );

    g_electromagnetOn = false;
}


void Electromagnet_On(void)
{
    DL_GPIO_setPins(
        MAGNET_PORT,
        MAGNET_CTRL_PIN
    );

    g_electromagnetOn = true;
}


void Electromagnet_Off(void)
{
    DL_GPIO_clearPins(
        MAGNET_PORT,
        MAGNET_CTRL_PIN
    );

    g_electromagnetOn = false;
}


void Electromagnet_Toggle(void)
{
    if (g_electromagnetOn)
    {
        Electromagnet_Off();
    }
    else
    {
        Electromagnet_On();
    }
}


bool Electromagnet_IsOn(void)
{
    return g_electromagnetOn;
}