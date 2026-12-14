#include "led.h"

#include "ti_msp_dl_config.h"

#include <stdint.h>


static uint8_t g_ledIsOn = 0U;


/*
 * ??LED??PB22?
 *
 * LED?????????VCC:
 * PB22??? = LED?
 * PB22??? = LED?
 */

void LED_On(void)
{
    DL_GPIO_clearPins(
        SIGNALS_PORT,
        SIGNALS_LED_PIN
    );

    g_ledIsOn = 1U;
}


void LED_Off(void)
{
    DL_GPIO_setPins(
        SIGNALS_PORT,
        SIGNALS_LED_PIN
    );

    g_ledIsOn = 0U;
}


void LED_Toggle(void)
{
    if (g_ledIsOn != 0U)
    {
        LED_Off();
    }
    else
    {
        LED_On();
    }
}


void LED_Init(void)
{
    /*
     * ??????LED?
     */
    LED_Off();
}


uint8_t LED_IsOn(void)
{
    return g_ledIsOn;
}