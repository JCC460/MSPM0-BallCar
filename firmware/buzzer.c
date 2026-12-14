#include "buzzer.h"

#include "ti_msp_dl_config.h"

#include <stdint.h>


static uint16_t g_buzzerRemainTicks = 0U;
static uint8_t g_buzzerIsOn = 0U;


/*
 * ?????????:
 *
 * PB0??? = ??
 * PB0??? = ??
 */

void Buzzer_On(void)
{
    DL_GPIO_setPins(
        SIGNALS_PORT,
        SIGNALS_BUZZER_PIN
    );

    g_buzzerIsOn = 1U;
}


void Buzzer_Off(void)
{
    DL_GPIO_clearPins(
        SIGNALS_PORT,
        SIGNALS_BUZZER_PIN
    );

    g_buzzerRemainTicks = 0U;
    g_buzzerIsOn = 0U;
}


void Buzzer_Init(void)
{
    Buzzer_Off();
}


void Buzzer_Beep(
    uint32_t durationMs)
{
    uint32_t ticks;

    /*
     * ?????10ms???
     */
    ticks =
        (durationMs + 9U) /
        10U;

    if (ticks == 0U)
    {
        ticks = 1U;
    }

    if (ticks > 65535U)
    {
        ticks = 65535U;
    }

    g_buzzerRemainTicks =
        (uint16_t)ticks;

    Buzzer_On();
}


void Buzzer_Update10ms(void)
{
    if (g_buzzerRemainTicks == 0U)
    {
        return;
    }

    g_buzzerRemainTicks--;

    if (g_buzzerRemainTicks == 0U)
    {
        Buzzer_Off();
    }
}


uint8_t Buzzer_IsOn(void)
{
    return g_buzzerIsOn;
}