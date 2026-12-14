#include "ti_msp_dl_config.h"
#include "motor.h"
#include "track_uart.h"
#include "track_control.h"
#include <stdint.h>

static void DelayMs(uint32_t ms)
{
    while (ms > 0U)
    {
        delay_cycles(CPUCLK_FREQ / 1000U);
        ms--;
    }
}

int main(void)
{
    uint32_t receiveTimeout;

    SYSCFG_DL_init();

    Motor_Init();
    Motor_Stop();

    TrackUART_Init();

    DelayMs(21000U);

    TrackUART_RequestDigitalData();
    DelayMs(100U);
    TrackUART_RequestDigitalData();

    receiveTimeout = 5000U;

    while ((receiveTimeout > 0U) &&
           (TrackUART_HasValidFrame() == 0U))
    {
        DelayMs(1U);
        receiveTimeout--;
    }

    if (TrackUART_HasValidFrame() == 0U)
    {
        Motor_Stop();

        while (1)
        {
            Motor_Stop();
        }
    }

    TrackControl_Init();

    while (1)
    {
        TrackControl_Update();
        DelayMs(2U);
    }
}