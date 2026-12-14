#include "board.h"
#include "ti/driverlib/m0p/dl_core.h"

void delay_us(int us)
{
    if (us <= 0)
    {
        return;
    }

    delay_cycles((CPUCLK_FREQ / 1000000U) * (uint32_t)us);
}

void delay_ms(int ms)
{
    if (ms <= 0)
    {
        return;
    }

    delay_cycles((CPUCLK_FREQ / 1000U) * (uint32_t)ms);
}

void delay_1us(int us)
{
    delay_us(us);
}

void delay_1ms(int ms)
{
    delay_ms(ms);
}
