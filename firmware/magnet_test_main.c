#include "ti_msp_dl_config.h"

#include "board.h"
#include "lcd_init.h"
#include "lcd.h"
#include "electromagnet.h"

#include <stdbool.h>
#include <stdint.h>


/*
 * KEY4??10K??:
 *
 * ???:PB13????
 * ??:  PB13???GND,????
 */
static bool KEY4_IsPressed(void)
{
    uint32_t pinValue;

    pinValue = DL_GPIO_readPins(
        KEY4_PORT,
        KEY4_BUTTON_PIN
    );

    return ((pinValue & KEY4_BUTTON_PIN) == 0U);
}


/*
 * ????????????
 */
static void LCD_ShowMagnetState(bool isOn)
{
    /*
     * ???????,???????
     */
    LCD_Fill(
        0,
        76,
        127,
        105,
        BLACK
    );

    LCD_ShowString(
        8,
        76,
        (const u8 *)"STATE:",
        WHITE,
        BLACK,
        16,
        0
    );

    if (isOn)
    {
        LCD_ShowString(
            64,
            76,
            (const u8 *)"ON",
            GREEN,
            BLACK,
            16,
            0
        );

        LCD_ShowString(
            8,
            104,
            (const u8 *)"MAGNET ACTIVE",
            YELLOW,
            BLACK,
            16,
            0
        );
    }
    else
    {
        LCD_ShowString(
            64,
            76,
            (const u8 *)"OFF",
            RED,
            BLACK,
            16,
            0
        );

        LCD_ShowString(
            8,
            104,
            (const u8 *)"MAGNET RELEASE",
            CYAN,
            BLACK,
            16,
            0
        );
    }
}


int main(void)
{
    /*
     * ???SysConfig????????
     */
    SYSCFG_DL_init();

    /*
     * ???LCD?
     */
    LCD_Init();

    LCD_Fill(
        0,
        0,
        LCD_W,
        LCD_H,
        BLACK
    );

    /*
     * ??????,?????
     */
    Electromagnet_Init();

    LCD_ShowString(
        8,
        8,
        (const u8 *)"MAGNET TEST",
        WHITE,
        BLACK,
        16,
        0
    );

    LCD_ShowString(
        8,
        36,
        (const u8 *)"KEY4 TOGGLE",
        CYAN,
        BLACK,
        16,
        0
    );

    LCD_ShowMagnetState(
        Electromagnet_IsOn()
    );

    /*
     * ?????????????
     */
    delay_ms(100);

    while (1)
    {
        /*
         * ??KEY4???
         */
        if (KEY4_IsPressed())
        {
            /*
             * ?????
             */
            delay_ms(20);

            if (KEY4_IsPressed())
            {
                /*
                 * ??????????:
                 *
                 * OFF ? ON
                 * ON  ? OFF
                 */
                Electromagnet_Toggle();

                LCD_ShowMagnetState(
                    Electromagnet_IsOn()
                );

                /*
                 * ???????
                 * ???????????
                 */
                while (KEY4_IsPressed())
                {
                    delay_ms(5);
                }

                /*
                 * ?????
                 */
                delay_ms(20);
            }
        }

        delay_ms(2);
    }
}