#include "lcd_init.h"

/*
 * ??????:
 *
 * LCD SCL  -> PB9  / SPI1 SCLK
 * LCD SDA  -> PB8  / SPI1 PICO
 * LCD RES  -> PB10
 * LCD DC   -> PB11
 * LCD CS   -> PB14
 * LCD BLK  -> PB26
 */

/*
 * GPIO?SPI???SYSCFG_DL_init()??????
 * ??????LCD????????
 */
void LCD_GPIO_Init(void)
{
    /* ????? */
    LCD_CS_Set();

    /* ?????? */
    LCD_DC_Set();

    /* ?????? */
    LCD_RES_Set();

    /* ?????????? */
    LCD_BLK_Clr();
}


/*
 * ??SPI1???????
 *
 * ??SPI??:
 * PB9 = SCLK
 * PB8 = PICO/MOSI
 *
 * ??????PB14??GPIO,
 * ???SysConfig?????PA2???CS0?
 */
void LCD_Writ_Bus(u8 dat)
{
    uint8_t recvData;

    /* ??LCD */
    LCD_CS_Clr();

    /* ??SPI?? */
    while (DL_SPI_isBusy(SPI_LCD_INST))
    {
    }

    /* ?????? */
    DL_SPI_transmitData8(SPI_LCD_INST, dat);

    /* ?????????? */
    while (DL_SPI_isBusy(SPI_LCD_INST))
    {
    }

    /*
     * SPI????????????????
     * ????,????FIFO?????
     */
    recvData = DL_SPI_receiveData8(SPI_LCD_INST);
    (void)recvData;

    /* ????LCD */
    LCD_CS_Set();
}


/*
 * ????8????
 */
void LCD_WR_DATA8(u8 dat)
{
    LCD_DC_Set();
    LCD_Writ_Bus(dat);
}


/*
 * ????16???,???????
 */
void LCD_WR_DATA(u16 dat)
{
    LCD_DC_Set();

    LCD_Writ_Bus((u8)(dat >> 8));
    LCD_Writ_Bus((u8)dat);
}


/*
 * ???????
 */
void LCD_WR_REG(u8 dat)
{
    LCD_DC_Clr();

    LCD_Writ_Bus(dat);

    LCD_DC_Set();
}


/*
 * ??LCD?????
 */
void LCD_Address_Set(
    u16 x1,
    u16 y1,
    u16 x2,
    u16 y2
)
{
    if ((USE_HORIZONTAL == 0) ||
        (USE_HORIZONTAL == 1))
    {
        /* ????? */
        LCD_WR_REG(0x2A);

        LCD_WR_DATA(x1 + 2U);
        LCD_WR_DATA(x2 + 2U);

        /* ????? */
        LCD_WR_REG(0x2B);

        LCD_WR_DATA(y1 + 1U);
        LCD_WR_DATA(y2 + 1U);

        /* ????? */
        LCD_WR_REG(0x2C);
    }
    else
    {
        /* ???? */
        LCD_WR_REG(0x2A);

        LCD_WR_DATA(x1 + 1U);
        LCD_WR_DATA(x2 + 1U);

        LCD_WR_REG(0x2B);

        LCD_WR_DATA(y1 + 2U);
        LCD_WR_DATA(y2 + 2U);

        LCD_WR_REG(0x2C);
    }
}


/*
 * ST7735????
 */
void LCD_Init(void)
{
    LCD_GPIO_Init();

    delay_ms(50);

    /*
     * ?????
     */
    LCD_RES_Clr();
    delay_ms(200);

    LCD_RES_Set();
    delay_ms(300);

    /*
     * ?????
     * ??????BLK??PB26?
     */
    LCD_BLK_Set();
    delay_ms(100);

    /*
     * ?????
     */
    LCD_WR_REG(0x01);
    delay_ms(150);

    /*
     * ?????
     */
    LCD_WR_REG(0x11);
    delay_ms(150);

    /*
     * ?????
     */
    LCD_WR_REG(0xB1);
    LCD_WR_DATA8(0x05);
    LCD_WR_DATA8(0x3C);
    LCD_WR_DATA8(0x3C);

    LCD_WR_REG(0xB2);
    LCD_WR_DATA8(0x05);
    LCD_WR_DATA8(0x3C);
    LCD_WR_DATA8(0x3C);

    LCD_WR_REG(0xB3);
    LCD_WR_DATA8(0x05);
    LCD_WR_DATA8(0x3C);
    LCD_WR_DATA8(0x3C);
    LCD_WR_DATA8(0x05);
    LCD_WR_DATA8(0x3C);
    LCD_WR_DATA8(0x3C);

    /*
     * ???????
     */
    LCD_WR_REG(0xB4);
    LCD_WR_DATA8(0x03);

    /*
     * ?????
     */
    LCD_WR_REG(0xC0);
    LCD_WR_DATA8(0x28);
    LCD_WR_DATA8(0x08);
    LCD_WR_DATA8(0x04);

    LCD_WR_REG(0xC1);
    LCD_WR_DATA8(0xC0);

    LCD_WR_REG(0xC2);
    LCD_WR_DATA8(0x0D);
    LCD_WR_DATA8(0x00);

    LCD_WR_REG(0xC3);
    LCD_WR_DATA8(0x8D);
    LCD_WR_DATA8(0x2A);

    LCD_WR_REG(0xC4);
    LCD_WR_DATA8(0x8D);
    LCD_WR_DATA8(0xEE);

    /*
     * VCOM???
     */
    LCD_WR_REG(0xC5);
    LCD_WR_DATA8(0x1A);

    /*
     * ?????
     */
    LCD_WR_REG(0x36);

    if (USE_HORIZONTAL == 0)
    {
        LCD_WR_DATA8(0x00);
    }
    else if (USE_HORIZONTAL == 1)
    {
        LCD_WR_DATA8(0xC0);
    }
    else if (USE_HORIZONTAL == 2)
    {
        LCD_WR_DATA8(0x70);
    }
    else
    {
        LCD_WR_DATA8(0xA0);
    }

    /*
     * Gamma???
     */
    LCD_WR_REG(0xE0);

    LCD_WR_DATA8(0x04);
    LCD_WR_DATA8(0x22);
    LCD_WR_DATA8(0x07);
    LCD_WR_DATA8(0x0A);
    LCD_WR_DATA8(0x2E);
    LCD_WR_DATA8(0x30);
    LCD_WR_DATA8(0x25);
    LCD_WR_DATA8(0x2A);
    LCD_WR_DATA8(0x28);
    LCD_WR_DATA8(0x26);
    LCD_WR_DATA8(0x2E);
    LCD_WR_DATA8(0x3A);
    LCD_WR_DATA8(0x00);
    LCD_WR_DATA8(0x01);
    LCD_WR_DATA8(0x03);
    LCD_WR_DATA8(0x13);

    LCD_WR_REG(0xE1);

    LCD_WR_DATA8(0x04);
    LCD_WR_DATA8(0x16);
    LCD_WR_DATA8(0x06);
    LCD_WR_DATA8(0x0D);
    LCD_WR_DATA8(0x2D);
    LCD_WR_DATA8(0x26);
    LCD_WR_DATA8(0x23);
    LCD_WR_DATA8(0x27);
    LCD_WR_DATA8(0x27);
    LCD_WR_DATA8(0x25);
    LCD_WR_DATA8(0x2D);
    LCD_WR_DATA8(0x3B);
    LCD_WR_DATA8(0x00);
    LCD_WR_DATA8(0x01);
    LCD_WR_DATA8(0x04);
    LCD_WR_DATA8(0x13);

    /*
     * ????:16?RGB565?
     */
    LCD_WR_REG(0x3A);
    LCD_WR_DATA8(0x05);

    /*
     * ???????
     */
    LCD_WR_REG(0x13);
    delay_ms(10);

    /*
     * ?????
     */
    LCD_WR_REG(0x29);
    delay_ms(100);
}