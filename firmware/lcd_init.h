#ifndef __LCD_INIT_H
#define __LCD_INIT_H

#include "board.h"

/*
 * 0?1:?? 128×160
 * 2?3:?? 160×128
 */
#define USE_HORIZONTAL 1

#if (USE_HORIZONTAL == 0) || (USE_HORIZONTAL == 1)
#define LCD_W 128
#define LCD_H 160
#else
#define LCD_W 160
#define LCD_H 128
#endif

/* LCD???? */
#define LCD_RES_Clr()  DL_GPIO_clearPins(LCD_PORT, LCD_RES_PIN)
#define LCD_RES_Set()  DL_GPIO_setPins(LCD_PORT, LCD_RES_PIN)

#define LCD_DC_Clr()   DL_GPIO_clearPins(LCD_PORT, LCD_DC_PIN)
#define LCD_DC_Set()   DL_GPIO_setPins(LCD_PORT, LCD_DC_PIN)

#define LCD_CS_Clr()   DL_GPIO_clearPins(LCD_PORT, LCD_CS_PIN)
#define LCD_CS_Set()   DL_GPIO_setPins(LCD_PORT, LCD_CS_PIN)

#define LCD_BLK_Clr()  DL_GPIO_clearPins(LCD_PORT, LCD_BLK_PIN)
#define LCD_BLK_Set()  DL_GPIO_setPins(LCD_PORT, LCD_BLK_PIN)

/* ???? */
void LCD_GPIO_Init(void);
void LCD_Writ_Bus(uint8_t dat);
void LCD_WR_DATA8(uint8_t dat);
void LCD_WR_DATA(uint16_t dat);
void LCD_WR_REG(uint8_t dat);

void LCD_Address_Set(
    uint16_t x1,
    uint16_t y1,
    uint16_t x2,
    uint16_t y2
);

void LCD_Init(void);

#endif