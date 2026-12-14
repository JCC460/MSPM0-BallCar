#ifndef BOARD_H
#define BOARD_H

#include "ti_msp_dl_config.h"

#ifndef u8
#define u8 uint8_t
#endif

#ifndef u16
#define u16 uint16_t
#endif

#ifndef u32
#define u32 uint32_t
#endif

#ifndef u64
#define u64 uint64_t
#endif

void delay_us(int us);
void delay_ms(int ms);
void delay_1us(int us);
void delay_1ms(int ms);

#endif
