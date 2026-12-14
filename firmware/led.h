#ifndef LED_H_INCLUDED
#define LED_H_INCLUDED

#include <stdint.h>


void LED_Init(void);

void LED_On(void);
void LED_Off(void);
void LED_Toggle(void);

uint8_t LED_IsOn(void);


#endif