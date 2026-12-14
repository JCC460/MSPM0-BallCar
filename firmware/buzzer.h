#ifndef BUZZER_H_INCLUDED
#define BUZZER_H_INCLUDED

#include <stdint.h>


void Buzzer_Init(void);

void Buzzer_On(void);
void Buzzer_Off(void);


/*
 * ??????????
 *
 * ??:
 * Buzzer_Beep(200U);
 */
void Buzzer_Beep(
    uint32_t durationMs
);


/*
 * ?10ms?????
 */
void Buzzer_Update10ms(void);


uint8_t Buzzer_IsOn(void);


#endif