#ifndef ENCODER_H_INCLUDED
#define ENCODER_H_INCLUDED

#include <stdint.h>


extern volatile int32_t g_encoderLeftCount;
extern volatile int32_t g_encoderRightCount;


void Encoder_Init(void);

void Encoder_Reset(void);


int32_t Encoder_GetLeftCount(void);

int32_t Encoder_GetRightCount(void);



/*
 * ????
 *
 * ??????
 */
void Encoder_Update(void);


int16_t Encoder_GetLeftSpeed(void);


int16_t Encoder_GetRightSpeed(void);



#endif