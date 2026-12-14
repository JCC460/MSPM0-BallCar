#ifndef GYRO_TURN_H_INCLUDED
#define GYRO_TURN_H_INCLUDED

#include <stdint.h>
#include <stdbool.h>


bool Gyro_Init(void);

void Gyro_Update(void);

float Gyro_GetYaw(void);

/* Bias-corrected raw Z-axis angular rate, degrees/second. */
float Gyro_GetZRateDps(void);

bool Gyro_TurnLeft90(void);
bool Gyro_TurnRight90(void);

uint16_t Gyro_GetGoodCount(void);
uint16_t Gyro_GetDropCount(void);


#endif