#ifndef __MOTOR_H__
#define __MOTOR_H__

#include <stdint.h>

/*
 * Speed range:
 * -1000 ~ +1000
 *
 * Positive: forward
 * Negative: reverse
 * Zero: stop
 */
void Motor_Init(void);
void Motor_Stop(void);

/*
 * TB6612 short brake:
 * both motor direction inputs are driven HIGH.
 */
void Motor_Brake(void);

void Motor_SetLeft(int16_t speed);
void Motor_SetRight(int16_t speed);
void Motor_SetSpeed(
    int16_t leftSpeed,
    int16_t rightSpeed
);

#endif