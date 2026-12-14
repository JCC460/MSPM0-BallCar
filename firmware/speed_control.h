#ifndef SPEED_CONTROL_H_INCLUDED
#define SPEED_CONTROL_H_INCLUDED

#include <stdint.h>

/*
 * Speed unit:
 * encoder pulses per 50 ms.
 */

void SpeedControl_Init(void);

/*
 * ????PI?PWM?????
 *
 * KEY1:
 * basePwm = 300
 * maxPwm  = 520
 *
 * KEY2:
 * basePwm = 500
 * maxPwm  = 1000
 */
void SpeedControl_SetPwmProfile(
    uint16_t basePwm,
    uint16_t maxPwm
);

void SpeedControl_SetTarget(
    int16_t leftTarget,
    int16_t rightTarget
);

/*
 * Scale the final motor PWM command without changing the speed target.
 * 100 = normal output. Used by KEY3 only for a gentle launch.
 */
void SpeedControl_SetOutputScalePercent(
    uint16_t percent
);

uint16_t SpeedControl_GetOutputScalePercent(void);

/*
 * Encoder cross-coupled straight-line balance.
 *
 * enable = 1:
 * The measured left-right wheel-speed difference is closed-loop
 * controlled toward the requested target-speed difference.
 *
 * Use only in the X4/X5 straight region. Curves and lost-line
 * pivot search must disable it.
 */
void SpeedControl_SetStraightBalance(
    uint8_t enable
);

uint8_t SpeedControl_IsStraightBalanceEnabled(void);
int16_t SpeedControl_GetBalanceCorrection(void);

void SpeedControl_Stop(void);

uint16_t SpeedControl_CalibrateTarget(
    uint16_t pwm,
    uint32_t calibrationMs
);

uint8_t SpeedControl_HasFault(void);
uint8_t SpeedControl_IsRunning(void);

uint16_t SpeedControl_GetLeftMeasured(void);
uint16_t SpeedControl_GetRightMeasured(void);

int16_t SpeedControl_GetLeftTarget(void);
int16_t SpeedControl_GetRightTarget(void);

int16_t SpeedControl_GetLeftCommand(void);
int16_t SpeedControl_GetRightCommand(void);

#endif