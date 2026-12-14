#ifndef TRACK_CONTROL_H_INCLUDED
#define TRACK_CONTROL_H_INCLUDED

#include <stdint.h>


typedef enum
{
    TRACK_FAULT_NONE = 0,
    TRACK_FAULT_UART,
    TRACK_FAULT_ENCODER,
    TRACK_FAULT_LINE_LOST

} TrackControlFault;


/*
 * Select tracking control before TrackControl_Start():
 * 0 = KEY1 original stable control
 * 1 = KEY2 independent copy of KEY1 control, no gyro
 */
void TrackControl_SetKey2Mode(
    uint8_t enable
);


/*
 * Base target unit:
 * encoder pulses per 50 ms.
 */
void TrackControl_SetBaseTarget(
    uint16_t baseTarget
);


void TrackControl_Init(void);
void TrackControl_Start(void);
void TrackControl_Update(void);

/*
 * Clear KEY1 curve/lost-line history and command base/base.
 * Used when the gyro state machine completes a 180-degree curve.
 */
void TrackControl_ForceStraight(void);

/*
 * Compatibility function retained for older main files.
 * The KEY2 KEY1-copy controller does not use it.
 */
void TrackControl_Service10ms(
    float yawDegrees,
    uint8_t gyroValid
);

void TrackControl_Stop(void);
void TrackControl_Clear(void);


uint8_t TrackControl_IsRunning(void);

TrackControlFault TrackControl_GetFault(void);

int16_t TrackControl_GetError(void);
uint8_t TrackControl_GetBlackMask(void);

int16_t TrackControl_GetLeftTarget(void);
int16_t TrackControl_GetRightTarget(void);

uint16_t TrackControl_GetBaseTarget(void);


/* Compatibility functions retained for older main files. */
uint8_t TrackControl_IsComplete(void);
uint8_t TrackControl_GetCornerCount(void);
uint8_t TrackControl_IsGyroLocked(void);
float TrackControl_GetYawError(void);


#endif