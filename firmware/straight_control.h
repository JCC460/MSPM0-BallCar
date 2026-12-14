#ifndef STRAIGHT_CONTROL_H_INCLUDED
#define STRAIGHT_CONTROL_H_INCLUDED

#include <stdint.h>

void StraightControl_Init(void);
void StraightControl_Start(void);

/* Call on every pass through while(1). This is the actual distance stop guard. */
void StraightControl_UpdateFast(void);

/* Call exactly once every 10 ms for timekeeping and brake release. */
void StraightControl_Update10ms(void);

void StraightControl_Stop(void);
void StraightControl_Clear(void);

uint8_t StraightControl_IsRunning(void);
uint8_t StraightControl_IsBraking(void);
uint8_t StraightControl_IsComplete(void);
uint8_t StraightControl_IsTimeout(void);

uint8_t StraightControl_TakeCompleteEvent(void);
uint8_t StraightControl_TakeTimeoutEvent(void);

uint32_t StraightControl_GetDistancePulse(void);
uint32_t StraightControl_GetLeftPulse(void);
uint32_t StraightControl_GetRightPulse(void);
uint32_t StraightControl_GetElapsedMs(void);
int32_t StraightControl_GetWheelDifference(void);

#endif