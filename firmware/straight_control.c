#include "straight_control.h"
#include "encoder.h"
#include "speed_control.h"
#include "motor.h"
#include <stdint.h>

/* 65 mm wheel, measured mean 367.1 pulse/rev: 1.5 m ~= 2697 pulses. */
#define STRAIGHT_TARGET_PULSE          (2697U)

/* 4 pulse/10 ms gives a theoretical time of about 6.7 s. */
#define STRAIGHT_SPEED_TARGET          (4)

#define STRAIGHT_TIMEOUT_MS            (8000U)
#define STRAIGHT_BRAKE_HOLD_TICKS      (20U)

static uint8_t g_running = 0U;
static uint8_t g_braking = 0U;
static uint8_t g_complete = 0U;
static uint8_t g_timeout = 0U;
static uint8_t g_completeEvent = 0U;
static uint8_t g_timeoutEvent = 0U;
static uint16_t g_brakeTicks = 0U;
static uint32_t g_elapsedMs = 0U;
static uint32_t g_leftPulse = 0U;
static uint32_t g_rightPulse = 0U;
static uint32_t g_distancePulse = 0U;

static uint32_t Straight_AbsCount(int32_t count)
{
    return (count < 0) ? (uint32_t)(-count) : (uint32_t)count;
}

static void Straight_UpdateDistance(void)
{
    g_leftPulse = Straight_AbsCount(Encoder_GetLeftCount());
    g_rightPulse = Straight_AbsCount(Encoder_GetRightCount());
    g_distancePulse = (g_leftPulse + g_rightPulse) / 2U;
}

static void Straight_BeginBrake(uint8_t completed, uint8_t timedOut)
{
    SpeedControl_Stop();
    Motor_Brake();

    g_running = 0U;
    g_braking = 1U;
    g_brakeTicks = 0U;

    if (completed != 0U)
    {
        g_complete = 1U;
        g_completeEvent = 1U;
    }

    if (timedOut != 0U)
    {
        g_timeout = 1U;
        g_timeoutEvent = 1U;
    }
}

void StraightControl_Init(void)
{
    StraightControl_Clear();
}

void StraightControl_Start(void)
{
    SpeedControl_Stop();
    Motor_Stop();
    Encoder_Reset();

    g_running = 1U;
    g_braking = 0U;
    g_complete = 0U;
    g_timeout = 0U;
    g_completeEvent = 0U;
    g_timeoutEvent = 0U;
    g_brakeTicks = 0U;
    g_elapsedMs = 0U;
    g_leftPulse = 0U;
    g_rightPulse = 0U;
    g_distancePulse = 0U;

    SpeedControl_SetTarget(STRAIGHT_SPEED_TARGET,
                           STRAIGHT_SPEED_TARGET);
}

void StraightControl_UpdateFast(void)
{
    if (g_running == 0U)
    {
        return;
    }

    Straight_UpdateDistance();

    if (SpeedControl_HasFault() != 0U)
    {
        Straight_BeginBrake(0U, 1U);
        return;
    }

    if (g_distancePulse >= STRAIGHT_TARGET_PULSE)
    {
        Straight_BeginBrake(1U, 0U);
    }
}

void StraightControl_Update10ms(void)
{
    if (g_braking != 0U)
    {
        if (g_brakeTicks < STRAIGHT_BRAKE_HOLD_TICKS)
        {
            g_brakeTicks++;
        }

        if (g_brakeTicks >= STRAIGHT_BRAKE_HOLD_TICKS)
        {
            Motor_Stop();
            g_braking = 0U;
        }
    }

    if (g_running == 0U)
    {
        return;
    }

    g_elapsedMs += 10U;

    /* Backup check. The fast main-loop check should normally stop first. */
    StraightControl_UpdateFast();

    if ((g_running != 0U) &&
        (g_elapsedMs >= STRAIGHT_TIMEOUT_MS))
    {
        Straight_UpdateDistance();
        Straight_BeginBrake(0U, 1U);
    }
}

void StraightControl_Stop(void)
{
    if ((g_running != 0U) || (g_braking != 0U))
    {
        Straight_UpdateDistance();
        Straight_BeginBrake(0U, 0U);
    }
    else
    {
        SpeedControl_Stop();
        Motor_Stop();
    }

    g_complete = 0U;
    g_timeout = 0U;
    g_completeEvent = 0U;
    g_timeoutEvent = 0U;
}

void StraightControl_Clear(void)
{
    SpeedControl_Stop();
    Motor_Stop();
    Encoder_Reset();

    g_running = 0U;
    g_braking = 0U;
    g_complete = 0U;
    g_timeout = 0U;
    g_completeEvent = 0U;
    g_timeoutEvent = 0U;
    g_brakeTicks = 0U;
    g_elapsedMs = 0U;
    g_leftPulse = 0U;
    g_rightPulse = 0U;
    g_distancePulse = 0U;
}

uint8_t StraightControl_IsRunning(void) { return g_running; }
uint8_t StraightControl_IsBraking(void) { return g_braking; }
uint8_t StraightControl_IsComplete(void) { return g_complete; }
uint8_t StraightControl_IsTimeout(void) { return g_timeout; }

uint8_t StraightControl_TakeCompleteEvent(void)
{
    uint8_t event = g_completeEvent;
    g_completeEvent = 0U;
    return event;
}

uint8_t StraightControl_TakeTimeoutEvent(void)
{
    uint8_t event = g_timeoutEvent;
    g_timeoutEvent = 0U;
    return event;
}

uint32_t StraightControl_GetDistancePulse(void) { return g_distancePulse; }
uint32_t StraightControl_GetLeftPulse(void) { return g_leftPulse; }
uint32_t StraightControl_GetRightPulse(void) { return g_rightPulse; }
uint32_t StraightControl_GetElapsedMs(void) { return g_elapsedMs; }

int32_t StraightControl_GetWheelDifference(void)
{
    return (int32_t)g_leftPulse - (int32_t)g_rightPulse;
}