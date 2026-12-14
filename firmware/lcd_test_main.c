#include "ti_msp_dl_config.h"

#include "board.h"

#include "motor.h"
#include "encoder.h"
#include "speed_control.h"
#include "gyro_turn.h"

#include "track_uart.h"
#include "track_control.h"

#include "key.h"
#include "led.h"
#include "buzzer.h"

#include "lcd_init.h"
#include "lcd.h"

#include <stdint.h>
#include <stdio.h>


#define TRACK_STARTUP_WAIT_MS       (21000U)
#define TRACK_FRAME_TIMEOUT_10MS    (500U)

#define MAIN_LOOP_DELAY_MS          (2U)
#define SERVICE_10MS_DIVIDER        (5U)

#define CALIBRATION_PWM             (300U)
#define CALIBRATION_TIME_MS         (1000U)

/* KEY3 gyroscope heading hold enabled; KEY2 does not use the gyroscope. */
#define ENABLE_GYRO_FUNCTIONS       (1U)


/* =========================================================
 * KEY1:??30.45?????
 * ========================================================= */

#define KEY1_PI_BASE_PWM            (300U)
#define KEY1_PI_MAX_PWM             (520U)


/* =========================================================
 * KEY2: KEY1-based tracking with X3/X6 one-side acceleration.
 *
 * The measured lap changed from about 33.0 s. To target about 28.5 s,
 * the encoder speed target is increased by 33/28.5 ~= 1.158, rounded
 * to 116%. The PWM ceiling is raised only enough to let the speed PI
 * reach the higher encoder target. Actual lap time still depends on
 * battery voltage, tire slip and curve time.
 * ========================================================= */

#define KEY2_TARGET_PERCENT         (116U)
#define KEY2_PI_BASE_PWM            KEY1_PI_BASE_PWM
#define KEY2_PI_MAX_PWM             (620U)

#define RACE_FINISH_MIN_TIME_MS     (8000U)
#define RACE_FINISH_BLACK_MIN       (4U)
#define RACE_LEAVE_BLACK_MAX        (3U)

#define RACE_LCD_UPDATE_MS          (1000U)
#define RACE_BRAKE_HOLD_MS          (400U)


/* =========================================================
 * KEY3: repeating oval state machine
 *
 * STRAIGHT: encoder distance 1.5 m + line tracking + gyro heading/rate loop
 * CURVE:    line tracking + gyro 180-degree angle/rate loop
 *
 * Existing left/right encoder PI remains the motor-speed inner loop.
 * ========================================================= */

/* 65 mm wheel and measured 367.1 pulses/rev: 1.5 m ~= 2697 pulses. */
#define KEY3_STRAIGHT_1500MM_PULSES       (2697U)

#define KEY3_PI_BASE_PWM                  (300U)
#define KEY3_PI_MAX_PWM                   (520U)

#define KEY3_LCD_UPDATE_MS                (250U)
#define KEY3_STRAIGHT_TIMEOUT_MS          (15000U)
#define KEY3_CURVE_TIMEOUT_MS             (12000U)

/* First curve fallback: +1 = X1/X2/X3 side = right turn = negative yaw. */
#define KEY3_DEFAULT_CURVE_DIRECTION      (1)
#define KEY3_DIRECTION_LOCK_DELAY_MS      (300U)

/* Straight yaw angle loop plus raw gyro-Z rate damping/feed-forward. */
#define KEY3_STRAIGHT_YAW_DEADBAND_DEG    (0.45f)
#define KEY3_STRAIGHT_ANGLE_KP_PERCENT    (2.0f)
#define KEY3_STRAIGHT_RATE_KD_PERCENT     (0.20f)
#define KEY3_STRAIGHT_MAX_PERCENT         (20.0f)
#define KEY3_STRAIGHT_MIN_TARGET_PERCENT  (65U)
#define KEY3_STRAIGHT_MAX_TARGET_PERCENT  (145U)

/* Curve angle loop: target is exactly one 180-degree half circle. */
#define KEY3_CURVE_TARGET_DEG             (180.0f)
#define KEY3_CURVE_ANGLE_KP_PERCENT       (0.20f)
#define KEY3_CURVE_RATE_KD_PERCENT        (0.15f)
#define KEY3_CURVE_MAX_PERCENT            (35.0f)
#define KEY3_CURVE_MIN_TARGET_PERCENT     (0U)
#define KEY3_CURVE_MAX_TARGET_PERCENT     (260U)

/*
 * Curve-line safety:
 * - reduce the abrupt speed step during the first part of a bend;
 * - X1/X8 use a tighter, slower pivot instead of a 300% outer wheel;
 * - lost-line search also pivots more slowly;
 * - gyro correction is weakened when an edge sensor already has priority.
 */
#define KEY3_CURVE_ENTRY_RAMP_END_DEG     (35.0f)
#define KEY3_CURVE_ENTRY_SPEED_PERCENT    (82.0f)
#define KEY3_CURVE_EDGE_OUTER_PERCENT     (240U)
#define KEY3_CURVE_LOST_OUTER_PERCENT     (210U)
#define KEY3_CURVE_EDGE_GYRO_SCALE        (0.35f)
#define KEY3_CURVE_MID_GYRO_SCALE         (0.70f)
#define KEY3_CURVE_LOST_GYRO_SCALE        (0.25f)
#define KEY3_CURVE_EXIT_LINE_ASSIST_START_DEG (160.0f)
#define KEY3_CURVE_EXIT_LINE_ASSIST_MAX_PERCENT (5.0f)

/* KEY3 only: 0.9 s gentle launch, then restore the original output. */
#define KEY3_SOFT_START_TIME_MS           (900U)
#define KEY3_SOFT_START_BEGIN_PERCENT     (65U)

/*
 * Only the curve-exit behaviour is changed:
 * from 140 degrees onward, progressively reduce speed and blend the
 * line-tracking differential toward an equal-wheel straight command.
 * The route changes to STRAIGHT only after the yaw is close to 180
 * degrees and the remaining angular rate is low.
 */
#define KEY3_CURVE_EXIT_BLEND_START_DEG   (140.0f)
#define KEY3_CURVE_EXIT_BLEND_END_DEG     (178.5f)
#define KEY3_CURVE_EXIT_SPEED_PERCENT     (65.0f)
#define KEY3_CURVE_EXIT_MIN_DEG           (178.5f)
#define KEY3_CURVE_EXIT_MAX_DEG           (180.5f)
#define KEY3_CURVE_EXIT_MAX_RATE_DPS      (10.0f)
#define KEY3_CURVE_COMPLETE_FRAMES        (3U)

/* Force a short base/base release after the aligned curve exit. */
#define KEY3_CURVE_EXIT_STRAIGHT_FRAMES   (5U)


#define MANUAL_BRAKE_HOLD_MS        (200U)


/* =========================================================
 * KEY2?KEY3?????
 * ========================================================= */

#define TIMER_TIMEBASE_RELOAD       (0x00FFFFFFUL)
#define TIMER_COUNTS_PER_MS         (CPUCLK_FREQ / 1000U)


typedef enum
{
    CAR_MODE_IDLE = 0,
    CAR_MODE_KEY1,
    CAR_MODE_KEY2,
    CAR_MODE_KEY3

} CarMode;


typedef enum
{
    KEY3_ROUTE_STRAIGHT = 0,
    KEY3_ROUTE_CURVE

} Key3RouteStage;


typedef enum
{
    KEY3_ROUTE_FAULT_NONE = 0,
    KEY3_ROUTE_FAULT_STRAIGHT_TIMEOUT,
    KEY3_ROUTE_FAULT_CURVE_TIMEOUT

} Key3RouteFault;


static uint16_t g_baseTarget = 0U;

static CarMode g_carMode =
    CAR_MODE_IDLE;


/* =========================================================
 * ??????
 * ========================================================= */

static uint8_t g_timerRunning = 0U;

static uint32_t g_elapsedMs = 0U;
static uint32_t g_lastSysTick = 0U;
static uint32_t g_remainderCounts = 0U;
static uint32_t g_lastLcdMs = 0U;


/* =========================================================
 * KEY2 independent KEY1 copy
 * ========================================================= */

static uint32_t g_raceLastFrameCount = 0U;
static uint8_t g_raceFinishArmed = 0U;


/* =========================================================
 * KEY3 repeating oval state
 * ========================================================= */

static Key3RouteStage g_key3RouteStage =
    KEY3_ROUTE_STRAIGHT;

static Key3RouteFault g_key3RouteFault =
    KEY3_ROUTE_FAULT_NONE;

static uint8_t g_gyroReady = 0U;

static int32_t g_key3StageStartLeft = 0;
static int32_t g_key3StageStartRight = 0;
static uint32_t g_key3StageElapsedMs = 0U;

static float g_key3StraightYaw = 0.0f;
static float g_key3CurveLastYaw = 0.0f;
static float g_key3CurveAccumYaw = 0.0f;
static float g_key3CurveTargetYaw = 0.0f;

/* +1 = X1/X2/X3/right turn; -1 = X6/X7/X8/left turn. */
static int8_t g_key3CurveDirection = 0;
static int8_t g_key3LastCurveDirection = 0;
static uint8_t g_key3CurveDirectionLocked = 0U;
static uint8_t g_key3CurveCompleteFrames = 0U;
static uint8_t g_key3StraightReleaseFrames = 0U;

static uint32_t g_key3MarkerCount = 0U;
static uint32_t g_key3StraightMarkCount = 0U;
static uint32_t g_key3CurveMarkCount = 0U;

static uint32_t g_key3StagePulses = 0U;
static float g_key3AngleError = 0.0f;
static float g_key3GyroRate = 0.0f;
static int16_t g_key3GyroCorrection = 0;
static uint32_t g_key3SoftStartElapsedMs = 0U;

/* Forward declarations used by Service10ms and the main tracking loop. */
static float Key3_AbsFloat(float value);
static void Key3_Update10ms(void);
static void Key3_ApplyGyroAssist(void);
static void RestoreKey1Defaults(void);


/* =========================================================
 * ??????
 * ========================================================= */

static uint32_t AbsCount32(
    int32_t value)
{
    if (value < 0)
    {
        return (uint32_t)(-value);
    }

    return (uint32_t)value;
}


static uint16_t ScaleTarget(
    uint16_t baseTarget,
    uint16_t percent)
{
    uint32_t target;

    target =
        ((uint32_t)baseTarget *
         (uint32_t)percent) /
        100U;

    if (target > 1000U)
    {
        target = 1000U;
    }

    if (target == 0U)
    {
        target = 1U;
    }

    return (uint16_t)target;
}


static uint8_t Car_IsIdle(void)
{
    if (g_carMode !=
        CAR_MODE_IDLE)
    {
        return 0U;
    }

    if (TrackControl_IsRunning() != 0U)
    {
        return 0U;
    }

    if (SpeedControl_IsRunning() != 0U)
    {
        return 0U;
    }

    return 1U;
}


/* =========================================================
 * LCD??
 * ========================================================= */

static void ShowMessage(
    const u8 *message,
    uint16_t color)
{
    LCD_Fill(
        0,
        0,
        LCD_W,
        LCD_H,
        BLACK
    );

    LCD_ShowString(
        4,
        58,
        message,
        color,
        BLACK,
        16,
        0
    );
}


static void ShowReady(void)
{
    char buffer[24];

    LCD_Fill(
        0,
        0,
        LCD_W,
        LCD_H,
        BLACK
    );

    LCD_ShowString(
        4,
        6,
        (const u8 *)"SIMPLE PD",
        GREEN,
        BLACK,
        16,
        0
    );

    LCD_ShowString(
        4,
        29,
        (const u8 *)"BASE:",
        YELLOW,
        BLACK,
        16,
        0
    );

    (void)snprintf(
        buffer,
        sizeof(buffer),
        "%5u",
        (unsigned int)g_baseTarget
    );

    LCD_ShowString(
        52,
        29,
        (const u8 *)buffer,
        YELLOW,
        BLACK,
        16,
        0
    );

    LCD_ShowString(
        4,
        57,
        (const u8 *)"K1 30S RUN",
        GREEN,
        BLACK,
        16,
        0
    );

    LCD_ShowString(
        4,
        83,
        (const u8 *)"K2 FAST LAP",
        CYAN,
        BLACK,
        16,
        0
    );

    LCD_ShowString(
        4,
        109,
        (const u8 *)"K3 1.5M RUN",
        YELLOW,
        BLACK,
        16,
        0
    );

    LCD_ShowString(
        4,
        135,
        (const u8 *)"K4 STOP/CLR",
        MAGENTA,
        BLACK,
        16,
        0
    );
}


static void ShowKey1Running(void)
{
    LCD_Fill(
        0,
        0,
        LCD_W,
        LCD_H,
        BLACK
    );

    LCD_ShowString(
        12,
        18,
        (const u8 *)"K1 30S RUN",
        GREEN,
        BLACK,
        16,
        0
    );

    LCD_ShowString(
        4,
        58,
        (const u8 *)"ORIGINAL PD",
        YELLOW,
        BLACK,
        16,
        0
    );

    LCD_ShowString(
        4,
        108,
        (const u8 *)"K4 STOP/CLR",
        MAGENTA,
        BLACK,
        16,
        0
    );
}


static void ShowElapsedTimeAt(
    uint16_t y,
    uint32_t elapsedMs)
{
    char buffer[24];

    uint32_t seconds;
    uint32_t hundredths;

    seconds =
        elapsedMs / 1000U;

    hundredths =
        (elapsedMs % 1000U) /
        10U;

    (void)snprintf(
        buffer,
        sizeof(buffer),
        "TIME:%2lu.%02lus",
        (unsigned long)seconds,
        (unsigned long)hundredths
    );

    LCD_ShowString(
        4,
        y,
        (const u8 *)buffer,
        YELLOW,
        BLACK,
        16,
        0
    );
}


static void ShowRaceRunning(void)
{
    LCD_Fill(
        0,
        0,
        LCD_W,
        LCD_H,
        BLACK
    );

    LCD_ShowString(
        20,
        14,
        (const u8 *)"K2 PD TEST",
        CYAN,
        BLACK,
        16,
        0
    );

    ShowElapsedTimeAt(
        54,
        0U
    );

    LCD_ShowString(
        4,
        88,
        (const u8 *)"4 BLACK STOP",
        GREEN,
        BLACK,
        16,
        0
    );

    LCD_ShowString(
        4,
        124,
        (const u8 *)"K4 STOP/CLR",
        MAGENTA,
        BLACK,
        16,
        0
    );
}


static void ShowRaceFinished(
    uint32_t elapsedMs)
{
    LCD_Fill(
        0,
        0,
        LCD_W,
        LCD_H,
        BLACK
    );

    LCD_ShowString(
        24,
        16,
        (const u8 *)"K2 FINISH",
        GREEN,
        BLACK,
        16,
        0
    );

    ShowElapsedTimeAt(
        54,
        elapsedMs
    );

    LCD_ShowString(
        4,
        94,
        (const u8 *)"K1 30S RUN",
        GREEN,
        BLACK,
        16,
        0
    );

    LCD_ShowString(
        4,
        124,
        (const u8 *)"K2 RUN AGAIN",
        CYAN,
        BLACK,
        16,
        0
    );
}


static void ShowKey3Status(void)
{
    char buffer[32];
    uint32_t angleMagnitude;

    LCD_Fill(
        0,
        0,
        LCD_W,
        LCD_H,
        BLACK
    );

    LCD_ShowString(
        8,
        8,
        (const u8 *)"K3 OVAL AUTO",
        YELLOW,
        BLACK,
        16,
        0
    );

    if (g_key3RouteStage ==
        KEY3_ROUTE_STRAIGHT)
    {
        LCD_ShowString(
            4,
            34,
            (const u8 *)"STAGE:STRAIGHT",
            GREEN,
            BLACK,
            16,
            0
        );

        (void)snprintf(
            buffer,
            sizeof(buffer),
            "P:%4lu/2697",
            (unsigned long)g_key3StagePulses
        );
    }
    else
    {
        LCD_ShowString(
            4,
            34,
            (const u8 *)"STAGE:CURVE180",
            CYAN,
            BLACK,
            16,
            0
        );

        angleMagnitude =
            (uint32_t)(
                Key3_AbsFloat(
                    g_key3CurveAccumYaw
                ) +
                0.5f
            );

        (void)snprintf(
            buffer,
            sizeof(buffer),
            "A:%3lu/180",
            (unsigned long)angleMagnitude
        );
    }

    LCD_ShowString(
        4,
        60,
        (const u8 *)buffer,
        CYAN,
        BLACK,
        16,
        0
    );

    (void)snprintf(
        buffer,
        sizeof(buffer),
        "MARK:%3lu S:%2lu C:%2lu",
        (unsigned long)g_key3MarkerCount,
        (unsigned long)g_key3StraightMarkCount,
        (unsigned long)g_key3CurveMarkCount
    );

    LCD_ShowString(
        4,
        86,
        (const u8 *)buffer,
        WHITE,
        BLACK,
        16,
        0
    );

    (void)snprintf(
        buffer,
        sizeof(buffer),
        "RATE:%4d COR:%3d",
        (int)g_key3GyroRate,
        (int)g_key3GyroCorrection
    );

    LCD_ShowString(
        4,
        112,
        (const u8 *)buffer,
        GREEN,
        BLACK,
        16,
        0
    );

    LCD_ShowString(
        4,
        138,
        (const u8 *)"K4 STOP/CLEAR",
        MAGENTA,
        BLACK,
        16,
        0
    );
}


static void ShowKey3Running(void)
{
    ShowKey3Status();
}


/* =========================================================
 * ????
 * ========================================================= */

static void Service10ms(void)
{
    KEY_Scan10ms();
    Buzzer_Update10ms();

    /*
     * KEY3 uses the gyro angle loop and raw Z-rate damping.
     * KEY1 and KEY2 remain independent of the gyroscope.
     */
    if ((g_carMode == CAR_MODE_KEY3) &&
        (g_gyroReady != 0U))
    {
        Gyro_Update();
        Key3_Update10ms();
    }
}


static void WaitWithServices(
    uint32_t milliseconds)
{
    while (milliseconds >= 10U)
    {
        Service10ms();

        delay_ms(10);

        milliseconds -= 10U;
    }

    if (milliseconds > 0U)
    {
        delay_ms(
            (int)milliseconds
        );
    }
}


/* =========================================================
 * ???????????????1???
 *
 * ???????BASE??,?????????
 * ========================================================= */

static uint8_t CalibrateSpeed(void)
{
    ShowMessage(
        (const u8 *)"CAL 300/300",
        YELLOW
    );

    LED_On();

    g_baseTarget =
        SpeedControl_CalibrateTarget(
            CALIBRATION_PWM,
            CALIBRATION_TIME_MS
        );

    Motor_Stop();

    LED_Off();

    WaitWithServices(200U);

    if ((g_baseTarget == 0U) ||
        (SpeedControl_HasFault() != 0U))
    {
        ShowMessage(
            (const u8 *)"ENC CAL ERR",
            RED
        );

        return 0U;
    }

    SpeedControl_SetPwmProfile(
        KEY1_PI_BASE_PWM,
        KEY1_PI_MAX_PWM
    );

    TrackControl_SetBaseTarget(
        g_baseTarget
    );

    Encoder_Reset();

    return 1U;
}


/* =========================================================
 * ?????
 * ========================================================= */

static void Stopwatch_Start(void)
{
    SysTick->CTRL = 0U;

    SysTick->LOAD =
        TIMER_TIMEBASE_RELOAD;

    SysTick->VAL = 0U;

    /*
     * bit2:??CPU??
     * bit0:????
     */
    SysTick->CTRL =
        (1UL << 2) |
        (1UL << 0);

    g_elapsedMs = 0U;
    g_remainderCounts = 0U;
    g_lastLcdMs = 0U;

    g_lastSysTick =
        SysTick->VAL;

    g_timerRunning = 1U;
}


static void Stopwatch_Update(void)
{
    uint32_t now;
    uint32_t elapsedCounts;
    uint32_t totalCounts;

    if (g_timerRunning == 0U)
    {
        return;
    }

    now =
        SysTick->VAL;

    /*
     * SysTick?????
     */
    if (g_lastSysTick >= now)
    {
        elapsedCounts =
            g_lastSysTick -
            now;
    }
    else
    {
        elapsedCounts =
            g_lastSysTick +
            (TIMER_TIMEBASE_RELOAD + 1UL) -
            now;
    }

    g_lastSysTick =
        now;

    totalCounts =
        g_remainderCounts +
        elapsedCounts;

    g_elapsedMs +=
        totalCounts /
        TIMER_COUNTS_PER_MS;

    g_remainderCounts =
        totalCounts %
        TIMER_COUNTS_PER_MS;
}


static void Stopwatch_Stop(void)
{
    Stopwatch_Update();

    g_timerRunning = 0U;

    SysTick->CTRL = 0U;
}


static void Stopwatch_Reset(void)
{
    SysTick->CTRL = 0U;

    g_timerRunning = 0U;

    g_elapsedMs = 0U;
    g_remainderCounts = 0U;
    g_lastLcdMs = 0U;
}


static uint8_t Race_CountBlack(
    uint8_t mask)
{
    uint8_t count = 0U;

    while (mask != 0U)
    {
        count +=
            (uint8_t)(mask & 0x01U);

        mask >>= 1U;
    }

    return count;
}


static void Race_ResetState(void)
{
    g_raceLastFrameCount =
        TrackUART_GetFrameCount();

    g_raceFinishArmed = 0U;
}


static uint8_t Race_ProcessNewFrame(
    uint8_t mask)
{
    uint8_t blackCount;

    blackCount =
        Race_CountBlack(mask);

    /*
     * ???????A??????
     *
     * ?????????3???,
     * ???????A??
     */
    if (g_raceFinishArmed == 0U)
    {
        if (blackCount <=
            RACE_LEAVE_BLACK_MAX)
        {
            g_raceFinishArmed = 1U;
        }

        return 0U;
    }

    /*
     * ??A??????8??,
     * ??????4????????
     */
    if ((g_elapsedMs >=
         RACE_FINISH_MIN_TIME_MS) &&
        (blackCount >=
         RACE_FINISH_BLACK_MIN))
    {
        return 1U;
    }

    return 0U;
}


/* =========================================================
 * KEY3 repeating oval helpers and gyro loops
 * ========================================================= */

static uint32_t Key3_AbsCountDifference(
    int32_t current,
    int32_t start)
{
    int32_t difference;

    difference =
        current - start;

    return
        (difference < 0)
            ? (uint32_t)(-difference)
            : (uint32_t)difference;
}


static uint32_t Key3_GetStagePulses(void)
{
    uint32_t leftPulses;
    uint32_t rightPulses;

    leftPulses =
        Key3_AbsCountDifference(
            Encoder_GetLeftCount(),
            g_key3StageStartLeft
        );

    rightPulses =
        Key3_AbsCountDifference(
            Encoder_GetRightCount(),
            g_key3StageStartRight
        );

    return
        (leftPulses + rightPulses) /
        2U;
}


static void Key3_SaveStageStartCounts(void)
{
    g_key3StageStartLeft =
        Encoder_GetLeftCount();

    g_key3StageStartRight =
        Encoder_GetRightCount();

    g_key3StagePulses = 0U;
    g_key3StageElapsedMs = 0U;
}


static float Key3_AbsFloat(float value)
{
    return (value < 0.0f) ? -value : value;
}


static float Key3_NormalizeAngle(float angle)
{
    while (angle > 180.0f)
    {
        angle -= 360.0f;
    }

    while (angle < -180.0f)
    {
        angle += 360.0f;
    }

    return angle;
}


static float Key3_ClampFloat(
    float value,
    float minimum,
    float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }

    if (value > maximum)
    {
        return maximum;
    }

    return value;
}


static int16_t Key3_ClampTarget(
    int32_t target,
    uint16_t minimumPercent,
    uint16_t maximumPercent)
{
    int32_t minimum;
    int32_t maximum;

    minimum =
        ((int32_t)g_baseTarget *
         (int32_t)minimumPercent) /
        100;

    maximum =
        ((int32_t)g_baseTarget *
         (int32_t)maximumPercent) /
        100;

    if (minimum < 0)
    {
        minimum = 0;
    }

    if (maximum > 1000)
    {
        maximum = 1000;
    }

    if (maximum < minimum)
    {
        maximum = minimum;
    }

    if (target < minimum)
    {
        target = minimum;
    }

    if (target > maximum)
    {
        target = maximum;
    }

    return (int16_t)target;
}


static int8_t Key3_DetectCurveDirection(void)
{
    int16_t error;
    uint8_t mask;
    uint8_t positiveOuter;
    uint8_t negativeOuter;

    error =
        TrackControl_GetError();

    if (error >= 3)
    {
        return 1;
    }

    if (error <= -3)
    {
        return -1;
    }

    mask =
        TrackControl_GetBlackMask();

    positiveOuter =
        (uint8_t)(mask & 0x07U); /* X1-X3 */

    negativeOuter =
        (uint8_t)(mask & 0xE0U); /* X6-X8 */

    if ((positiveOuter != 0U) &&
        (negativeOuter == 0U))
    {
        return 1;
    }

    if ((negativeOuter != 0U) &&
        (positiveOuter == 0U))
    {
        return -1;
    }

    return 0;
}


static void Key3_LockCurveDirection(
    int8_t direction)
{
    if (direction == 0)
    {
        return;
    }

    g_key3CurveDirection =
        (direction > 0) ? 1 : -1;

    g_key3LastCurveDirection =
        g_key3CurveDirection;

    g_key3CurveDirectionLocked = 1U;

    /* Track +1 is a right turn, while gyro right yaw is negative. */
    g_key3CurveTargetYaw =
        (g_key3CurveDirection > 0)
            ? -KEY3_CURVE_TARGET_DEG
            : KEY3_CURVE_TARGET_DEG;
}


static void Key3_MarkTransition(void)
{
    if (g_key3MarkerCount < 0xFFFFFFFFUL)
    {
        g_key3MarkerCount++;
    }

    Buzzer_Beep(60U);
}


static void Key3_EnterStraight(void)
{
    g_key3RouteStage =
        KEY3_ROUTE_STRAIGHT;

    Key3_SaveStageStartCounts();

    g_key3StraightYaw =
        Gyro_GetYaw();

    g_key3StraightReleaseFrames =
        KEY3_CURVE_EXIT_STRAIGHT_FRAMES;

    g_key3CurveCompleteFrames = 0U;
    g_key3AngleError = 0.0f;
    g_key3GyroCorrection = 0;

    TrackControl_ForceStraight();
}


static void Key3_EnterCurve(void)
{
    int8_t direction;

    g_key3RouteStage =
        KEY3_ROUTE_CURVE;

    Key3_SaveStageStartCounts();

    g_key3CurveLastYaw =
        Gyro_GetYaw();

    g_key3CurveAccumYaw = 0.0f;
    g_key3CurveTargetYaw = 0.0f;
    g_key3CurveDirection = 0;
    g_key3CurveDirectionLocked = 0U;
    g_key3CurveCompleteFrames = 0U;
    g_key3StraightReleaseFrames = 0U;

    SpeedControl_SetStraightBalance(0U);

    direction =
        Key3_DetectCurveDirection();

    if (direction != 0)
    {
        Key3_LockCurveDirection(
            direction
        );
    }
    else if (g_key3LastCurveDirection != 0)
    {
        /* An oval uses the same turn direction at both half circles. */
        Key3_LockCurveDirection(
            g_key3LastCurveDirection
        );
    }
}


static void Key3_ResetState(void)
{
    g_key3RouteStage =
        KEY3_ROUTE_STRAIGHT;

    g_key3RouteFault =
        KEY3_ROUTE_FAULT_NONE;

    g_key3StageStartLeft = 0;
    g_key3StageStartRight = 0;
    g_key3StageElapsedMs = 0U;

    g_key3StraightYaw = 0.0f;
    g_key3CurveLastYaw = 0.0f;
    g_key3CurveAccumYaw = 0.0f;
    g_key3CurveTargetYaw = 0.0f;

    g_key3CurveDirection = 0;
    g_key3LastCurveDirection = 0;
    g_key3CurveDirectionLocked = 0U;
    g_key3CurveCompleteFrames = 0U;
    g_key3StraightReleaseFrames = 0U;

    g_key3MarkerCount = 0U;
    g_key3StraightMarkCount = 0U;
    g_key3CurveMarkCount = 0U;

    g_key3StagePulses = 0U;
    g_key3AngleError = 0.0f;
    g_key3GyroRate = 0.0f;
    g_key3GyroCorrection = 0;
    g_key3SoftStartElapsedMs = 0U;
}


static void Key3_UpdateSoftStart10ms(void)
{
    uint32_t percent;

    if (g_key3SoftStartElapsedMs >=
        KEY3_SOFT_START_TIME_MS)
    {
        SpeedControl_SetOutputScalePercent(100U);
        return;
    }

    g_key3SoftStartElapsedMs += 10U;

    if (g_key3SoftStartElapsedMs >
        KEY3_SOFT_START_TIME_MS)
    {
        g_key3SoftStartElapsedMs =
            KEY3_SOFT_START_TIME_MS;
    }

    percent =
        KEY3_SOFT_START_BEGIN_PERCENT +
        (((100U - KEY3_SOFT_START_BEGIN_PERCENT) *
          g_key3SoftStartElapsedMs) /
         KEY3_SOFT_START_TIME_MS);

    SpeedControl_SetOutputScalePercent(
        (uint16_t)percent
    );
}


static uint8_t Key3_IsExitLineCentered(
    uint8_t mask)
{
    /* X4 or X5 must see the line, while X1/X8 must be clear. */
    if ((mask & 0x18U) == 0U)
    {
        return 0U;
    }

    if ((mask & 0x81U) != 0U)
    {
        return 0U;
    }

    return 1U;
}


static int32_t Key3_TargetFromPercent(
    uint16_t percent)
{
    return
        ((int32_t)g_baseTarget *
         (int32_t)percent) /
        100;
}


static void Key3_ApplyTargetCorrection(
    float correctionPercent,
    uint16_t minimumPercent,
    uint16_t maximumPercent)
{
    int32_t baseLeft;
    int32_t baseRight;
    int32_t correctionTarget;

    baseLeft =
        (int32_t)TrackControl_GetLeftTarget();

    baseRight =
        (int32_t)TrackControl_GetRightTarget();

    correctionTarget =
        (int32_t)(
            ((float)g_baseTarget *
             correctionPercent) /
            100.0f
        );

    g_key3GyroCorrection =
        (int16_t)correctionTarget;

    /* Positive correction turns right: left faster, right slower. */
    SpeedControl_SetTarget(
        Key3_ClampTarget(
            baseLeft + correctionTarget,
            minimumPercent,
            maximumPercent
        ),
        Key3_ClampTarget(
            baseRight - correctionTarget,
            minimumPercent,
            maximumPercent
        )
    );
}


static void Key3_ApplyStraightAngleLoop(void)
{
    float yawError;
    float correctionPercent;
    int16_t lineError;

    lineError =
        TrackControl_GetError();

    /* X3/X6 and farther must be free to start the curve. */
    if ((g_key3StraightReleaseFrames == 0U) &&
        ((lineError >= 3) ||
         (lineError <= -3)))
    {
        g_key3GyroCorrection = 0;
        return;
    }

    yawError =
        Key3_NormalizeAngle(
            Gyro_GetYaw() -
            g_key3StraightYaw
        );

    if (Key3_AbsFloat(yawError) <
        KEY3_STRAIGHT_YAW_DEADBAND_DEG)
    {
        yawError = 0.0f;
    }

    /*
     * Positive yaw/rate means the nose is turning left.
     * Positive output makes the left wheel faster, correcting right.
     */
    correctionPercent =
        (KEY3_STRAIGHT_ANGLE_KP_PERCENT *
         yawError) +
        (KEY3_STRAIGHT_RATE_KD_PERCENT *
         g_key3GyroRate);

    correctionPercent =
        Key3_ClampFloat(
            correctionPercent,
            -KEY3_STRAIGHT_MAX_PERCENT,
            KEY3_STRAIGHT_MAX_PERCENT
        );

    if (g_key3StraightReleaseFrames != 0U)
    {
        TrackControl_ForceStraight();
    }

    Key3_ApplyTargetCorrection(
        correctionPercent,
        KEY3_STRAIGHT_MIN_TARGET_PERCENT,
        KEY3_STRAIGHT_MAX_TARGET_PERCENT
    );
}


static void Key3_ApplyCurveAngleLoop(void)
{
    float correctionPercent;
    float progress;
    float entryScale;
    float exitBlend;
    float exitSpeedPercent;
    float exitLineAssistPercent;
    int32_t trackLeft;
    int32_t trackRight;
    int32_t straightTarget;
    int32_t blendedLeft;
    int32_t blendedRight;
    int32_t correctionTarget;
    uint8_t mask;
    uint8_t lineCentered;
    uint8_t positiveExtreme;
    uint8_t negativeExtreme;
    int16_t lineError;

    if (g_key3CurveDirectionLocked == 0U)
    {
        g_key3GyroCorrection = 0;
        return;
    }

    g_key3AngleError =
        g_key3CurveTargetYaw -
        g_key3CurveAccumYaw;

    /*
     * Differential command sign is opposite to gyro yaw sign.
     * The angle term drives toward +/-180 degrees.
     * The raw gyro-Z term damps a fast rotation before overshoot.
     */
    correctionPercent =
        (-KEY3_CURVE_ANGLE_KP_PERCENT *
         g_key3AngleError) +
        (KEY3_CURVE_RATE_KD_PERCENT *
         g_key3GyroRate);

    correctionPercent =
        Key3_ClampFloat(
            correctionPercent,
            -KEY3_CURVE_MAX_PERCENT,
            KEY3_CURVE_MAX_PERCENT
        );

    progress =
        (g_key3CurveDirection > 0)
            ? -g_key3CurveAccumYaw
            : g_key3CurveAccumYaw;

    mask =
        TrackControl_GetBlackMask();

    lineCentered =
        Key3_IsExitLineCentered(mask);

    positiveExtreme =
        ((mask & 0x01U) != 0U) ? 1U : 0U;

    negativeExtreme =
        ((mask & 0x80U) != 0U) ? 1U : 0U;

    trackLeft =
        (int32_t)TrackControl_GetLeftTarget();

    trackRight =
        (int32_t)TrackControl_GetRightTarget();

    /*
     * Line-edge priority prevents the gyro loop from fighting the
     * outermost sensor. A slower one-wheel pivot makes the turning
     * radius smaller, reducing the chance of leaving the track.
     */
    if (mask == 0x00U)
    {
        if (g_key3CurveDirection > 0)
        {
            trackLeft =
                Key3_TargetFromPercent(
                    KEY3_CURVE_LOST_OUTER_PERCENT
                );

            trackRight = 0;
        }
        else
        {
            trackLeft = 0;

            trackRight =
                Key3_TargetFromPercent(
                    KEY3_CURVE_LOST_OUTER_PERCENT
                );
        }

        if (progress <
            KEY3_CURVE_EXIT_BLEND_START_DEG)
        {
            correctionPercent *=
                KEY3_CURVE_LOST_GYRO_SCALE;
        }
    }
    else if ((positiveExtreme != 0U) &&
             (negativeExtreme == 0U))
    {
        trackLeft =
            Key3_TargetFromPercent(
                KEY3_CURVE_EDGE_OUTER_PERCENT
            );

        trackRight = 0;

        if (progress <
            KEY3_CURVE_EXIT_BLEND_START_DEG)
        {
            if (correctionPercent < 0.0f)
            {
                correctionPercent = 0.0f;
            }

            correctionPercent *=
                KEY3_CURVE_EDGE_GYRO_SCALE;
        }
    }
    else if ((negativeExtreme != 0U) &&
             (positiveExtreme == 0U))
    {
        trackLeft = 0;

        trackRight =
            Key3_TargetFromPercent(
                KEY3_CURVE_EDGE_OUTER_PERCENT
            );

        if (progress <
            KEY3_CURVE_EXIT_BLEND_START_DEG)
        {
            if (correctionPercent > 0.0f)
            {
                correctionPercent = 0.0f;
            }

            correctionPercent *=
                KEY3_CURVE_EDGE_GYRO_SCALE;
        }
    }
    else if ((mask & 0x42U) != 0U)
    {
        /* X2/X7 already give a strong line command; avoid over-correction. */
        if (progress <
            KEY3_CURVE_EXIT_BLEND_START_DEG)
        {
            correctionPercent *=
                KEY3_CURVE_MID_GYRO_SCALE;
        }
    }

    /*
     * Ease into the first 35 degrees of each bend. This removes the
     * sudden straight-to-curve torque step that can throw the ball and
     * make the car widen the turn before the inner wheel slows down.
     */
    entryScale = 1.0f;

    if (progress < KEY3_CURVE_ENTRY_RAMP_END_DEG)
    {
        float entryProgress;

        entryProgress =
            Key3_ClampFloat(
                progress /
                KEY3_CURVE_ENTRY_RAMP_END_DEG,
                0.0f,
                1.0f
            );

        entryScale =
            (KEY3_CURVE_ENTRY_SPEED_PERCENT / 100.0f) +
            (entryProgress *
             (1.0f -
              (KEY3_CURVE_ENTRY_SPEED_PERCENT / 100.0f)));
    }

    trackLeft =
        (int32_t)((float)trackLeft * entryScale);

    trackRight =
        (int32_t)((float)trackRight * entryScale);

    exitBlend = 0.0f;

    if (progress > KEY3_CURVE_EXIT_BLEND_START_DEG)
    {
        exitBlend =
            (progress -
             KEY3_CURVE_EXIT_BLEND_START_DEG) /
            (KEY3_CURVE_EXIT_BLEND_END_DEG -
             KEY3_CURVE_EXIT_BLEND_START_DEG);

        exitBlend =
            Key3_ClampFloat(
                exitBlend,
                0.0f,
                1.0f
            );
    }

    /*
     * Near the exit, the main line differential is allowed to fade all
     * the way to equal-wheel motion. A small, bounded X1-X8 correction
     * remains so the line can move into X4/X5 without overpowering the
     * gyro's 180-degree heading limit.
     */
    exitLineAssistPercent = 0.0f;

    if ((progress >=
         KEY3_CURVE_EXIT_LINE_ASSIST_START_DEG) &&
        (lineCentered == 0U) &&
        (mask != 0x00U))
    {
        lineError =
            TrackControl_GetError();

        exitLineAssistPercent =
            Key3_ClampFloat(
                (float)lineError,
                -KEY3_CURVE_EXIT_LINE_ASSIST_MAX_PERCENT,
                KEY3_CURVE_EXIT_LINE_ASSIST_MAX_PERCENT
            );
    }

    correctionPercent +=
        exitLineAssistPercent;

    correctionPercent =
        Key3_ClampFloat(
            correctionPercent,
            -KEY3_CURVE_MAX_PERCENT,
            KEY3_CURVE_MAX_PERCENT
        );

    exitSpeedPercent =
        100.0f -
        (exitBlend *
         (100.0f -
          KEY3_CURVE_EXIT_SPEED_PERCENT));

    straightTarget =
        (int32_t)(
            ((float)g_baseTarget *
             exitSpeedPercent) /
            100.0f
        );

    blendedLeft =
        trackLeft +
        (int32_t)(
            ((float)(straightTarget - trackLeft)) *
            exitBlend
        );

    blendedRight =
        trackRight +
        (int32_t)(
            ((float)(straightTarget - trackRight)) *
            exitBlend
        );

    correctionTarget =
        (int32_t)(
            ((float)g_baseTarget *
             correctionPercent) /
            100.0f
        );

    g_key3GyroCorrection =
        (int16_t)correctionTarget;

    SpeedControl_SetTarget(
        Key3_ClampTarget(
            blendedLeft + correctionTarget,
            KEY3_CURVE_MIN_TARGET_PERCENT,
            KEY3_CURVE_MAX_TARGET_PERCENT
        ),
        Key3_ClampTarget(
            blendedRight - correctionTarget,
            KEY3_CURVE_MIN_TARGET_PERCENT,
            KEY3_CURVE_MAX_TARGET_PERCENT
        )
    );
}

static void Key3_ApplyGyroAssist(void)
{
    if ((g_carMode != CAR_MODE_KEY3) ||
        (g_gyroReady == 0U) ||
        (TrackControl_IsRunning() == 0U))
    {
        return;
    }

    g_key3GyroRate =
        Gyro_GetZRateDps();

    if (g_key3RouteStage ==
        KEY3_ROUTE_STRAIGHT)
    {
        Key3_ApplyStraightAngleLoop();
    }
    else
    {
        Key3_ApplyCurveAngleLoop();
    }
}


static void Key3_Update10ms(void)
{
    float currentYaw;
    float yawStep;
    float progress;
    int8_t direction;

    if ((g_carMode != CAR_MODE_KEY3) ||
        (g_key3RouteFault !=
         KEY3_ROUTE_FAULT_NONE))
    {
        return;
    }

    Key3_UpdateSoftStart10ms();

    g_key3StageElapsedMs += 10U;
    g_key3GyroRate =
        Gyro_GetZRateDps();

    if (g_key3RouteStage ==
        KEY3_ROUTE_STRAIGHT)
    {
        g_key3StagePulses =
            Key3_GetStagePulses();

        if (g_key3StraightReleaseFrames != 0U)
        {
            g_key3StraightReleaseFrames--;
        }

        if (g_key3StagePulses >=
            KEY3_STRAIGHT_1500MM_PULSES)
        {
            if (g_key3StraightMarkCount <
                0xFFFFFFFFUL)
            {
                g_key3StraightMarkCount++;
            }

            Key3_MarkTransition();
            Key3_EnterCurve();
            Key3_ApplyGyroAssist();
            return;
        }

        if (g_key3StageElapsedMs >=
            KEY3_STRAIGHT_TIMEOUT_MS)
        {
            g_key3RouteFault =
                KEY3_ROUTE_FAULT_STRAIGHT_TIMEOUT;
            return;
        }

        Key3_ApplyGyroAssist();
        return;
    }

    /* CURVE: unwrap yaw incrementally so crossing +/-180 is safe. */
    currentYaw =
        Gyro_GetYaw();

    yawStep =
        Key3_NormalizeAngle(
            currentYaw -
            g_key3CurveLastYaw
        );

    g_key3CurveLastYaw =
        currentYaw;

    /* Reject an impossible one-frame jump but keep normal 500 dps motion. */
    if (Key3_AbsFloat(yawStep) <= 15.0f)
    {
        g_key3CurveAccumYaw +=
            yawStep;
    }

    if (g_key3CurveDirectionLocked == 0U)
    {
        direction =
            Key3_DetectCurveDirection();

        if (direction != 0)
        {
            Key3_LockCurveDirection(
                direction
            );
        }
        else if (g_key3StageElapsedMs >=
                 KEY3_DIRECTION_LOCK_DELAY_MS)
        {
            direction =
                (g_key3LastCurveDirection != 0)
                    ? g_key3LastCurveDirection
                    : KEY3_DEFAULT_CURVE_DIRECTION;

            Key3_LockCurveDirection(
                direction
            );
        }
    }

    if (g_key3CurveDirectionLocked != 0U)
    {
        progress =
            (g_key3CurveDirection > 0)
                ? -g_key3CurveAccumYaw
                : g_key3CurveAccumYaw;

        if ((progress >=
             KEY3_CURVE_EXIT_MIN_DEG) &&
            (progress <=
             KEY3_CURVE_EXIT_MAX_DEG) &&
            (Key3_AbsFloat(
                 g_key3GyroRate) <=
             KEY3_CURVE_EXIT_MAX_RATE_DPS) &&
            (Key3_IsExitLineCentered(
                 TrackControl_GetBlackMask()) != 0U))
        {
            if (g_key3CurveCompleteFrames <
                KEY3_CURVE_COMPLETE_FRAMES)
            {
                g_key3CurveCompleteFrames++;
            }
        }
        else
        {
            g_key3CurveCompleteFrames = 0U;
        }

        if (g_key3CurveCompleteFrames >=
            KEY3_CURVE_COMPLETE_FRAMES)
        {
            if (g_key3CurveMarkCount <
                0xFFFFFFFFUL)
            {
                g_key3CurveMarkCount++;
            }

            Key3_MarkTransition();
            Key3_EnterStraight();
            Key3_ApplyGyroAssist();
            return;
        }
    }

    if (g_key3StageElapsedMs >=
        KEY3_CURVE_TIMEOUT_MS)
    {
        g_key3RouteFault =
            KEY3_ROUTE_FAULT_CURVE_TIMEOUT;
        return;
    }

    Key3_ApplyGyroAssist();
}


/* =========================================================
 * KEY1??
 * ========================================================= */

static void StartKey1Car(void)
{
    if (g_baseTarget == 0U)
    {
        if (CalibrateSpeed() == 0U)
        {
            return;
        }
    }

    SpeedControl_SetPwmProfile(
        KEY1_PI_BASE_PWM,
        KEY1_PI_MAX_PWM
    );

    TrackControl_SetKey2Mode(0U);

    TrackControl_SetBaseTarget(
        g_baseTarget
    );

    TrackControl_Start();

    if (TrackControl_GetFault() !=
        TRACK_FAULT_NONE)
    {
        g_carMode =
            CAR_MODE_IDLE;

        LED_Off();

        ShowMessage(
            (const u8 *)"START ERR",
            RED
        );

        return;
    }

    g_carMode =
        CAR_MODE_KEY1;

    LED_On();

    ShowKey1Running();
}


/* =========================================================
 * KEY2 independent KEY1 copy
 * ========================================================= */

static void StartKey2Car(void)
{

    if (g_baseTarget == 0U)
    {
        if (CalibrateSpeed() == 0U)
        {
            return;
        }
    }

    Stopwatch_Reset();
    Race_ResetState();
    Key3_ResetState();

    SpeedControl_SetPwmProfile(
        KEY2_PI_BASE_PWM,
        KEY2_PI_MAX_PWM
    );

    TrackControl_SetKey2Mode(1U);

    /* KEY2 target = calibrated KEY1 target x 116%. */
    TrackControl_SetBaseTarget(
        ScaleTarget(
            g_baseTarget,
            KEY2_TARGET_PERCENT
        )
    );

    TrackControl_Start();

    if (TrackControl_GetFault() !=
        TRACK_FAULT_NONE)
    {
        SpeedControl_SetPwmProfile(
            KEY1_PI_BASE_PWM,
            KEY1_PI_MAX_PWM
        );

        TrackControl_SetBaseTarget(
            g_baseTarget
        );

        g_carMode =
            CAR_MODE_IDLE;

        LED_Off();

        ShowMessage(
            (const u8 *)"RACE START ERR",
            RED
        );

        return;
    }

    g_carMode =
        CAR_MODE_KEY2;

    g_raceLastFrameCount =
        TrackUART_GetFrameCount();

    Stopwatch_Start();

    LED_On();

    ShowRaceRunning();
}


/* =========================================================
 * KEY2 independent KEY1 copy
 * ========================================================= */

static void FinishRace(void)
{
    uint32_t finalTimeMs;

    Stopwatch_Stop();

    finalTimeMs =
        g_elapsedMs;

    TrackControl_Stop();

    Motor_Brake();

    g_carMode =
        CAR_MODE_IDLE;

    SpeedControl_SetPwmProfile(
        KEY1_PI_BASE_PWM,
        KEY1_PI_MAX_PWM
    );

    TrackControl_SetBaseTarget(
        g_baseTarget
    );

    LED_Off();

    delay_ms(
        RACE_BRAKE_HOLD_MS
    );

    Motor_Stop();

    ShowRaceFinished(
        finalTimeMs
    );
}


/* =========================================================
 * KEY3??
 * ========================================================= */

static void StartKey3Car(void)
{
    if (g_gyroReady == 0U)
    {
        ShowMessage(
            (const u8 *)"K3 GYRO ERR",
            RED
        );

        return;
    }

    if (g_baseTarget == 0U)
    {
        if (CalibrateSpeed() == 0U)
        {
            return;
        }
    }

    Stopwatch_Reset();
    Race_ResetState();
    Key3_ResetState();

    TrackControl_Stop();
    SpeedControl_Stop();
    Motor_Stop();

    SpeedControl_SetPwmProfile(
        KEY3_PI_BASE_PWM,
        KEY3_PI_MAX_PWM
    );

    TrackControl_SetKey2Mode(0U);
    TrackControl_SetBaseTarget(
        g_baseTarget
    );

    SpeedControl_SetOutputScalePercent(
        KEY3_SOFT_START_BEGIN_PERCENT
    );

    TrackControl_Start();

    if (TrackControl_GetFault() !=
        TRACK_FAULT_NONE)
    {
        RestoreKey1Defaults();

        ShowMessage(
            (const u8 *)"K3 TRACK ERR",
            RED
        );

        return;
    }

    Stopwatch_Start();

    /* One fresh stationary sample establishes the first straight heading. */
    Gyro_Update();

    g_carMode =
        CAR_MODE_KEY3;

    g_key3RouteStage =
        KEY3_ROUTE_STRAIGHT;

    Key3_SaveStageStartCounts();

    g_key3StraightYaw =
        Gyro_GetYaw();

    g_key3StraightReleaseFrames = 0U;

    SpeedControl_SetStraightBalance(1U);
    Key3_ApplyGyroAssist();

    LED_On();
    ShowKey3Running();
}


/* =========================================================
 * ??KEY1????
 * ========================================================= */

static void RestoreKey1Defaults(void)
{
    SpeedControl_SetOutputScalePercent(100U);

    TrackControl_SetKey2Mode(0U);

    SpeedControl_SetPwmProfile(
        KEY1_PI_BASE_PWM,
        KEY1_PI_MAX_PWM
    );

    TrackControl_SetBaseTarget(
        g_baseTarget
    );
}


/* =========================================================
 * ??????
 * ========================================================= */

static void HandleControlFault(
    const u8 *message)
{
    Stopwatch_Stop();

    TrackControl_Stop();
    SpeedControl_Stop();
    Motor_Stop();

    RestoreKey1Defaults();

    g_carMode =
        CAR_MODE_IDLE;

    LED_Off();

    ShowMessage(
        message,
        RED
    );
}


/* =========================================================
 * KEY4???????
 * ========================================================= */

static void ClearCar(void)
{
    uint8_t wasRunning;

    wasRunning =
        (uint8_t)(
            (g_carMode != CAR_MODE_IDLE) ||
            (TrackControl_IsRunning() != 0U) ||
            (SpeedControl_IsRunning() != 0U)
        );

    Stopwatch_Stop();

    TrackControl_Clear();
    SpeedControl_Stop();

    if (wasRunning != 0U)
    {
        Motor_Brake();

        delay_ms(
            MANUAL_BRAKE_HOLD_MS
        );
    }

    Motor_Stop();

    Encoder_Reset();

    Stopwatch_Reset();
    Race_ResetState();
    Key3_ResetState();

    RestoreKey1Defaults();

    g_carMode =
        CAR_MODE_IDLE;

    LED_Off();

    ShowMessage(
        (const u8 *)"CLEARED",
        MAGENTA
    );

    WaitWithServices(300U);

    ShowReady();
}


/* =========================================================
 * main
 * ========================================================= */

int main(void)
{
    uint32_t waitCount;
    uint32_t currentFrameCount;
    uint8_t currentMask;
    uint8_t serviceDivider = 0U;
    uint8_t keyEvents;

    TrackControlFault trackFault;

    SYSCFG_DL_init();

    Motor_Init();
    Motor_Stop();

    Encoder_Init();
    SpeedControl_Init();

    LCD_Init();

    KEY_Init();
    LED_Init();
    Buzzer_Init();

    TrackUART_Init();

    LED_Off();

    /*
     * Initialize the gyroscope for KEY3 straight/curve angle loops.
     * KEY1 and KEY2 remain usable without gyro assistance.
     */
    if (ENABLE_GYRO_FUNCTIONS != 0U)
    {
        ShowMessage(
            (const u8 *)"GYRO CAL STILL",
            CYAN
        );

        if (Gyro_Init() != false)
        {
            g_gyroReady = 1U;
        }
        else
        {
            g_gyroReady = 0U;

            ShowMessage(
                (const u8 *)"GYRO INIT ERR",
                RED
            );

            delay_ms(1000);
        }
    }
    else
    {
        g_gyroReady = 0U;

        ShowMessage(
            (const u8 *)"GYRO OFF K2 PD",
            CYAN
        );

        delay_ms(300);
    }


    ShowMessage(
        (const u8 *)"WAIT TRACK",
        CYAN
    );

    waitCount =
        TRACK_STARTUP_WAIT_MS /
        10U;

    while (waitCount > 0U)
    {
        Motor_Stop();

        Service10ms();

        delay_ms(10);

        waitCount--;
    }

    TrackUART_RequestDigitalData();

    WaitWithServices(100U);

    TrackUART_RequestDigitalData();

    waitCount =
        TRACK_FRAME_TIMEOUT_10MS;

    while ((waitCount > 0U) &&
           (TrackUART_HasValidFrame() == 0U))
    {
        Motor_Stop();

        Service10ms();

        delay_ms(10);

        waitCount--;
    }

    if (TrackUART_HasValidFrame() == 0U)
    {
        Motor_Stop();

        LED_Off();

        ShowMessage(
            (const u8 *)"TRACK UART ERR",
            RED
        );

        while (1)
        {
            Motor_Stop();

            Service10ms();

            delay_ms(10);
        }
    }

    /*
     * ????????????????
     */
    (void)KEY_GetPressEvents();

    TrackControl_Init();

    Stopwatch_Reset();
    Race_ResetState();
    Key3_ResetState();

    /* WAIT TRACK and UART validation are complete. */
    Buzzer_Beep(300U);
    WaitWithServices(300U);

    ShowReady();

    while (1)
    {
        /*
         * KEY2?KEY3?????
         */
        if ((g_carMode ==
             CAR_MODE_KEY2) ||
            (g_carMode ==
             CAR_MODE_KEY3))
        {
            Stopwatch_Update();
        }

        /*
         * KEY1?KEY2???TrackControl???
         */
        if (TrackControl_IsRunning() != 0U)
        {
            TrackControl_Update();

            if (g_carMode == CAR_MODE_KEY3)
            {
                Key3_ApplyGyroAssist();
            }

            trackFault =
                TrackControl_GetFault();

            if (trackFault !=
                TRACK_FAULT_NONE)
            {
                HandleControlFault(
                    (const u8 *)"TRACK FAULT"
                );
            }
            else if (g_carMode ==
                     CAR_MODE_KEY2)
            {
                currentFrameCount =
                    TrackUART_GetFrameCount();

                /*
                 * ?????????????
                 */
                if (currentFrameCount !=
                    g_raceLastFrameCount)
                {
                    g_raceLastFrameCount =
                        currentFrameCount;

                    currentMask =
                        TrackUART_GetDigitalMask();

                    if (Race_ProcessNewFrame(
                            currentMask
                        ) != 0U)
                    {
                        FinishRace();
                    }
                }
            }
        }

        /* KEY3 repeating 1.5 m / 180-degree route supervision. */
        if (g_carMode ==
            CAR_MODE_KEY3)
        {
            if (SpeedControl_HasFault() != 0U)
            {
                HandleControlFault(
                    (const u8 *)"K3 ENC FAULT"
                );
            }
            else if (g_key3RouteFault ==
                     KEY3_ROUTE_FAULT_STRAIGHT_TIMEOUT)
            {
                HandleControlFault(
                    (const u8 *)"K3 STR TIMEOUT"
                );
            }
            else if (g_key3RouteFault ==
                     KEY3_ROUTE_FAULT_CURVE_TIMEOUT)
            {
                HandleControlFault(
                    (const u8 *)"K3 CUR TIMEOUT"
                );
            }
        }

        /*
         * KEY2?1?????LCD?
         */
        if ((g_carMode ==
             CAR_MODE_KEY2) &&
            ((g_elapsedMs -
              g_lastLcdMs) >=
             RACE_LCD_UPDATE_MS))
        {
            g_lastLcdMs =
                g_elapsedMs;

            ShowElapsedTimeAt(
                54,
                g_elapsedMs
            );
        }

        /* KEY3 route, distance, angle and marker display. */
        if ((g_carMode ==
             CAR_MODE_KEY3) &&
            ((g_elapsedMs -
              g_lastLcdMs) >=
             KEY3_LCD_UPDATE_MS))
        {
            g_lastLcdMs =
                g_elapsedMs;

            ShowKey3Status();
        }

        serviceDivider++;

        if (serviceDivider >=
            SERVICE_10MS_DIVIDER)
        {
            serviceDivider = 0U;

            Service10ms();

            keyEvents =
                KEY_GetPressEvents();

            /*
             * KEY1:
             * ?30.45??????
             */
            if ((keyEvents &
                 KEY_EVENT_1) != 0U)
            {
                if (Car_IsIdle() != 0U)
                {
                    StartKey1Car();
                }
            }

            /*
             * KEY2:
             * ????????????????
             */
            if ((keyEvents &
                 KEY_EVENT_2) != 0U)
            {
                if (Car_IsIdle() != 0U)
                {
                    StartKey2Car();
                }
            }

            /*
             * KEY3:
             * Repeating 1.5 m straight + gyro 180-degree half circle.
             * Runs continuously until KEY4.
             */
            if ((keyEvents &
                 KEY_EVENT_3) != 0U)
            {
                if (Car_IsIdle() != 0U)
                {
                    StartKey3Car();
                }
            }

            /*
             * KEY4:
             * ???????????
             */
            if ((keyEvents &
                 KEY_EVENT_4) != 0U)
            {
                ClearCar();
            }
        }

        delay_ms(
            MAIN_LOOP_DELAY_MS
        );
    }
}