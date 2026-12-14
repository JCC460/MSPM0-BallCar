#include "track_control.h"
#include "track_uart.h"
#include "speed_control.h"
#include "encoder.h"
#include "motor.h"
#include <stdint.h>


/* =========================================================
 * Control modes
 *
 * KEY1: original stable PD + strong curve differential.
 * KEY2: based on the KEY1 algorithm.
 *
 * X4/X5 center control and X2/X7, X1/X8 recovery remain based on KEY1.
 * KEY2 stage selection uses the actual sensor bits, not summed-error
 * thresholds, so X2+X3 cannot be mistaken for X1/X8.
 * The X3/X6 light-error stage is changed to one-side acceleration:
 * the outer wheel is accelerated while the other wheel keeps the base
 * speed. When the line returns to the X4/X5 center area, KEY2 gives one
 * straight command and clears the old derivative before resuming PD.
 * This reduces the reverse kick that can cause left-right oscillation.
 *
 * No gyro, pulse correction or timed state machine is used by KEY2.
 * ========================================================= */


/* =========================================================
 * KEY1 original parameters: keep unchanged.
 * ========================================================= */

#define LINE_KP_PERCENT              (3)
#define LINE_KD_PERCENT              (1)

/* X3-X6 center region uses its own mild PD parameters so the
 * original KEY1 parameters above remain unchanged.
 */
#define CENTER_KP_PERCENT            (5)
#define CENTER_KD_PERCENT            (1)

/* X3-X6 center region: one wheel stays at base, the other may
 * accelerate by at most 10% of g_baseTarget.
 * With g_baseTarget=100, the output range is 100-110.
 */
#define CENTER_SENSOR_MASK           (0x3CU)
#define CENTER_MAX_BOOST_PERCENT     (10)

#define LIGHT_CURVE_THRESHOLD        (3)
#define MID_CURVE_THRESHOLD          (5)
#define LARGE_ERROR_THRESHOLD        (7)

#define LIGHT_CURVE_BASE_PERCENT     (90)
#define MID_CURVE_BASE_PERCENT       (70)
#define EXTREME_CURVE_BASE_PERCENT   (50)

#define LIGHT_OUTER_PERCENT          (150)
#define LIGHT_INNER_PERCENT          (70)

#define MID_OUTER_PERCENT            (275)
#define MID_INNER_PERCENT            (30)

#define EXTREME_OUTER_PERCENT        (300)
#define EXTREME_INNER_PERCENT        (20)

/*
 * KEY1 two-sensor control table.
 *
 * With g_baseTarget = 100:
 * Straight drift X3+X4 -> 106 / 100
 * X4+X5 -> 100 / 100
 * Straight drift X5+X6 -> 100 / 106
 *
 * Any KEY1 state containing X2 or X7, but not X1/X8:
 * outer wheel = 275%, inner wheel = 30%.
 *
 * This makes X2+X3 -> 275 / 30 and X6+X7 -> 30 / 275.
 * No X2-X7 combination can command a stopped wheel.
 */
/* Straight-line drift from X4+X5 into X3+X4 or X5+X6. */
#define KEY1_CENTER_RETURN_OUTER_PERCENT (110)
#define KEY1_CENTER_RETURN_INNER_PERCENT (100)

/* Curve continuation after X2/X7 has already been reached. */
#define KEY1_CENTER_PAIR_OUTER_PERCENT   (135)
#define KEY1_CENTER_PAIR_INNER_PERCENT   (85)

/*
 * A new X3/X6 direction must persist for two UART frames before
 * the 135/85 bend-entry differential is accepted. The first frame
 * uses 110/100 to reject a single noisy sensor transition.
 */
#define KEY1_ENTRY_CONFIRM_FRAMES        (2U)

/*
 * X4/X5 anti-serpentine filter:
 * an opposite center-side reading must persist for two consecutive
 * UART frames before KEY1 reverses the center correction.
 */
#define KEY1_CENTER_SWITCH_CONFIRM_FRAMES (2U)

/*
 * KEY1 all-white lost-line pivot.
 * Search immediately in the last reliable curve direction.
 */
#define KEY1_LOST_OUTER_PERCENT           (300)
#define KEY1_LOST_INNER_PERCENT           (0)

#define KEY1_MID_OUTER_PERCENT           (275)
#define KEY1_MID_INNER_PERCENT          (30)


/* KEY1 sensor-responsibility tuning in this version:
 * - X4/X5: original center PD 5/1 and 10% cap are preserved.
 * - X4/X5 opposite-side change requires 2 confirming UART frames.
 * - X4/X5 enables encoder cross-coupled speed-difference balance.
 * - X3/X6: bend entry, first frame 110/100, confirmed 135/85.
 * - X2/X7: main turning stage, 275/30.
 * - X1/X8: emergency turning stage, 300/20.
 * - All-white lost line: immediate pivot search at 300/0.
 * - No gyroscope is used by KEY1.
 * KEY2 parameters and control stages are unchanged.
 */

/* =========================================================
 * KEY2 manual tuning parameters.
 *
 * Starting values are copied exactly from KEY1.
 * Change only this KEY2 block during KEY2 tests.
 *
 * IMPORTANT:
 * - KEY2_LINE_KP_PERCENT and KEY2_LINE_KD_PERCENT are used only
 *   while |error| is smaller than KEY2_LIGHT_CURVE_THRESHOLD.
 * - X3/X6 normally produce |error| >= 3, so their main correction
 *   is controlled by KEY2_LIGHT_OUTER/INNER_PERCENT, not KP/KD.
 * ========================================================= */

#define KEY2_LINE_KP_PERCENT              (10)
#define KEY2_LINE_KD_PERCENT              (15)

/* KEY2 X4/X5 center-region PD correction limit.
 * 40 means the two wheel targets are limited to at most 140% / 60%
 * while KEY2 is in the center sensor zone.
 */
#define KEY2_CENTER_MAX_TURN_PERCENT      (35)

/* Opposite X4/X5 direction must persist for this many UART frames. */
#define KEY2_CENTER_SWITCH_CONFIRM_FRAMES (2U)

#define KEY2_LIGHT_CURVE_THRESHOLD        (3)
#define KEY2_MID_CURVE_THRESHOLD          (5)
#define KEY2_LARGE_ERROR_THRESHOLD        (7)

#define KEY2_LIGHT_CURVE_BASE_PERCENT     (90)
#define KEY2_MID_CURVE_BASE_PERCENT       (70)
#define KEY2_EXTREME_CURVE_BASE_PERCENT   (50)

/* X3/X6: accelerate only the outer wheel; keep the other at base speed. */
#define KEY2_LIGHT_OUTER_PERCENT          (140)
#define KEY2_LIGHT_INNER_PERCENT          (100)

#define KEY2_MID_OUTER_PERCENT            (225)
#define KEY2_MID_INNER_PERCENT            (52)

#define KEY2_EXTREME_OUTER_PERCENT        (240)
#define KEY2_EXTREME_INNER_PERCENT        (40)

/* Lost line never commands a zero-speed inner wheel. */
#define KEY2_LOST_OUTER_PERCENT           (185)
#define KEY2_LOST_INNER_PERCENT           (20)


/* =========================================================
 * Common limits
 * ========================================================= */

#define MIN_TARGET_PERCENT           (0)
#define KEY1_MAX_TARGET_PERCENT      (300)
#define MAX_TARGET_PERCENT           (240)
#define NO_LINE_SPEED_PERCENT        (80)
#define UART_STALE_LIMIT             (250U)


static uint8_t g_running = 0U;
static uint8_t g_key2Mode = 0U;

static TrackControlFault g_fault =
    TRACK_FAULT_NONE;

static uint16_t g_baseTarget = 0U;

static int16_t g_error = 0;
static int16_t g_lastError = 0;

static int16_t g_leftTarget = 0;
static int16_t g_rightTarget = 0;

static uint8_t g_blackMask = 0U;

static uint32_t g_lastFrameCount = 0U;
static uint16_t g_uartStaleCount = 0U;

/* Set while KEY2 is using the X3/X6 one-side acceleration stage. */
static uint8_t g_key2LightBoostActive = 0U;

/* KEY2 X4/X5 center-zone direction confirmation state. */
static int8_t g_key2CenterDirection = 0;
static int8_t g_key2PendingDirection = 0;
static uint8_t g_key2PendingFrames = 0U;

/*
 * KEY1 curve continuation state:
 *  0 = normal/straight
 * +1 = line was on X2 side; keep stronger correction through X3+X4
 * -1 = line was on X7 side; keep stronger correction through X5+X6
 */
static int8_t g_key1CurveDirection = 0;
static uint8_t g_key1EntryFrames = 0U;

/* X4/X5 accepted side and opposite-side confirmation. */
static int8_t g_key1CenterDirection = 0;
static int8_t g_key1CenterPendingDirection = 0;
static uint8_t g_key1CenterPendingFrames = 0U;

/*
 * Last reliable curve direction.
 * Updated only by X3/X6, X2/X7 or X1/X8, not by X4/X5 noise.
 */
static int8_t g_key1LostSearchDirection = 0;


/* =========================================================
 * Helpers
 * ========================================================= */

static int32_t Track_Abs32(
    int32_t value)
{
    if (value < 0)
    {
        return -value;
    }

    return value;
}


static int32_t Track_Clamp32(
    int32_t value,
    int32_t minimum,
    int32_t maximum)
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


static int32_t Track_Percent(
    int32_t value,
    int32_t percent)
{
    return
        (value * percent) /
        100;
}


static void Track_SetTargets(
    int32_t leftTarget,
    int32_t rightTarget);


/*
 * Returns 1 only when every active sensor is inside X3-X6.
 *
 * bit2=X3, bit3=X4, bit4=X5, bit5=X6
 * CENTER_SENSOR_MASK = 0x3C
 */
static uint8_t Track_IsCenterRegion(
    uint8_t mask)
{
    if (mask == 0U)
    {
        return 0U;
    }

    return
        ((mask & (uint8_t)(~CENTER_SENSOR_MASK)) == 0U)
        ? 1U
        : 0U;
}


/*
 * X3-X6 center-region control:
 *
 * - No wheel is slowed below g_baseTarget.
 * - Only the required outer wheel is accelerated.
 * - The acceleration is calculated by PD.
 * - The acceleration is limited to CENTER_MAX_BOOST_PERCENT.
 *
 * With base=100 and the initial KP/KD values:
 * X4 only: 110/100
 * X5 only: 100/110
 * X4 only: approximately 105-110/100 (limited)
 * X5 only: approximately 100/105-110 (limited)
 * X4+X5: 100/100
 */
static void Track_ApplyCenterBoost(
    int16_t newError)
{
    int32_t derivative;
    int32_t proportionalBoost;
    int32_t derivativeBoost;
    int32_t signedBoost;
    int32_t boost;
    int32_t maximumBoost;
    int32_t leftTarget;
    int32_t rightTarget;

    derivative =
        (int32_t)newError -
        (int32_t)g_lastError;

    proportionalBoost =
        ((int32_t)newError *
         (int32_t)g_baseTarget *
         CENTER_KP_PERCENT) /
        100;

    derivativeBoost =
        (derivative *
         (int32_t)g_baseTarget *
         CENTER_KD_PERCENT) /
        100;

    signedBoost =
        proportionalBoost +
        derivativeBoost;

    boost =
        Track_Abs32(
            signedBoost
        );

    maximumBoost =
        Track_Percent(
            (int32_t)g_baseTarget,
            CENTER_MAX_BOOST_PERCENT
        );

    boost =
        Track_Clamp32(
            boost,
            0,
            maximumBoost
        );

    leftTarget = (int32_t)g_baseTarget;
    rightTarget = (int32_t)g_baseTarget;

    if (newError > 0)
    {
        /* X3/X4 side: accelerate the left outer wheel only. */
        leftTarget += boost;
    }
    else if (newError < 0)
    {
        /* X5/X6 side: accelerate the right outer wheel only. */
        rightTarget += boost;
    }

    if (g_key2Mode == 0U)
    {
        SpeedControl_SetStraightBalance(1U);
    }

    Track_SetTargets(
        leftTarget,
        rightTarget
    );

    g_error = newError;
    g_lastError = newError;
}


static void Track_ResetKey1CurveState(void)
{
    g_key1CurveDirection = 0;
    g_key1EntryFrames = 0U;
}


static void Track_ResetKey1CenterFilter(void)
{
    g_key1CenterDirection = 0;
    g_key1CenterPendingDirection = 0;
    g_key1CenterPendingFrames = 0U;
}


static void Track_ResetKey2CenterFilter(void)
{
    g_key2CenterDirection = 0;
    g_key2PendingDirection = 0;
    g_key2PendingFrames = 0U;
}


static void Track_SetTargets(
    int32_t leftTarget,
    int32_t rightTarget)
{
    int32_t minimumTarget;
    int32_t maximumTarget;

    minimumTarget =
        Track_Percent(
            (int32_t)g_baseTarget,
            MIN_TARGET_PERCENT
        );

    maximumTarget =
        Track_Percent(
            (int32_t)g_baseTarget,
            (g_key2Mode != 0U)
                ? MAX_TARGET_PERCENT
                : KEY1_MAX_TARGET_PERCENT
        );

    if (minimumTarget < 0)
    {
        minimumTarget = 0;
    }

    if (maximumTarget < minimumTarget)
    {
        maximumTarget = minimumTarget;
    }

    if (maximumTarget > 1000)
    {
        maximumTarget = 1000;
    }

    leftTarget =
        Track_Clamp32(
            leftTarget,
            minimumTarget,
            maximumTarget
        );

    rightTarget =
        Track_Clamp32(
            rightTarget,
            minimumTarget,
            maximumTarget
        );

    if (((int16_t)leftTarget == g_leftTarget) &&
        ((int16_t)rightTarget == g_rightTarget))
    {
        return;
    }

    g_leftTarget = (int16_t)leftTarget;
    g_rightTarget = (int16_t)rightTarget;

    SpeedControl_SetTarget(
        g_leftTarget,
        g_rightTarget
    );
}


/*
 * direction > 0:
 * left wheel is outer, right wheel is inner.
 *
 * direction < 0:
 * right wheel is outer, left wheel is inner.
 */
static void Track_SetStrongCurve(
    int8_t direction,
    int32_t outerPercent,
    int32_t innerPercent)
{
    int32_t outerTarget;
    int32_t innerTarget;

    SpeedControl_SetStraightBalance(0U);

    outerTarget =
        Track_Percent(
            (int32_t)g_baseTarget,
            outerPercent
        );

    innerTarget =
        Track_Percent(
            (int32_t)g_baseTarget,
            innerPercent
        );

    if (direction > 0)
    {
        Track_SetTargets(
            outerTarget,
            innerTarget
        );
    }
    else
    {
        Track_SetTargets(
            innerTarget,
            outerTarget
        );
    }
}


static void Track_SetFault(
    TrackControlFault fault)
{
    g_fault = fault;

    SpeedControl_SetStraightBalance(0U);
    g_running = 0U;

    g_leftTarget = 0;
    g_rightTarget = 0;

    SpeedControl_Stop();
    Motor_Stop();
}


/* =========================================================
 * Sensor error calculation
 * ========================================================= */

/*
 * Original KEY1 error calculation: active weights are summed.
 * This is deliberately preserved so KEY1 remains unchanged.
 */
static int16_t Track_CalculateKey1Error(
    uint8_t mask)
{
    int16_t error = 0;

    if ((mask & 0x80U) != 0U) { error -= 7; }
    if ((mask & 0x40U) != 0U) { error -= 5; }
    if ((mask & 0x20U) != 0U) { error -= 3; }
    if ((mask & 0x10U) != 0U) { error -= 1; }
    if ((mask & 0x08U) != 0U) { error += 1; }
    if ((mask & 0x04U) != 0U) { error += 3; }
    if ((mask & 0x02U) != 0U) { error += 5; }
    if ((mask & 0x01U) != 0U) { error += 7; }

    return error;
}


typedef enum
{
    KEY2_SENSOR_ZONE_CENTER = 0,
    KEY2_SENSOR_ZONE_LIGHT,
    KEY2_SENSOR_ZONE_MID,
    KEY2_SENSOR_ZONE_EXTREME

} Key2SensorZone;


/*
 * KEY2 uses the actual outermost active sensor to choose the stage.
 * It does not use a sum threshold, so X2+X3 cannot be mistaken for X1.
 *
 * TrackUART bit mapping:
 * bit0=X1, bit1=X2, bit2=X3, bit3=X4,
 * bit4=X5, bit5=X6, bit6=X7, bit7=X8.
 */
static Key2SensorZone Track_GetKey2SensorZone(
    uint8_t mask,
    int8_t *direction)
{
    uint8_t positiveLevel = 0U;
    uint8_t negativeLevel = 0U;
    int16_t summedError;

    *direction = 0;

    /* X1/X2/X3 side. The outermost active sensor wins. */
    if ((mask & 0x01U) != 0U)
    {
        positiveLevel = 3U;
    }
    else if ((mask & 0x02U) != 0U)
    {
        positiveLevel = 2U;
    }
    else if ((mask & 0x04U) != 0U)
    {
        positiveLevel = 1U;
    }

    /* X6/X7/X8 side. The outermost active sensor wins. */
    if ((mask & 0x80U) != 0U)
    {
        negativeLevel = 3U;
    }
    else if ((mask & 0x40U) != 0U)
    {
        negativeLevel = 2U;
    }
    else if ((mask & 0x20U) != 0U)
    {
        negativeLevel = 1U;
    }

    if ((positiveLevel == 0U) &&
        (negativeLevel == 0U))
    {
        return KEY2_SENSOR_ZONE_CENTER;
    }

    if (positiveLevel > negativeLevel)
    {
        *direction = 1;
    }
    else if (negativeLevel > positiveLevel)
    {
        *direction = -1;
    }
    else
    {
        /* Same outer level on both sides: use error only for direction. */
        summedError =
            Track_CalculateKey1Error(mask);

        if (summedError > 0)
        {
            *direction = 1;
        }
        else if (summedError < 0)
        {
            *direction = -1;
        }
        else
        {
            return KEY2_SENSOR_ZONE_CENTER;
        }
    }

    if ((positiveLevel >= 3U) ||
        (negativeLevel >= 3U))
    {
        return KEY2_SENSOR_ZONE_EXTREME;
    }

    if ((positiveLevel >= 2U) ||
        (negativeLevel >= 2U))
    {
        return KEY2_SENSOR_ZONE_MID;
    }

    return KEY2_SENSOR_ZONE_LIGHT;
}


/* =========================================================
 * KEY1 original PD + strong differential
 * ========================================================= */

static void Track_ApplyKey1PD(
    int16_t newError)
{
    int32_t derivative;
    int32_t proportionalTurn;
    int32_t derivativeTurn;
    int32_t turn;
    int32_t baseTarget;
    int32_t absErr;
    int32_t leftTarget;
    int32_t rightTarget;

    absErr =
        Track_Abs32(
            (int32_t)newError
        );

    if (absErr >= LARGE_ERROR_THRESHOLD)
    {
        Track_SetStrongCurve(
            (newError > 0) ? 1 : -1,
            EXTREME_OUTER_PERCENT,
            EXTREME_INNER_PERCENT
        );

        g_error = newError;
        g_lastError = newError;
        return;
    }

    if (absErr >= MID_CURVE_THRESHOLD)
    {
        Track_SetStrongCurve(
            (newError > 0) ? 1 : -1,
            MID_OUTER_PERCENT,
            MID_INNER_PERCENT
        );

        g_error = newError;
        g_lastError = newError;
        return;
    }

    if (absErr >= LIGHT_CURVE_THRESHOLD)
    {
        Track_SetStrongCurve(
            (newError > 0) ? 1 : -1,
            LIGHT_OUTER_PERCENT,
            LIGHT_INNER_PERCENT
        );

        g_error = newError;
        g_lastError = newError;
        return;
    }

    derivative =
        (int32_t)newError -
        (int32_t)g_lastError;

    proportionalTurn =
        ((int32_t)newError *
         (int32_t)g_baseTarget *
         LINE_KP_PERCENT) /
        100;

    derivativeTurn =
        (derivative *
         (int32_t)g_baseTarget *
         LINE_KD_PERCENT) /
        100;

    turn =
        proportionalTurn +
        derivativeTurn;

    if (absErr >= LARGE_ERROR_THRESHOLD)
    {
        baseTarget =
            Track_Percent(
                (int32_t)g_baseTarget,
                EXTREME_CURVE_BASE_PERCENT
            );
    }
    else if (absErr >= MID_CURVE_THRESHOLD)
    {
        baseTarget =
            Track_Percent(
                (int32_t)g_baseTarget,
                MID_CURVE_BASE_PERCENT
            );
    }
    else if (absErr >= LIGHT_CURVE_THRESHOLD)
    {
        baseTarget =
            Track_Percent(
                (int32_t)g_baseTarget,
                LIGHT_CURVE_BASE_PERCENT
            );
    }
    else
    {
        baseTarget =
            (int32_t)g_baseTarget;
    }

    leftTarget =
        baseTarget + turn;

    rightTarget =
        baseTarget - turn;

    Track_SetTargets(
        leftTarget,
        rightTarget
    );

    g_error = newError;
    g_lastError = newError;
}



/* =========================================================
 * KEY1 two-sensor / no-stop control
 * ========================================================= */

static uint8_t Track_Key1HasMidSensor(
    uint8_t mask)
{
    return
        (((mask & 0x02U) != 0U) ||   /* X2 */
         ((mask & 0x40U) != 0U))     /* X7 */
        ? 1U
        : 0U;
}


static uint8_t Track_Key1HasExtremeSensor(
    uint8_t mask)
{
    return
        (((mask & 0x01U) != 0U) ||   /* X1 */
         ((mask & 0x80U) != 0U))     /* X8 */
        ? 1U
        : 0U;
}


static void Track_ApplyKey1ByMask(
    uint8_t mask,
    int16_t newError)
{
    Key2SensorZone zone;
    int8_t direction;
    int32_t outerPercent;
    int32_t innerPercent;

    zone =
        Track_GetKey2SensorZone(
            mask,
            &direction
        );

    /*
     * X1/X8: emergency curve.
     */
    if (zone == KEY2_SENSOR_ZONE_EXTREME)
    {
        Track_ResetKey1CenterFilter();

        if (direction == 0)
        {
            Track_ResetKey1CurveState();
            SpeedControl_SetStraightBalance(1U);

            Track_SetTargets(
                (int32_t)g_baseTarget,
                (int32_t)g_baseTarget
            );

            g_error = 0;
            g_lastError = 0;
            return;
        }

        g_key1CurveDirection = direction;
        g_key1EntryFrames = KEY1_ENTRY_CONFIRM_FRAMES;
        g_key1LostSearchDirection = direction;

        Track_SetStrongCurve(
            direction,
            EXTREME_OUTER_PERCENT,
            EXTREME_INNER_PERCENT
        );

        g_error = (direction > 0) ? 7 : -7;
        g_lastError = g_error;
        return;
    }

    /*
     * X2/X7: main curve.
     */
    if (zone == KEY2_SENSOR_ZONE_MID)
    {
        Track_ResetKey1CenterFilter();

        if (direction == 0)
        {
            Track_ResetKey1CurveState();
            SpeedControl_SetStraightBalance(1U);

            Track_SetTargets(
                (int32_t)g_baseTarget,
                (int32_t)g_baseTarget
            );

            g_error = 0;
            g_lastError = 0;
            return;
        }

        g_key1CurveDirection = direction;
        g_key1EntryFrames = KEY1_ENTRY_CONFIRM_FRAMES;
        g_key1LostSearchDirection = direction;

        Track_SetStrongCurve(
            direction,
            KEY1_MID_OUTER_PERCENT,
            KEY1_MID_INNER_PERCENT
        );

        g_error = (direction > 0) ? 5 : -5;
        g_lastError = g_error;
        return;
    }

    /*
     * X3/X6: curve entry and continuation.
     */
    if (zone == KEY2_SENSOR_ZONE_LIGHT)
    {
        Track_ResetKey1CenterFilter();

        if (direction == 0)
        {
            Track_ResetKey1CurveState();
            SpeedControl_SetStraightBalance(1U);

            Track_SetTargets(
                (int32_t)g_baseTarget,
                (int32_t)g_baseTarget
            );

            g_error = 0;
            g_lastError = 0;
            return;
        }

        g_key1LostSearchDirection = direction;

        if (g_key1CurveDirection != direction)
        {
            g_key1CurveDirection = direction;
            g_key1EntryFrames = 1U;
        }
        else if (g_key1EntryFrames <
                 KEY1_ENTRY_CONFIRM_FRAMES)
        {
            g_key1EntryFrames++;
        }

        if (g_key1EntryFrames >=
            KEY1_ENTRY_CONFIRM_FRAMES)
        {
            outerPercent =
                KEY1_CENTER_PAIR_OUTER_PERCENT;

            innerPercent =
                KEY1_CENTER_PAIR_INNER_PERCENT;
        }
        else
        {
            outerPercent =
                KEY1_CENTER_RETURN_OUTER_PERCENT;

            innerPercent =
                KEY1_CENTER_RETURN_INNER_PERCENT;
        }

        Track_SetStrongCurve(
            direction,
            outerPercent,
            innerPercent
        );

        g_error = (direction > 0) ? 3 : -3;
        g_lastError = g_error;
        return;
    }

    /*
     * Only X4/X5 remains.
     * This is the only region where encoder speed-difference balance
     * is enabled.
     */
    Track_ResetKey1CurveState();
    SpeedControl_SetStraightBalance(1U);

    if (mask == 0x18U)               /* X4 + X5 */
    {
        Track_ResetKey1CenterFilter();

        Track_SetTargets(
            (int32_t)g_baseTarget,
            (int32_t)g_baseTarget
        );

        g_error = 0;
        g_lastError = 0;
        return;
    }

    /*
     * X4-only or X5-only.
     *
     * First accepted side responds immediately, preserving the current
     * straight-line ability. An opposite side must persist for two UART
     * frames; the first opposite frame commands base/base instead of
     * immediately reversing the steering correction.
     */
    {
        int8_t centerDirection;

        centerDirection =
            (newError > 0) ? 1 : -1;

        if (g_key1CenterDirection == 0)
        {
            g_key1CenterDirection = centerDirection;
            g_key1CenterPendingDirection = 0;
            g_key1CenterPendingFrames = 0U;
            g_lastError = newError;
        }
        else if (centerDirection ==
                 g_key1CenterDirection)
        {
            g_key1CenterPendingDirection = 0;
            g_key1CenterPendingFrames = 0U;
        }
        else
        {
            if (g_key1CenterPendingDirection !=
                centerDirection)
            {
                g_key1CenterPendingDirection =
                    centerDirection;

                g_key1CenterPendingFrames = 1U;
            }
            else if (g_key1CenterPendingFrames <
                     KEY1_CENTER_SWITCH_CONFIRM_FRAMES)
            {
                g_key1CenterPendingFrames++;
            }

            if (g_key1CenterPendingFrames <
                KEY1_CENTER_SWITCH_CONFIRM_FRAMES)
            {
                Track_SetTargets(
                    (int32_t)g_baseTarget,
                    (int32_t)g_baseTarget
                );

                g_error = 0;
                g_lastError = 0;
                return;
            }

            g_key1CenterDirection =
                centerDirection;

            g_key1CenterPendingDirection = 0;
            g_key1CenterPendingFrames = 0U;

            /*
             * Clear derivative kick when a real side change is accepted.
             */
            g_lastError = newError;
        }
    }

    Track_ApplyCenterBoost(
        newError
    );
}



/* =========================================================
 * KEY2: KEY1-based control with X3/X6 one-side acceleration
 * ========================================================= */

static void Track_ApplyKey2BySensor(
    uint8_t mask)
{
    Key2SensorZone zone;
    int8_t direction;
    int16_t newError;

    int32_t derivative;
    int32_t proportionalTurn;
    int32_t derivativeTurn;
    int32_t turn;
    int32_t leftTarget;
    int32_t rightTarget;

    zone =
        Track_GetKey2SensorZone(
            mask,
            &direction
        );

    newError =
        Track_CalculateKey1Error(mask);

    if (zone == KEY2_SENSOR_ZONE_EXTREME)
    {
        g_key2LightBoostActive = 0U;
        Track_ResetKey2CenterFilter();

        Track_SetStrongCurve(
            direction,
            KEY2_EXTREME_OUTER_PERCENT,
            KEY2_EXTREME_INNER_PERCENT
        );

        g_error = (direction > 0) ? 7 : -7;
        g_lastError = g_error;
        return;
    }

    if (zone == KEY2_SENSOR_ZONE_MID)
    {
        g_key2LightBoostActive = 0U;
        Track_ResetKey2CenterFilter();

        Track_SetStrongCurve(
            direction,
            KEY2_MID_OUTER_PERCENT,
            KEY2_MID_INNER_PERCENT
        );

        g_error = (direction > 0) ? 5 : -5;
        g_lastError = g_error;
        return;
    }

    if (zone == KEY2_SENSOR_ZONE_LIGHT)
    {
        Track_ResetKey2CenterFilter();

        /* X3/X6: accelerate only the required outer wheel. */
        Track_SetStrongCurve(
            direction,
            KEY2_LIGHT_OUTER_PERCENT,
            KEY2_LIGHT_INNER_PERCENT
        );

        g_key2LightBoostActive = 1U;
        g_error = (direction > 0) ? 3 : -3;
        g_lastError = g_error;
        return;
    }

    /*
     * Only the center region remains. When X3/X6 has just released,
     * issue one straight command and reset D to avoid a reverse kick.
     */
    if (g_key2LightBoostActive != 0U)
    {
        Track_SetTargets(
            (int32_t)g_baseTarget,
            (int32_t)g_baseTarget
        );

        g_key2LightBoostActive = 0U;
        Track_ResetKey2CenterFilter();
        g_error = newError;
        g_lastError = newError;
        return;
    }

    /*
     * X4/X5 center-zone anti-oscillation filter.
     * A one-frame reversal is ignored and commands straight travel.
     * Only a reversal present for two consecutive UART frames is accepted.
     * The derivative history is cleared when a new direction is accepted.
     */
    {
        int8_t newDirection;

        if (newError > 0)
        {
            newDirection = 1;
        }
        else if (newError < 0)
        {
            newDirection = -1;
        }
        else
        {
            newDirection = 0;
        }

        /* X4 and X5 are both active: drive straight, but remember side. */
        if (newDirection == 0)
        {
            g_key2PendingDirection = 0;
            g_key2PendingFrames = 0U;

            Track_SetTargets(
                (int32_t)g_baseTarget,
                (int32_t)g_baseTarget
            );

            g_error = 0;
            g_lastError = 0;
            return;
        }

        /* First center-side observation: accept it without a D kick. */
        if (g_key2CenterDirection == 0)
        {
            g_key2CenterDirection = newDirection;
            g_key2PendingDirection = 0;
            g_key2PendingFrames = 0U;
            g_lastError = newError;
        }
        /* Same accepted side: cancel any unfinished reversal request. */
        else if (newDirection == g_key2CenterDirection)
        {
            if (g_key2PendingFrames != 0U)
            {
                g_lastError = newError;
            }

            g_key2PendingDirection = 0;
            g_key2PendingFrames = 0U;
        }
        /* Opposite side: require consecutive confirmation frames. */
        else
        {
            if (g_key2PendingDirection != newDirection)
            {
                g_key2PendingDirection = newDirection;
                g_key2PendingFrames = 1U;
            }
            else if (g_key2PendingFrames <
                     KEY2_CENTER_SWITCH_CONFIRM_FRAMES)
            {
                g_key2PendingFrames++;
            }

            if (g_key2PendingFrames <
                KEY2_CENTER_SWITCH_CONFIRM_FRAMES)
            {
                Track_SetTargets(
                    (int32_t)g_baseTarget,
                    (int32_t)g_baseTarget
                );

                g_error = 0;
                g_lastError = 0;
                return;
            }

            g_key2CenterDirection = newDirection;
            g_key2PendingDirection = 0;
            g_key2PendingFrames = 0U;
            g_lastError = newError;
        }
    }

    derivative =
        (int32_t)newError -
        (int32_t)g_lastError;

    proportionalTurn =
        ((int32_t)newError *
         (int32_t)g_baseTarget *
         KEY2_LINE_KP_PERCENT) /
        100;

    derivativeTurn =
        (derivative *
         (int32_t)g_baseTarget *
         KEY2_LINE_KD_PERCENT) /
        100;

    turn =
        proportionalTurn +
        derivativeTurn;

    /*
     * Limit only the KEY2 X4/X5 center-region PD correction.
     * This prevents a one-frame transition from commanding 240/40.
     * X3/X6, X2/X7, X1/X8 and lost-line stages are unaffected.
     */
    turn =
        Track_Clamp32(
            turn,
            -Track_Percent(
                (int32_t)g_baseTarget,
                KEY2_CENTER_MAX_TURN_PERCENT
            ),
            Track_Percent(
                (int32_t)g_baseTarget,
                KEY2_CENTER_MAX_TURN_PERCENT
            )
        );

    leftTarget =
        (int32_t)g_baseTarget + turn;

    rightTarget =
        (int32_t)g_baseTarget - turn;

    Track_SetTargets(
        leftTarget,
        rightTarget
    );

    g_error = newError;
    g_lastError = newError;
}


/* =========================================================
 * Public API
 * ========================================================= */

void TrackControl_SetKey2Mode(
    uint8_t enable)
{
    SpeedControl_SetStraightBalance(0U);

    g_key2Mode =
        (enable != 0U) ? 1U : 0U;

    g_error = 0;
    g_lastError = 0;
    g_key2LightBoostActive = 0U;
    Track_ResetKey2CenterFilter();
    Track_ResetKey1CurveState();
    Track_ResetKey1CenterFilter();
    g_key1LostSearchDirection = 0;
}


void TrackControl_SetBaseTarget(
    uint16_t baseTarget)
{
    if (baseTarget > 1000U)
    {
        baseTarget = 1000U;
    }

    g_baseTarget = baseTarget;
}


void TrackControl_Init(void)
{
    SpeedControl_SetStraightBalance(0U);

    g_running = 0U;
    g_key2Mode = 0U;

    g_fault =
        TRACK_FAULT_NONE;

    g_error = 0;
    g_lastError = 0;
    g_key2LightBoostActive = 0U;
    Track_ResetKey2CenterFilter();
    Track_ResetKey1CurveState();
    Track_ResetKey1CenterFilter();
    g_key1LostSearchDirection = 0;

    g_leftTarget = 0;
    g_rightTarget = 0;

    g_blackMask = 0U;

    g_lastFrameCount =
        TrackUART_GetFrameCount();

    g_uartStaleCount = 0U;

    SpeedControl_Stop();
    Motor_Stop();
}


void TrackControl_Start(void)
{
    SpeedControl_SetStraightBalance(0U);

    if (g_baseTarget == 0U)
    {
        Track_SetFault(
            TRACK_FAULT_ENCODER
        );

        return;
    }

    g_running = 1U;

    g_fault =
        TRACK_FAULT_NONE;

    g_error = 0;
    g_lastError = 0;
    g_key2LightBoostActive = 0U;
    Track_ResetKey2CenterFilter();
    Track_ResetKey1CurveState();
    Track_ResetKey1CenterFilter();
    g_key1LostSearchDirection = 0;

    g_blackMask =
        TrackUART_GetDigitalMask();

    g_lastFrameCount =
        TrackUART_GetFrameCount();

    g_uartStaleCount = 0U;

    Encoder_Reset();

    g_leftTarget = 0;
    g_rightTarget = 0;

    SpeedControl_SetStraightBalance(
        (g_key2Mode == 0U) ? 1U : 0U
    );

    Track_SetTargets(
        (int32_t)g_baseTarget,
        (int32_t)g_baseTarget
    );
}


void TrackControl_Update(void)
{
    uint32_t currentFrameCount;
    int16_t newError;

    if (g_running == 0U)
    {
        return;
    }

    if (SpeedControl_HasFault() != 0U)
    {
        Track_SetFault(
            TRACK_FAULT_ENCODER
        );

        return;
    }

    currentFrameCount =
        TrackUART_GetFrameCount();

    if (currentFrameCount ==
        g_lastFrameCount)
    {
        if (g_uartStaleCount <
            UART_STALE_LIMIT)
        {
            g_uartStaleCount++;
        }

        if (g_uartStaleCount >=
            UART_STALE_LIMIT)
        {
            Track_SetFault(
                TRACK_FAULT_UART
            );
        }

        return;
    }

    g_lastFrameCount =
        currentFrameCount;

    g_uartStaleCount = 0U;

    g_blackMask =
        TrackUART_GetDigitalMask();

    /*
     * Preserve the source file's X3-X6 behavior in KEY2 mode.
     * KEY1 now uses its own mask-based controller below.
     */
    if ((g_key2Mode != 0U) &&
        (Track_IsCenterRegion(g_blackMask) != 0U))
    {
        newError =
            Track_CalculateKey1Error(
                g_blackMask
            );

        Track_ApplyCenterBoost(
            newError
        );

        return;
    }

    if (g_key2Mode != 0U)
    {
        /* KEY2 full-black behavior is copied from KEY1. */
        if (g_blackMask == 0xFFU)
        {
            g_key2LightBoostActive = 0U;
            Track_ResetKey2CenterFilter();

            Track_SetTargets(
                (int32_t)g_baseTarget,
                (int32_t)g_baseTarget
            );

            g_error = 0;
            g_lastError = 0;
            return;
        }

        /* KEY2 lost-line behavior is copied from KEY1. */
        if (g_blackMask == 0x00U)
        {
            g_key2LightBoostActive = 0U;
            Track_ResetKey2CenterFilter();

            if (g_lastError > 0)
            {
                Track_SetStrongCurve(
                    1,
                    KEY2_LOST_OUTER_PERCENT,
                    KEY2_LOST_INNER_PERCENT
                );
            }
            else if (g_lastError < 0)
            {
                Track_SetStrongCurve(
                    -1,
                    KEY2_LOST_OUTER_PERCENT,
                    KEY2_LOST_INNER_PERCENT
                );
            }
            else
            {
                int32_t noLineTarget;

                noLineTarget =
                    Track_Percent(
                        (int32_t)g_baseTarget,
                        NO_LINE_SPEED_PERCENT
                    );

                Track_SetTargets(
                    noLineTarget,
                    noLineTarget
                );
            }

            return;
        }

        /* KEY2 stage is selected by the actual active sensor bits. */
        Track_ApplyKey2BySensor(
            g_blackMask
        );

        return;
    }

    /* KEY1 behavior remains unchanged. */
    if (g_blackMask == 0xFFU)
    {
        Track_ResetKey1CurveState();
        Track_ResetKey1CenterFilter();
        SpeedControl_SetStraightBalance(1U);

        Track_SetTargets(
            (int32_t)g_baseTarget,
            (int32_t)g_baseTarget
        );

        g_error = 0;
        g_lastError = 0;
        return;
    }

    if (g_blackMask == 0x00U)
    {
        int8_t searchDirection;

        Track_ResetKey1CurveState();
        Track_ResetKey1CenterFilter();
        SpeedControl_SetStraightBalance(0U);

        /*
         * Immediate pivot search: 300/0.
         * Use only the last reliable X3-X8 curve direction, so X4/X5
         * straight noise cannot reverse the lost-line search.
         */
        searchDirection =
            g_key1LostSearchDirection;

        if (searchDirection == 0)
        {
            if (g_lastError > 0)
            {
                searchDirection = 1;
            }
            else if (g_lastError < 0)
            {
                searchDirection = -1;
            }
        }

        if (searchDirection != 0)
        {
            Track_SetStrongCurve(
                searchDirection,
                KEY1_LOST_OUTER_PERCENT,
                KEY1_LOST_INNER_PERCENT
            );

            g_error =
                (searchDirection > 0) ? 7 : -7;

            g_lastError = g_error;
        }
        else
        {
            int32_t noLineTarget;

            noLineTarget =
                Track_Percent(
                    (int32_t)g_baseTarget,
                    NO_LINE_SPEED_PERCENT
                );

            Track_SetTargets(
                noLineTarget,
                noLineTarget
            );
        }

        return;
    }

    newError =
        Track_CalculateKey1Error(
            g_blackMask
        );

    Track_ApplyKey1ByMask(
        g_blackMask,
        newError
    );
}


void TrackControl_ForceStraight(void)
{
    if ((g_running == 0U) ||
        (g_key2Mode != 0U))
    {
        return;
    }

    g_error = 0;
    g_lastError = 0;

    Track_ResetKey1CurveState();
    Track_ResetKey1CenterFilter();

    /* A completed 180-degree turn must not influence a later loss. */
    g_key1LostSearchDirection = 0;

    SpeedControl_SetStraightBalance(1U);

    Track_SetTargets(
        (int32_t)g_baseTarget,
        (int32_t)g_baseTarget
    );
}


/*
 * Retained only for compatibility with older main files.
 * KEY2 uses no gyro and no 10 ms pulse state machine.
 */
void TrackControl_Service10ms(
    float yawDegrees,
    uint8_t gyroValid)
{
    (void)yawDegrees;
    (void)gyroValid;
}


void TrackControl_Stop(void)
{
    SpeedControl_SetStraightBalance(0U);

    g_running = 0U;

    g_error = 0;
    g_lastError = 0;
    g_key2LightBoostActive = 0U;
    Track_ResetKey2CenterFilter();
    Track_ResetKey1CurveState();
    Track_ResetKey1CenterFilter();
    g_key1LostSearchDirection = 0;

    g_leftTarget = 0;
    g_rightTarget = 0;

    SpeedControl_Stop();
    Motor_Stop();
}


void TrackControl_Clear(void)
{
    TrackControl_Stop();

    g_key2Mode = 0U;

    g_fault =
        TRACK_FAULT_NONE;

    g_blackMask = 0U;
    g_uartStaleCount = 0U;

    Encoder_Reset();
}


uint8_t TrackControl_IsRunning(void)
{
    return g_running;
}


TrackControlFault TrackControl_GetFault(void)
{
    return g_fault;
}


int16_t TrackControl_GetError(void)
{
    return g_error;
}


uint8_t TrackControl_GetBlackMask(void)
{
    return g_blackMask;
}


int16_t TrackControl_GetLeftTarget(void)
{
    return g_leftTarget;
}


int16_t TrackControl_GetRightTarget(void)
{
    return g_rightTarget;
}


uint16_t TrackControl_GetBaseTarget(void)
{
    return g_baseTarget;
}


uint8_t TrackControl_IsComplete(void)
{
    return 0U;
}


uint8_t TrackControl_GetCornerCount(void)
{
    return 0U;
}


uint8_t TrackControl_IsGyroLocked(void)
{
    return 0U;
}


float TrackControl_GetYawError(void)
{
    return 0.0f;
}