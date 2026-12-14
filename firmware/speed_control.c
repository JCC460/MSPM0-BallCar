#include "speed_control.h"

#include "ti_msp_dl_config.h"

#include "motor.h"
#include "encoder.h"


/*
 * MG513X initial PI parameters.
 *
 * Open-loop test command was 300 / 300.
 * Ground test showed the left wheel faster than the right,
 * so both wheels are controlled independently toward the
 * same encoder-speed target.
 */
#define SPEED_DEFAULT_BASE_PWM          (300U)
#define SPEED_MIN_PWM                   (180U)
#define SPEED_DEFAULT_MAX_PWM           (520U)
#define SPEED_HARD_MAX_PWM              (1000U)

/*
 * PI:
 *
 * output = BASE + KP * error + integral / INTEGRAL_DIV
 */
#define SPEED_KP                        (3)
#define SPEED_INTEGRAL_DIV              (8)
#define SPEED_INTEGRAL_LIMIT            (240)

/*
 * Straight-line encoder cross-coupling.
 *
 * Independent PI makes each wheel follow its own target.
 * This extra loop controls the difference:
 *
 * target difference - measured difference
 *
 * It is enabled only by KEY1 X4/X5 straight tracking.
 * Curve commands and 300/0 lost-line pivot disable it.
 */
#define SPEED_BALANCE_KP                (2)
#define SPEED_BALANCE_LIMIT_PWM         (40)
#define SPEED_BALANCE_FILTER_DIV        (4)

/*
 * Speed timer interrupt period is 10 ms.
 * Run the PI update every 5 interrupts = 50 ms.
 */
#define SPEED_TIMER_DIVIDER             (5U)

/*
 * 10 control updates x 50 ms = 500 ms without pulses.
 */
#define ENCODER_ZERO_LIMIT_UPDATES      (10U)

/* First-start open-loop calibration also ramps up instead of stepping. */
#define SPEED_CALIBRATION_RAMP_MS       (300U)
#define SPEED_CALIBRATION_STEP_MS       (10U)


static volatile int16_t g_leftTarget  = 0;
static volatile int16_t g_rightTarget = 0;

static volatile uint16_t g_leftMeasured  = 0U;
static volatile uint16_t g_rightMeasured = 0U;

static volatile int16_t g_leftCommand  = 0;
static volatile int16_t g_rightCommand = 0;

static volatile uint8_t g_controlEnabled = 0U;
static volatile uint8_t g_encoderFault   = 0U;

static volatile uint8_t g_straightBalanceEnabled = 0U;
static volatile int16_t g_balanceCorrection = 0;

static volatile uint8_t g_timerDivider = 0U;


/*
 * Current PI output profile.
 *
 * KEY1:
 * base PWM = 300
 * max PWM  = 520
 *
 * KEY2:
 * base PWM = 500
 * max PWM  = 1000
 */
static volatile uint16_t g_speedBasePwm =
    SPEED_DEFAULT_BASE_PWM;

static volatile uint16_t g_speedMaxPwm =
    SPEED_DEFAULT_MAX_PWM;

/*
 * Final PWM command scale.
 * 100% keeps the original behaviour. KEY3 ramps this from a lower
 * value to 100% during the first second so the carried ball is not
 * thrown by the initial step in motor torque.
 */
static volatile uint16_t g_outputScalePercent = 100U;


static int32_t g_leftIntegral  = 0;
static int32_t g_rightIntegral = 0;

/*
 * Filtered difference error multiplied by SPEED_BALANCE_FILTER_DIV.
 */
static int32_t g_balanceErrorScaled = 0;

static int32_t g_lastLeftCount  = 0;
static int32_t g_lastRightCount = 0;

static uint8_t g_leftZeroUpdates  = 0U;
static uint8_t g_rightZeroUpdates = 0U;


/* =========================================================
 * Helper functions
 * ========================================================= */

static uint32_t Speed_Abs32(
    int32_t value)
{
    if (value < 0)
    {
        return (uint32_t)(-value);
    }

    return (uint32_t)value;
}


static int32_t Speed_Clamp32(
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


static uint8_t Speed_DirectionChanged(
    int16_t oldTarget,
    int16_t newTarget)
{
    if ((oldTarget > 0) &&
        (newTarget < 0))
    {
        return 1U;
    }

    if ((oldTarget < 0) &&
        (newTarget > 0))
    {
        return 1U;
    }

    return 0U;
}


static int32_t Speed_CommandMagnitude(
    int16_t command)
{
    if (command < 0)
    {
        return -(int32_t)command;
    }

    return (int32_t)command;
}


static int16_t Speed_ApplyTargetDirection(
    int32_t magnitude,
    int16_t target)
{
    magnitude =
        Speed_Clamp32(
            magnitude,
            (int32_t)SPEED_MIN_PWM,
            (int32_t)g_speedMaxPwm
        );

    if (target < 0)
    {
        return (int16_t)(-magnitude);
    }

    return (int16_t)magnitude;
}


static int16_t Speed_ScaleOutputCommand(
    int16_t command)
{
    int32_t scaled;

    scaled =
        ((int32_t)command *
         (int32_t)g_outputScalePercent) /
        100;

    if (scaled > (int32_t)SPEED_HARD_MAX_PWM)
    {
        scaled = (int32_t)SPEED_HARD_MAX_PWM;
    }
    else if (scaled < -(int32_t)SPEED_HARD_MAX_PWM)
    {
        scaled = -(int32_t)SPEED_HARD_MAX_PWM;
    }

    return (int16_t)scaled;
}


static void Speed_ResetBalanceState(void)
{
    g_balanceErrorScaled = 0;
    g_balanceCorrection = 0;
}


static void Speed_ApplyStraightBalance(
    int16_t *leftCommand,
    int16_t *rightCommand)
{
    int32_t leftTargetMagnitude;
    int32_t rightTargetMagnitude;
    int32_t targetDifference;
    int32_t measuredDifference;
    int32_t rawDifferenceError;
    int32_t filteredDifferenceError;
    int32_t correction;
    int32_t leftMagnitude;
    int32_t rightMagnitude;

    if ((leftCommand == 0) ||
        (rightCommand == 0))
    {
        return;
    }

    if (g_straightBalanceEnabled == 0U)
    {
        Speed_ResetBalanceState();
        return;
    }

    /*
     * Balance is valid only when both wheels are moving in the same
     * direction. It is deliberately bypassed for 300/0 pivot search.
     */
    if ((g_leftTarget == 0) ||
        (g_rightTarget == 0) ||
        (((g_leftTarget > 0) && (g_rightTarget < 0)) ||
         ((g_leftTarget < 0) && (g_rightTarget > 0))))
    {
        Speed_ResetBalanceState();
        return;
    }

    leftTargetMagnitude =
        (g_leftTarget < 0)
            ? -(int32_t)g_leftTarget
            : (int32_t)g_leftTarget;

    rightTargetMagnitude =
        (g_rightTarget < 0)
            ? -(int32_t)g_rightTarget
            : (int32_t)g_rightTarget;

    targetDifference =
        leftTargetMagnitude -
        rightTargetMagnitude;

    measuredDifference =
        (int32_t)g_leftMeasured -
        (int32_t)g_rightMeasured;

    rawDifferenceError =
        targetDifference -
        measuredDifference;

    /*
     * First-order low-pass filter:
     * filtered = 3/4 old + 1/4 new.
     *
     * Scaled storage avoids losing small one-pulse errors.
     */
    g_balanceErrorScaled =
        (((SPEED_BALANCE_FILTER_DIV - 1) *
          g_balanceErrorScaled) +
         (SPEED_BALANCE_FILTER_DIV *
          rawDifferenceError)) /
        SPEED_BALANCE_FILTER_DIV;

    filteredDifferenceError =
        g_balanceErrorScaled /
        SPEED_BALANCE_FILTER_DIV;

    correction =
        filteredDifferenceError *
        SPEED_BALANCE_KP;

    correction =
        Speed_Clamp32(
            correction,
            -SPEED_BALANCE_LIMIT_PWM,
            SPEED_BALANCE_LIMIT_PWM
        );

    g_balanceCorrection =
        (int16_t)correction;

    /*
     * Cross-coupled correction preserves average drive:
     * one side is reduced while the other side is increased.
     */
    leftMagnitude =
        Speed_CommandMagnitude(
            *leftCommand
        ) +
        correction;

    rightMagnitude =
        Speed_CommandMagnitude(
            *rightCommand
        ) -
        correction;

    *leftCommand =
        Speed_ApplyTargetDirection(
            leftMagnitude,
            g_leftTarget
        );

    *rightCommand =
        Speed_ApplyTargetDirection(
            rightMagnitude,
            g_rightTarget
        );
}


static void Speed_DelayMs(
    uint32_t milliseconds)
{
    while (milliseconds > 0U)
    {
        delay_cycles(
            CPUCLK_FREQ / 1000U
        );

        milliseconds--;
    }
}


/* =========================================================
 * PI calculation
 * ========================================================= */

static int16_t Speed_CalculateCommand(
    int16_t signedTarget,
    uint16_t measured,
    int32_t *integral)
{
    int32_t targetMagnitude;
    int32_t direction;
    int32_t error;
    int32_t output;

    if (signedTarget == 0)
    {
        *integral = 0;

        return 0;
    }

    if (signedTarget > 0)
    {
        direction = 1;

        targetMagnitude =
            signedTarget;
    }
    else
    {
        direction = -1;

        targetMagnitude =
            -(int32_t)signedTarget;
    }

    error =
        targetMagnitude -
        (int32_t)measured;

    *integral +=
        error;

    *integral =
        Speed_Clamp32(
            *integral,
            -SPEED_INTEGRAL_LIMIT,
            SPEED_INTEGRAL_LIMIT
        );

    /*
     * KEY1 and KEY2 use different base/max PWM profiles.
     */
    output =
        (int32_t)g_speedBasePwm +
        (SPEED_KP * error) +
        (*integral /
         SPEED_INTEGRAL_DIV);

    output =
        Speed_Clamp32(
            output,
            (int32_t)SPEED_MIN_PWM,
            (int32_t)g_speedMaxPwm
        );

    return (int16_t)(
        direction * output
    );
}


/* =========================================================
 * 50 ms speed-control update
 * ========================================================= */

static void SpeedControl_Update50ms(void)
{
    int32_t currentLeftCount;
    int32_t currentRightCount;

    int32_t leftDelta;
    int32_t rightDelta;

    currentLeftCount =
        Encoder_GetLeftCount();

    currentRightCount =
        Encoder_GetRightCount();

    leftDelta =
        currentLeftCount -
        g_lastLeftCount;

    rightDelta =
        currentRightCount -
        g_lastRightCount;

    g_lastLeftCount =
        currentLeftCount;

    g_lastRightCount =
        currentRightCount;

    g_leftMeasured =
        (uint16_t)Speed_Abs32(
            leftDelta
        );

    g_rightMeasured =
        (uint16_t)Speed_Abs32(
            rightDelta
        );

    if (g_controlEnabled == 0U)
    {
        return;
    }

    /*
     * Left encoder-loss protection.
     */
    if (g_leftTarget != 0)
    {
        if (g_leftMeasured == 0U)
        {
            if (g_leftZeroUpdates <
                ENCODER_ZERO_LIMIT_UPDATES)
            {
                g_leftZeroUpdates++;
            }
        }
        else
        {
            g_leftZeroUpdates = 0U;
        }
    }
    else
    {
        g_leftZeroUpdates = 0U;
    }

    /*
     * Right encoder-loss protection.
     */
    if (g_rightTarget != 0)
    {
        if (g_rightMeasured == 0U)
        {
            if (g_rightZeroUpdates <
                ENCODER_ZERO_LIMIT_UPDATES)
            {
                g_rightZeroUpdates++;
            }
        }
        else
        {
            g_rightZeroUpdates = 0U;
        }
    }
    else
    {
        g_rightZeroUpdates = 0U;
    }

    if ((g_leftZeroUpdates >=
         ENCODER_ZERO_LIMIT_UPDATES) ||
        (g_rightZeroUpdates >=
         ENCODER_ZERO_LIMIT_UPDATES))
    {
        g_encoderFault = 1U;

        g_controlEnabled = 0U;

        g_leftTarget = 0;
        g_rightTarget = 0;

        g_leftCommand = 0;
        g_rightCommand = 0;

        Motor_Stop();

        return;
    }

    g_leftCommand =
        Speed_CalculateCommand(
            g_leftTarget,
            g_leftMeasured,
            &g_leftIntegral
        );

    g_rightCommand =
        Speed_CalculateCommand(
            g_rightTarget,
            g_rightMeasured,
            &g_rightIntegral
        );

    Speed_ApplyStraightBalance(
        (int16_t *)&g_leftCommand,
        (int16_t *)&g_rightCommand
    );

    g_leftCommand =
        Speed_ScaleOutputCommand(
            g_leftCommand
        );

    g_rightCommand =
        Speed_ScaleOutputCommand(
            g_rightCommand
        );

    Motor_SetSpeed(
        g_leftCommand,
        g_rightCommand
    );
}


/* =========================================================
 * Public API
 * ========================================================= */

void SpeedControl_Init(void)
{
    /*
     * Power-on default:
     * restore original KEY1 PWM profile.
     */
    g_speedBasePwm =
        SPEED_DEFAULT_BASE_PWM;

    g_speedMaxPwm =
        SPEED_DEFAULT_MAX_PWM;

    g_outputScalePercent = 100U;

    g_leftTarget = 0;
    g_rightTarget = 0;

    g_leftMeasured = 0U;
    g_rightMeasured = 0U;

    g_leftCommand = 0;
    g_rightCommand = 0;

    g_controlEnabled = 0U;
    g_encoderFault = 0U;

    g_straightBalanceEnabled = 0U;
    Speed_ResetBalanceState();

    g_timerDivider = 0U;

    g_leftIntegral = 0;
    g_rightIntegral = 0;

    g_leftZeroUpdates = 0U;
    g_rightZeroUpdates = 0U;

    g_lastLeftCount =
        Encoder_GetLeftCount();

    g_lastRightCount =
        Encoder_GetRightCount();

    DL_TimerA_clearInterruptStatus(
        Speed_Timer_INST,
        DL_TIMERA_INTERRUPT_ZERO_EVENT
    );

    NVIC_ClearPendingIRQ(
        Speed_Timer_INST_INT_IRQN
    );

    NVIC_EnableIRQ(
        Speed_Timer_INST_INT_IRQN
    );

    DL_TimerA_startCounter(
        Speed_Timer_INST
    );
}


/*
 * Change the PI output PWM profile.
 *
 * KEY1:
 * SpeedControl_SetPwmProfile(300, 520);
 *
 * KEY2:
 * SpeedControl_SetPwmProfile(500, 1000);
 *
 * Call this function while the car is stopped.
 */
void SpeedControl_SetPwmProfile(
    uint16_t basePwm,
    uint16_t maxPwm)
{
    if (maxPwm <
        SPEED_MIN_PWM)
    {
        maxPwm =
            SPEED_MIN_PWM;
    }

    if (maxPwm >
        SPEED_HARD_MAX_PWM)
    {
        maxPwm =
            SPEED_HARD_MAX_PWM;
    }

    if (basePwm <
        SPEED_MIN_PWM)
    {
        basePwm =
            SPEED_MIN_PWM;
    }

    if (basePwm >
        maxPwm)
    {
        basePwm =
            maxPwm;
    }

    g_speedBasePwm =
        basePwm;

    g_speedMaxPwm =
        maxPwm;

    /*
     * Clear the previous mode's PI history.
     */
    g_leftIntegral = 0;
    g_rightIntegral = 0;

    Speed_ResetBalanceState();

    g_leftZeroUpdates = 0U;
    g_rightZeroUpdates = 0U;

    g_timerDivider = 0U;
}


void SpeedControl_SetTarget(
    int16_t leftTarget,
    int16_t rightTarget)
{
    uint8_t resetController = 0U;

    if ((leftTarget == 0) &&
        (rightTarget == 0))
    {
        SpeedControl_Stop();

        return;
    }

    /*
     * Reset PI only when starting from stopped state
     * or reversing a wheel.
     */
    if (g_controlEnabled == 0U)
    {
        resetController = 1U;
    }

    if (Speed_DirectionChanged(
            g_leftTarget,
            leftTarget
        ) != 0U)
    {
        resetController = 1U;
    }

    if (Speed_DirectionChanged(
            g_rightTarget,
            rightTarget
        ) != 0U)
    {
        resetController = 1U;
    }

    g_leftTarget =
        leftTarget;

    g_rightTarget =
        rightTarget;

    if (resetController != 0U)
    {
        g_leftIntegral = 0;
        g_rightIntegral = 0;

        g_leftZeroUpdates = 0U;
        g_rightZeroUpdates = 0U;

        g_lastLeftCount =
            Encoder_GetLeftCount();

        g_lastRightCount =
            Encoder_GetRightCount();

        g_timerDivider = 0U;
    }

    g_controlEnabled = 1U;
}


void SpeedControl_SetOutputScalePercent(
    uint16_t percent)
{
    if (percent > 100U)
    {
        percent = 100U;
    }

    g_outputScalePercent = percent;
}


uint16_t SpeedControl_GetOutputScalePercent(void)
{
    return g_outputScalePercent;
}


void SpeedControl_SetStraightBalance(
    uint8_t enable)
{
    uint8_t newState;

    newState =
        (enable != 0U) ? 1U : 0U;

    if (newState ==
        g_straightBalanceEnabled)
    {
        return;
    }

    g_straightBalanceEnabled =
        newState;

    Speed_ResetBalanceState();
}


uint8_t SpeedControl_IsStraightBalanceEnabled(void)
{
    return g_straightBalanceEnabled;
}


int16_t SpeedControl_GetBalanceCorrection(void)
{
    return g_balanceCorrection;
}


void SpeedControl_Stop(void)
{
    g_controlEnabled = 0U;

    g_leftTarget = 0;
    g_rightTarget = 0;

    g_leftCommand = 0;
    g_rightCommand = 0;

    g_leftIntegral = 0;
    g_rightIntegral = 0;

    Speed_ResetBalanceState();

    g_leftZeroUpdates = 0U;
    g_rightZeroUpdates = 0U;

    g_timerDivider = 0U;

    Motor_Stop();
}


/* =========================================================
 * Encoder calibration
 * ========================================================= */

uint16_t SpeedControl_CalibrateTarget(
    uint16_t pwm,
    uint32_t calibrationMs)
{
    int32_t leftCount;
    int32_t rightCount;

    uint32_t leftMagnitude;
    uint32_t rightMagnitude;
    uint32_t commonMagnitude;

    uint32_t intervalCount;
    uint32_t target;
    uint32_t rampMs;
    uint32_t measureMs;
    uint32_t rampElapsedMs;
    uint32_t rampCommand;

    if (pwm > 1000U)
    {
        pwm = 1000U;
    }

    if (calibrationMs < 500U)
    {
        calibrationMs = 500U;
    }

    SpeedControl_Stop();

    g_encoderFault = 0U;

    Encoder_Reset();

    Speed_DelayMs(100U);

    /*
     * Open-loop calibration with a short PWM ramp. The ramp is part of
     * the original calibration time, so first startup is gentler without
     * adding a long extra delay. Encoder measurement starts only after
     * the ramp reaches the requested calibration PWM.
     */
    rampMs = SPEED_CALIBRATION_RAMP_MS;

    if (rampMs > (calibrationMs / 2U))
    {
        rampMs = calibrationMs / 2U;
    }

    measureMs = calibrationMs - rampMs;

    rampElapsedMs = 0U;

    while (rampElapsedMs < rampMs)
    {
        rampElapsedMs +=
            SPEED_CALIBRATION_STEP_MS;

        if (rampElapsedMs > rampMs)
        {
            rampElapsedMs = rampMs;
        }

        rampCommand =
            ((uint32_t)pwm *
             rampElapsedMs) /
            rampMs;

        Motor_SetSpeed(
            (int16_t)rampCommand,
            (int16_t)rampCommand
        );

        Speed_DelayMs(
            SPEED_CALIBRATION_STEP_MS
        );
    }

    Encoder_Reset();

    Motor_SetSpeed(
        (int16_t)pwm,
        (int16_t)pwm
    );

    Speed_DelayMs(
        measureMs
    );

    Motor_Stop();

    leftCount =
        Encoder_GetLeftCount();

    rightCount =
        Encoder_GetRightCount();

    leftMagnitude =
        Speed_Abs32(
            leftCount
        );

    rightMagnitude =
        Speed_Abs32(
            rightCount
        );

    /*
     * Target unit:
     * pulses per 50 ms.
     */
    intervalCount =
        measureMs / 50U;

    if (intervalCount == 0U)
    {
        intervalCount = 1U;
    }

    /*
     * Use the slower wheel as the common target.
     */
    if (leftMagnitude <
        rightMagnitude)
    {
        commonMagnitude =
            leftMagnitude;
    }
    else
    {
        commonMagnitude =
            rightMagnitude;
    }

    /*
     * Reject missing or extremely weak encoder data.
     */
    if (commonMagnitude <
        intervalCount)
    {
        g_encoderFault = 1U;

        return 0U;
    }

    target =
        (commonMagnitude +
         (intervalCount / 2U)) /
        intervalCount;

    if (target < 1U)
    {
        target = 1U;
    }

    if (target > 1000U)
    {
        target = 1000U;
    }

    g_lastLeftCount =
        Encoder_GetLeftCount();

    g_lastRightCount =
        Encoder_GetRightCount();

    return (uint16_t)target;
}


/* =========================================================
 * Status interfaces
 * ========================================================= */

uint8_t SpeedControl_HasFault(void)
{
    return g_encoderFault;
}


uint8_t SpeedControl_IsRunning(void)
{
    return g_controlEnabled;
}


uint16_t SpeedControl_GetLeftMeasured(void)
{
    return g_leftMeasured;
}


uint16_t SpeedControl_GetRightMeasured(void)
{
    return g_rightMeasured;
}


int16_t SpeedControl_GetLeftTarget(void)
{
    return g_leftTarget;
}


int16_t SpeedControl_GetRightTarget(void)
{
    return g_rightTarget;
}


int16_t SpeedControl_GetLeftCommand(void)
{
    return g_leftCommand;
}


int16_t SpeedControl_GetRightCommand(void)
{
    return g_rightCommand;
}


/* =========================================================
 * Speed timer interrupt
 * ========================================================= */

/*
 * Speed_Timer_INST_IRQHandler expands to the
 * configured TIMA1 interrupt handler.
 */
void Speed_Timer_INST_IRQHandler(void)
{
    switch (
        DL_TimerA_getPendingInterrupt(
            Speed_Timer_INST
        )
    )
    {
        case DL_TIMERA_IIDX_ZERO:
        {
            g_timerDivider++;

            if (g_timerDivider >=
                SPEED_TIMER_DIVIDER)
            {
                g_timerDivider = 0U;

                SpeedControl_Update50ms();
            }

            break;
        }

        default:
        {
            break;
        }
    }
}