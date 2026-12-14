#include "gyro_turn.h"

#include "ti_msp_dl_config.h"

#include "board.h"
#include "motor.h"
#include "icm42688.h"

#include "FusionAhrs.h"

#include <stdint.h>
#include <stdbool.h>


/* =========================================================
 * Initialization
 * ========================================================= */

#define GYRO_CAL_SAMPLES                  (100U)
#define GYRO_CAL_MAX_ATTEMPTS             (2000U)
#define GYRO_STARTUP_DISCARD_STEPS        (20U)
#define FUSION_WARMUP_STEPS               (300U)
#define ICM_INIT_RETRY_COUNT              (3U)


/* =========================================================
 * Stable 90-degree turn baseline
 * ========================================================= */

#define TURN_TARGET_DEG                   (90.0f)

#define TURN_MAX_COMMAND                  (240)
#define TURN_MIN_COMMAND                  (120)

#define TURN_COMMAND_PER_DEG              (1.2f)
#define TURN_COMMAND_STEP                 (8)

#define TURN_TOLERANCE_DEG                (2.5f)
#define TURN_STABLE_FRAMES                (15U)

#define TURN_TIMEOUT_STEPS                (700U)
#define MAX_CONSECUTIVE_DROPS             (5U)


/* =========================================================
 * Real delta-time baseline
 *
 * MSPM0G3507 CPU clock in this project: 32 MHz.
 * SysTick is used only as a free-running counter;
 * its interrupt remains disabled.
 * ========================================================= */

#define TIMEBASE_RELOAD_VALUE             (0x00FFFFFFUL)
#define TIMEBASE_COUNTS_PER_SECOND        (32000000.0f)

#define TIMEBASE_MIN_DT_SECONDS           (0.001f)
#define TIMEBASE_MAX_DT_SECONDS           (0.050f)
#define TIMEBASE_FALLBACK_DT_SECONDS      (0.010f)


/* =========================================================
 * State
 * ========================================================= */

static FusionAhrs g_ahrs;

static FusionVector g_gyroBias =
    FUSION_VECTOR_ZERO;

static uint16_t g_goodCount = 0U;
static uint16_t g_dropCount = 0U;

static uint32_t g_lastSysTickValue = 0U;
static bool g_timebaseValid = false;

/* Latest valid, bias-corrected Z-axis rate in degrees/second. */
static float g_zRateDps = 0.0f;



/* =========================================================
 * Helpers
 * ========================================================= */

static float Gyro_AbsFloat(float value)
{
    if (value < 0.0f)
    {
        return -value;
    }

    return value;
}


static float Gyro_NormalizeAngle(float angle)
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


static int16_t Gyro_MoveCommandToward(
    int16_t current,
    int16_t target)
{
    if (current < target)
    {
        current += TURN_COMMAND_STEP;

        if (current > target)
        {
            current = target;
        }
    }
    else if (current > target)
    {
        current -= TURN_COMMAND_STEP;

        if (current < target)
        {
            current = target;
        }
    }

    return current;
}


/* =========================================================
 * Timebase
 * ========================================================= */

static void Gyro_TimebaseInit(void)
{
    SysTick->CTRL = 0U;
    SysTick->LOAD = TIMEBASE_RELOAD_VALUE;
    SysTick->VAL  = 0U;

    SysTick->CTRL =
        (1UL << 2) |
        (1UL << 0);

    g_lastSysTickValue =
        SysTick->VAL;

    g_timebaseValid = false;
}


static void Gyro_TimebaseReset(void)
{
    g_lastSysTickValue =
        SysTick->VAL;

    g_timebaseValid = false;
}


static float Gyro_GetDeltaSeconds(void)
{
    uint32_t now;
    uint32_t elapsedCounts;

    float deltaTime;

    now = SysTick->VAL;

    if (g_timebaseValid == false)
    {
        g_lastSysTickValue = now;
        g_timebaseValid = true;

        return
            TIMEBASE_FALLBACK_DT_SECONDS;
    }

    if (g_lastSysTickValue >= now)
    {
        elapsedCounts =
            g_lastSysTickValue -
            now;
    }
    else
    {
        elapsedCounts =
            g_lastSysTickValue +
            (TIMEBASE_RELOAD_VALUE + 1UL) -
            now;
    }

    g_lastSysTickValue = now;

    deltaTime =
        (float)elapsedCounts /
        TIMEBASE_COUNTS_PER_SECOND;

    if ((deltaTime <
         TIMEBASE_MIN_DT_SECONDS) ||
        (deltaTime >
         TIMEBASE_MAX_DT_SECONDS))
    {
        deltaTime =
            TIMEBASE_FALLBACK_DT_SECONDS;
    }

    return deltaTime;
}


/* =========================================================
 * ICM42688 frame validation
 * ========================================================= */

static bool Gyro_FrameValid(
    const ICM42688_Data *data)
{
    bool allZero;
    bool allFF;

    allZero =
        (data->raw_acc_x == 0) &&
        (data->raw_acc_y == 0) &&
        (data->raw_acc_z == 0) &&
        (data->raw_gyro_x == 0) &&
        (data->raw_gyro_y == 0) &&
        (data->raw_gyro_z == 0);

    allFF =
        (data->raw_acc_x == -1) &&
        (data->raw_acc_y == -1) &&
        (data->raw_acc_z == -1) &&
        (data->raw_gyro_x == -1) &&
        (data->raw_gyro_y == -1) &&
        (data->raw_gyro_z == -1);

    return
        (allZero == false) &&
        (allFF == false);
}


/* =========================================================
 * Calibration
 * ========================================================= */

static bool Gyro_Calibrate(void)
{
    ICM42688_Data data;

    int64_t sumX = 0;
    int64_t sumY = 0;
    int64_t sumZ = 0;

    uint16_t validSamples = 0U;
    uint16_t attempts = 0U;

    while ((validSamples <
            GYRO_CAL_SAMPLES) &&
           (attempts <
            GYRO_CAL_MAX_ATTEMPTS))
    {
        ICM42688_ReadData(&data);

        attempts++;

        if (Gyro_FrameValid(
                &data) != false)
        {
            sumX +=
                data.gyro_x_dps10;

            sumY +=
                data.gyro_y_dps10;

            sumZ +=
                data.gyro_z_dps10;

            validSamples++;
        }

        delay_ms(10);
    }

    if (validSamples <
        GYRO_CAL_SAMPLES)
    {
        return false;
    }

    g_gyroBias.axis.x =
        ((float)sumX /
         (float)validSamples) /
        10.0f;

    g_gyroBias.axis.y =
        ((float)sumY /
         (float)validSamples) /
        10.0f;

    g_gyroBias.axis.z =
        ((float)sumZ /
         (float)validSamples) /
        10.0f;

    return true;
}


/* =========================================================
 * Fusion update
 * ========================================================= */

static bool Gyro_UpdateOnce(
    bool countFrame)
{
    ICM42688_Data data;

    FusionVector accelerometer;
    FusionVector gyroscope;

    float deltaTime;

    deltaTime =
        Gyro_GetDeltaSeconds();

    ICM42688_ReadData(&data);

    if (Gyro_FrameValid(
            &data) == false)
    {
        if ((countFrame != false) &&
            (g_dropCount < 65535U))
        {
            g_dropCount++;
        }

        return false;
    }

    if ((countFrame != false) &&
        (g_goodCount < 65535U))
    {
        g_goodCount++;
    }

    accelerometer.axis.x =
        (float)data.accel_x_mg /
        1000.0f;

    accelerometer.axis.y =
        (float)data.accel_y_mg /
        1000.0f;

    accelerometer.axis.z =
        (float)data.accel_z_mg /
        1000.0f;

    gyroscope.axis.x =
        ((float)data.gyro_x_dps10 /
         10.0f) -
        g_gyroBias.axis.x;

    gyroscope.axis.y =
        ((float)data.gyro_y_dps10 /
         10.0f) -
        g_gyroBias.axis.y;

    gyroscope.axis.z =
        ((float)data.gyro_z_dps10 /
         10.0f) -
        g_gyroBias.axis.z;

    g_zRateDps =
        gyroscope.axis.z;

    FusionAhrsUpdateNoMagnetometer(
        &g_ahrs,
        gyroscope,
        accelerometer,
        deltaTime
    );

    return true;
}


static void Gyro_WaitWithFusion(
    uint16_t steps)
{
    uint16_t index;

    Gyro_TimebaseReset();

    for (index = 0U;
         index < steps;
         index++)
    {
        (void)Gyro_UpdateOnce(false);

        delay_ms(10);
    }
}


/* =========================================================
 * Public initialization and update
 * ========================================================= */

bool Gyro_Init(void)
{
    uint8_t retry;
    bool icmOk = false;


    g_goodCount = 0U;
    g_dropCount = 0U;

    g_gyroBias =
        FUSION_VECTOR_ZERO;

    g_zRateDps = 0.0f;

    Motor_Stop();

    Gyro_TimebaseInit();

    /*
     * Retry the software-SPI sensor initialization.
     */
    for (retry = 0U;
         retry < ICM_INIT_RETRY_COUNT;
         retry++)
    {
        if (ICM42688_Init() != false)
        {
            icmOk = true;
            break;
        }

        delay_ms(100);
    }

    if (icmOk == false)
    {

        return false;
    }

    /*
     * Discard initial frames after power-mode/register setup.
     */
    for (retry = 0U;
         retry < GYRO_STARTUP_DISCARD_STEPS;
         retry++)
    {
        ICM42688_Data discardData;

        ICM42688_ReadData(
            &discardData
        );

        delay_ms(10);
    }

    /*
     * Keep the car completely still during this stage.
     */
    if (Gyro_Calibrate() == false)
    {

        return false;
    }

    FusionAhrsInitialise(
        &g_ahrs
    );

    Gyro_WaitWithFusion(
        FUSION_WARMUP_STEPS
    );

    FusionAhrsSetHeading(
        &g_ahrs,
        0.0f
    );

    Gyro_TimebaseReset();

    g_goodCount = 0U;
    g_dropCount = 0U;


    return true;
}


void Gyro_Update(void)
{
    (void)Gyro_UpdateOnce(true);
}


float Gyro_GetYaw(void)
{
    FusionEuler euler;

    euler =
        FusionQuaternionToEuler(
            FusionAhrsGetQuaternion(
                &g_ahrs
            )
        );

    return euler.angle.yaw;
}


float Gyro_GetZRateDps(void)
{
    return g_zRateDps;
}


/* =========================================================
 * Closed-loop turning
 * ========================================================= */

static int16_t Gyro_CalculateTurnCommand(
    float absoluteError)
{
    int32_t command;

    command =
        TURN_MIN_COMMAND +
        (int32_t)(
            absoluteError *
            TURN_COMMAND_PER_DEG
        );

    if (command >
        TURN_MAX_COMMAND)
    {
        command =
            TURN_MAX_COMMAND;
    }

    if (command <
        TURN_MIN_COMMAND)
    {
        command =
            TURN_MIN_COMMAND;
    }

    return (int16_t)command;
}


static void Gyro_ApplyTurnCommand(
    float error,
    int16_t command)
{
    if (error > 0.0f)
    {
        Motor_SetSpeed(
            -command,
             command
        );
    }
    else
    {
        Motor_SetSpeed(
             command,
            -command
        );
    }
}


static bool Gyro_RunClosedLoopTurn(
    float targetDelta)
{
    float startYaw;
    float currentYaw;

    float delta;
    float error;
    float absoluteError;

    uint16_t step;

    uint8_t stableFrames = 0U;
    uint8_t consecutiveDrops = 0U;

    int16_t targetCommand;
    int16_t appliedCommand = 0;

    Motor_Stop();

    Gyro_WaitWithFusion(20U);

    startYaw =
        Gyro_GetYaw();

    Gyro_TimebaseReset();

    for (step = 0U;
         step < TURN_TIMEOUT_STEPS;
         step++)
    {
        if (Gyro_UpdateOnce(true) != false)
        {
            consecutiveDrops = 0U;
        }
        else
        {
            if (consecutiveDrops <
                255U)
            {
                consecutiveDrops++;
            }

            if (consecutiveDrops >=
                MAX_CONSECUTIVE_DROPS)
            {
                Motor_Stop();
                return false;
            }
        }

        currentYaw =
            Gyro_GetYaw();

        delta =
            Gyro_NormalizeAngle(
                currentYaw -
                startYaw
            );

        error =
            Gyro_NormalizeAngle(
                targetDelta -
                delta
            );

        absoluteError =
            Gyro_AbsFloat(
                error
            );

        if (absoluteError <=
            TURN_TOLERANCE_DEG)
        {
            Motor_Stop();

            appliedCommand = 0;

            if (stableFrames <
                TURN_STABLE_FRAMES)
            {
                stableFrames++;
            }

            if (stableFrames >=
                TURN_STABLE_FRAMES)
            {
                return true;
            }
        }
        else
        {
            stableFrames = 0U;

            targetCommand =
                Gyro_CalculateTurnCommand(
                    absoluteError
                );

            appliedCommand =
                Gyro_MoveCommandToward(
                    appliedCommand,
                    targetCommand
                );

            Gyro_ApplyTurnCommand(
                error,
                appliedCommand
            );
        }

        delay_ms(10);
    }

    Motor_Stop();

    return false;
}


bool Gyro_TurnLeft90(void)
{
    return
        Gyro_RunClosedLoopTurn(
            TURN_TARGET_DEG
        );
}


bool Gyro_TurnRight90(void)
{
    return
        Gyro_RunClosedLoopTurn(
            -TURN_TARGET_DEG
        );
}


uint16_t Gyro_GetGoodCount(void)
{
    return g_goodCount;
}


uint16_t Gyro_GetDropCount(void)
{
    return g_dropCount;
}
