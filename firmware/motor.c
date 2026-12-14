#include "motor.h"
#include "ti_msp_dl_config.h"
#include <stdint.h>


#define MOTOR_PWM_PERIOD                  (1600U)
#define MOTOR_COMMAND_MAX                 (1000)

/*
 * TB6612 short brake:
 * both direction inputs are driven HIGH at the same time.
 *
 * The current project has verified:
 * compare 0 gives LOW;
 * a larger compare gives a higher output duty.
 *
 * Therefore compare = timer period is used as continuous HIGH.
 */
#define MOTOR_BRAKE_COMPARE_VALUE         (MOTOR_PWM_PERIOD)


/*
 * The board was verified with raw compare behavior:
 * compare 0 stops; a larger compare gives more motor drive.
 */
#define MOTOR_MIN_COMPARE_VALUE           (160U)
#define MOTOR_MAX_COMPARE_VALUE           (1000U)


static int16_t Motor_LimitCommand(
    int16_t command)
{
    if (command > MOTOR_COMMAND_MAX)
    {
        return MOTOR_COMMAND_MAX;
    }

    if (command < -MOTOR_COMMAND_MAX)
    {
        return -MOTOR_COMMAND_MAX;
    }

    return command;
}


static uint32_t Motor_CommandToCompare(
    uint16_t command)
{
    uint32_t compareValue;

    if (command == 0U)
    {
        return 0U;
    }

    if (command > MOTOR_COMMAND_MAX)
    {
        command = MOTOR_COMMAND_MAX;
    }

    compareValue =
        ((uint32_t)command *
         MOTOR_MAX_COMPARE_VALUE) /
        MOTOR_COMMAND_MAX;

    if (compareValue <
        MOTOR_MIN_COMPARE_VALUE)
    {
        compareValue =
            MOTOR_MIN_COMPARE_VALUE;
    }

    if (compareValue >
        MOTOR_PWM_PERIOD)
    {
        compareValue =
            MOTOR_PWM_PERIOD;
    }

    return compareValue;
}


static void Motor_SetChannel(
    uint32_t channel,
    uint32_t compareValue)
{
    DL_TimerA_setCaptureCompareValue(
        Motor_PWM_INST,
        compareValue,
        channel
    );
}


void Motor_SetLeft(
    int16_t command)
{
    uint32_t compareValue;

    command =
        Motor_LimitCommand(command);

    Motor_SetChannel(
        GPIO_Motor_PWM_C0_IDX,
        0U
    );

    Motor_SetChannel(
        GPIO_Motor_PWM_C3_IDX,
        0U
    );

    if (command > 0)
    {
        compareValue =
            Motor_CommandToCompare(
                (uint16_t)command
            );

        Motor_SetChannel(
            GPIO_Motor_PWM_C3_IDX,
            compareValue
        );
    }
    else if (command < 0)
    {
        compareValue =
            Motor_CommandToCompare(
                (uint16_t)(-command)
            );

        Motor_SetChannel(
            GPIO_Motor_PWM_C0_IDX,
            compareValue
        );
    }
}


void Motor_SetRight(
    int16_t command)
{
    uint32_t compareValue;

    command =
        Motor_LimitCommand(command);

    Motor_SetChannel(
        GPIO_Motor_PWM_C1_IDX,
        0U
    );

    Motor_SetChannel(
        GPIO_Motor_PWM_C2_IDX,
        0U
    );

    if (command > 0)
    {
        compareValue =
            Motor_CommandToCompare(
                (uint16_t)command
            );

        Motor_SetChannel(
            GPIO_Motor_PWM_C1_IDX,
            compareValue
        );
    }
    else if (command < 0)
    {
        compareValue =
            Motor_CommandToCompare(
                (uint16_t)(-command)
            );

        Motor_SetChannel(
            GPIO_Motor_PWM_C2_IDX,
            compareValue
        );
    }
}


void Motor_SetSpeed(
    int16_t leftCommand,
    int16_t rightCommand)
{
    Motor_SetLeft(leftCommand);
    Motor_SetRight(rightCommand);
}


void Motor_Stop(void)
{
    Motor_SetSpeed(0, 0);
}


void Motor_Brake(void)
{
    /*
     * TB6612 short brake:
     *
     * Left motor:
     * C0 = HIGH
     * C3 = HIGH
     *
     * Right motor:
     * C1 = HIGH
     * C2 = HIGH
     */
    Motor_SetChannel(
        GPIO_Motor_PWM_C0_IDX,
        MOTOR_BRAKE_COMPARE_VALUE
    );

    Motor_SetChannel(
        GPIO_Motor_PWM_C3_IDX,
        MOTOR_BRAKE_COMPARE_VALUE
    );

    Motor_SetChannel(
        GPIO_Motor_PWM_C1_IDX,
        MOTOR_BRAKE_COMPARE_VALUE
    );

    Motor_SetChannel(
        GPIO_Motor_PWM_C2_IDX,
        MOTOR_BRAKE_COMPARE_VALUE
    );
}


void Motor_Init(void)
{
    Motor_Stop();

    DL_TimerA_startCounter(
        Motor_PWM_INST
    );
}