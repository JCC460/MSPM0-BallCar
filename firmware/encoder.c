#include "encoder.h"
#include "ti_msp_dl_config.h"


/*
 * Forward direction calibration:
 *
 * The measured forward counts were negative on both wheels.
 * Flip both direction factors so forward motion reports
 * positive counts and positive speed.
 */
#define ENCODER_LEFT_DIRECTION   (-1)
#define ENCODER_RIGHT_DIRECTION  (1)


volatile int32_t g_encoderLeftCount  = 0;
volatile int32_t g_encoderRightCount = 0;


/*
 * Speed value = encoder pulse change between two calls
 * to Encoder_Update().
 *
 * In the current test main, Encoder_Update() is called
 * once every 50 ms, so the returned unit is pulses/50 ms.
 */
static int32_t g_lastLeftCount  = 0;
static int32_t g_lastRightCount = 0;

static int16_t g_leftSpeed  = 0;
static int16_t g_rightSpeed = 0;


static int16_t Encoder_ClampDeltaToInt16(int32_t delta)
{
    if (delta > 32767)
    {
        return 32767;
    }

    if (delta < -32768)
    {
        return -32768;
    }

    return (int16_t)delta;
}


void Encoder_Init(void)
{
    g_encoderLeftCount  = 0;
    g_encoderRightCount = 0;

    g_lastLeftCount  = 0;
    g_lastRightCount = 0;

    g_leftSpeed  = 0;
    g_rightSpeed = 0;

    DL_GPIO_clearInterruptStatus(
        ENCODER_LEFT_A_PORT,
        ENCODER_LEFT_A_PIN_0_PIN
    );

    DL_GPIO_clearInterruptStatus(
        ENCODER_RIGHT_A_PORT,
        ENCODER_RIGHT_A_PIN_2_PIN
    );

    NVIC_ClearPendingIRQ(
        ENCODER_LEFT_A_INT_IRQN
    );

    NVIC_ClearPendingIRQ(
        ENCODER_RIGHT_A_INT_IRQN
    );

    NVIC_EnableIRQ(
        ENCODER_LEFT_A_INT_IRQN
    );

    NVIC_EnableIRQ(
        ENCODER_RIGHT_A_INT_IRQN
    );
}


void Encoder_Reset(void)
{
    g_encoderLeftCount  = 0;
    g_encoderRightCount = 0;

    g_lastLeftCount  = 0;
    g_lastRightCount = 0;

    g_leftSpeed  = 0;
    g_rightSpeed = 0;
}


void Encoder_Update(void)
{
    int32_t leftNow;
    int32_t rightNow;

    leftNow  = g_encoderLeftCount;
    rightNow = g_encoderRightCount;

    g_leftSpeed =
        Encoder_ClampDeltaToInt16(
            leftNow - g_lastLeftCount
        );

    g_rightSpeed =
        Encoder_ClampDeltaToInt16(
            rightNow - g_lastRightCount
        );

    g_lastLeftCount  = leftNow;
    g_lastRightCount = rightNow;
}


int32_t Encoder_GetLeftCount(void)
{
    return g_encoderLeftCount;
}


int32_t Encoder_GetRightCount(void)
{
    return g_encoderRightCount;
}


int16_t Encoder_GetLeftSpeed(void)
{
    return g_leftSpeed;
}


int16_t Encoder_GetRightSpeed(void)
{
    return g_rightSpeed;
}


/*
 * Encoder GPIO interrupt:
 * A phase triggers the interrupt;
 * B phase determines rotation direction.
 */
void GROUP1_IRQHandler(void)
{
    uint32_t interruptGroup;

    interruptGroup =
        DL_Interrupt_getPendingGroup(
            DL_INTERRUPT_GROUP_1
        );

    switch (interruptGroup)
    {
        case ENCODER_LEFT_A_INT_IIDX:
        {
            DL_GPIO_IIDX gpioInterrupt;

            gpioInterrupt =
                DL_GPIO_getPendingInterrupt(
                    ENCODER_LEFT_A_PORT
                );

            if (gpioInterrupt ==
                ENCODER_LEFT_A_PIN_0_IIDX)
            {
                if (DL_GPIO_readPins(
                        ENCODER_LEFT_B_PORT,
                        ENCODER_LEFT_B_PIN_1_PIN
                    ) != 0U)
                {
                    g_encoderLeftCount +=
                        ENCODER_LEFT_DIRECTION;
                }
                else
                {
                    g_encoderLeftCount -=
                        ENCODER_LEFT_DIRECTION;
                }
            }

            break;
        }

        case ENCODER_RIGHT_A_INT_IIDX:
        {
            DL_GPIO_IIDX gpioInterrupt;

            gpioInterrupt =
                DL_GPIO_getPendingInterrupt(
                    ENCODER_RIGHT_A_PORT
                );

            if (gpioInterrupt ==
                ENCODER_RIGHT_A_PIN_2_IIDX)
            {
                if (DL_GPIO_readPins(
                        ENCODER_RIGHT_B_PORT,
                        ENCODER_RIGHT_B_PIN_3_PIN
                    ) != 0U)
                {
                    g_encoderRightCount +=
                        ENCODER_RIGHT_DIRECTION;
                }
                else
                {
                    g_encoderRightCount -=
                        ENCODER_RIGHT_DIRECTION;
                }
            }

            break;
        }

        default:
        {
            break;
        }
    }
}