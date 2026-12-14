#include "track_uart.h"
#include "ti_msp_dl_config.h"

#define TRACK_RX_BUFFER_SIZE    (80U)

/*
 * ??????:
 *
 * bit0 = X1
 * bit1 = X2
 * ...
 * bit7 = X8
 */
static volatile uint8_t g_trackDigitalMask = 0U;

/*
 * ???????????
 */
static volatile uint32_t g_trackFrameCount = 0U;

/*
 * ?????????
 */
static char g_trackRxBuffer[TRACK_RX_BUFFER_SIZE];

static volatile uint16_t g_trackRxIndex = 0U;
static volatile uint8_t g_trackReceivingFrame = 0U;


/*
 * ????????
 */
static void TrackUART_SendString(const char *text)
{
    while (*text != '\0')
    {
        DL_UART_Main_transmitDataBlocking(
            Track_UART_INST,
            (uint8_t)(*text)
        );

        text++;
    }
}


/*
 * ??????:
 *
 * $D,x1:0,x2:0,x3:0,x4:0,x5:0,x6:0,x7:0,x8:0#
 */
static uint8_t TrackUART_ParseDigitalFrame(const char *frame)
{
    const char *position;
    uint8_t values[8];
    uint8_t index;
    uint8_t mask;

    /*
     * ?????
     */
    if ((frame[0] != '$') ||
        (frame[1] != 'D') ||
        (frame[2] != ','))
    {
        return 0U;
    }

    position = &frame[3];

    /*
     * ????x1~x8?
     */
    for (index = 0U; index < 8U; index++)
    {
        /*
         * ??????:
         *
         * x1:0
         * x2:1
         * ...
         */
        if (position[0] != 'x')
        {
            return 0U;
        }

        if (position[1] != (char)('1' + index))
        {
            return 0U;
        }

        if (position[2] != ':')
        {
            return 0U;
        }

        if ((position[3] != '0') &&
            (position[3] != '1'))
        {
            return 0U;
        }

        values[index] =
            (uint8_t)(position[3] - '0');

        position += 4;

        if (index < 7U)
        {
            /*
             * X1~X7????????
             */
            if (*position != ',')
            {
                return 0U;
            }

            position++;
        }
        else
        {
            /*
             * X8????????#?
             */
            if (*position != '#')
            {
                return 0U;
            }

            position++;

            /*
             * #????????????
             */
            if (*position != '\0')
            {
                return 0U;
            }
        }
    }

    /*
     * ?X1~X8?????8?????
     */
    mask = 0U;

    for (index = 0U; index < 8U; index++)
    {
        if (values[index] != 0U)
        {
            mask |= (uint8_t)(1U << index);
        }
    }

    /*
     * ?????????
     * ???????,???????????
     */
    g_trackDigitalMask = mask;
    g_trackFrameCount++;

    return 1U;
}


/*
 * UART??????????????
 */
static void TrackUART_ProcessReceivedByte(uint8_t receivedByte)
{
    /*
     * ?????$,???????
     */
    if (receivedByte == (uint8_t)'$')
    {
        g_trackRxIndex = 0U;
        g_trackReceivingFrame = 1U;

        g_trackRxBuffer[g_trackRxIndex] = '$';
        g_trackRxIndex++;

        return;
    }

    /*
     * ?????$?,???????
     */
    if (g_trackReceivingFrame == 0U)
    {
        return;
    }

    /*
     * ?????,??????
     */
    if (g_trackRxIndex >=
        (TRACK_RX_BUFFER_SIZE - 1U))
    {
        g_trackRxIndex = 0U;
        g_trackReceivingFrame = 0U;
        return;
    }

    g_trackRxBuffer[g_trackRxIndex] =
        (char)receivedByte;

    g_trackRxIndex++;

    /*
     * ??#,???????
     */
    if (receivedByte == (uint8_t)'#')
    {
        g_trackRxBuffer[g_trackRxIndex] = '\0';

        TrackUART_ParseDigitalFrame(
            g_trackRxBuffer
        );

        g_trackRxIndex = 0U;
        g_trackReceivingFrame = 0U;
    }
}


void TrackUART_Init(void)
{
    g_trackDigitalMask = 0U;
    g_trackFrameCount = 0U;

    g_trackRxIndex = 0U;
    g_trackReceivingFrame = 0U;

    /*
     * ??UART??FIFO?????????
     */
    while (DL_UART_Main_isRXFIFOEmpty(
               Track_UART_INST) == false)
    {
        (void)DL_UART_Main_receiveData(
            Track_UART_INST
        );
    }

    /*
     * ??UART?????????
     */
    DL_UART_Main_enableInterrupt(
        Track_UART_INST,
        DL_UART_MAIN_INTERRUPT_RX
    );

    /*
     * ??CPU?UART2???
     */
    NVIC_ClearPendingIRQ(
        Track_UART_INST_INT_IRQN
    );

    NVIC_EnableIRQ(
        Track_UART_INST_INT_IRQN
    );
}


void TrackUART_RequestDigitalData(void)
{
    /*
     * ??????;
     * ??????;
     * ????????
     */
    TrackUART_SendString("$0,0,1#");
}


uint8_t TrackUART_HasValidFrame(void)
{
    if (g_trackFrameCount > 0U)
    {
        return 1U;
    }

    return 0U;
}


uint8_t TrackUART_GetDigitalMask(void)
{
    return g_trackDigitalMask;
}


uint8_t TrackUART_GetChannel(uint8_t channel)
{
    uint8_t mask;

    if ((channel < 1U) ||
        (channel > 8U))
    {
        return 0U;
    }

    mask = g_trackDigitalMask;

    return (uint8_t)(
        (mask >> (channel - 1U)) & 0x01U
    );
}


uint32_t TrackUART_GetFrameCount(void)
{
    return g_trackFrameCount;
}


/*
 * Track_UART_INST_IRQHandler????:
 *
 * UART2_IRQHandler
 */
void Track_UART_INST_IRQHandler(void)
{
    switch (
        DL_UART_Main_getPendingInterrupt(
            Track_UART_INST
        )
    )
    {
        case DL_UART_MAIN_IIDX_RX:
        {
            /*
             * ???FIFO?????????
             */
            while (DL_UART_Main_isRXFIFOEmpty(
                       Track_UART_INST) == false)
            {
                uint8_t receivedByte;

                receivedByte =
                    (uint8_t)
                    DL_UART_Main_receiveData(
                        Track_UART_INST
                    );

                TrackUART_ProcessReceivedByte(
                    receivedByte
                );
            }

            break;
        }

        default:
        {
            break;
        }
    }
}