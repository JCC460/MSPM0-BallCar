#include "key.h"

#include "ti_msp_dl_config.h"

#include <stdint.h>


#define KEY_COUNT              (4U)
#define KEY_DEBOUNCE_TICKS     (2U)


typedef struct
{
    uint8_t stablePressed;
    uint8_t lastRawPressed;
    uint8_t debounceCount;

} KeyFilter;


static KeyFilter g_keyFilter[KEY_COUNT];

static volatile uint8_t g_pressedMask = 0U;
static volatile uint8_t g_pressEvents = 0U;


/*
 * ?????????
 *
 * ??:
 * 1 = ??
 * 0 = ??
 */
static uint8_t KEY_ReadRawPressed(
    uint8_t index)
{
    uint32_t pinValue;
    uint32_t pinMask;

    switch (index)
    {
        case 0U:
        {
            pinMask = KEYS_KEY1_PIN;
            break;
        }

        case 1U:
        {
            pinMask = KEYS_KEY2_PIN;
            break;
        }

        case 2U:
        {
            pinMask = KEYS_KEY3_PIN;
            break;
        }

        case 3U:
        {
            pinMask = KEYS_KEY4_PIN;
            break;
        }

        default:
        {
            return 0U;
        }
    }

    pinValue =
        DL_GPIO_readPins(
            KEYS_PORT,
            pinMask
        );

    /*
     * ???????:
     * ????????
     */
    return (
        (pinValue & pinMask) == 0U
    ) ? 1U : 0U;
}


static uint8_t KEY_GetEventBit(
    uint8_t index)
{
    return (uint8_t)(
        1U << index
    );
}


void KEY_Init(void)
{
    uint8_t index;
    uint8_t rawPressed;
    uint8_t eventBit;

    g_pressedMask = 0U;
    g_pressEvents = 0U;

    for (index = 0U;
         index < KEY_COUNT;
         index++)
    {
        rawPressed =
            KEY_ReadRawPressed(index);

        g_keyFilter[index].stablePressed =
            rawPressed;

        g_keyFilter[index].lastRawPressed =
            rawPressed;

        g_keyFilter[index].debounceCount =
            0U;

        eventBit =
            KEY_GetEventBit(index);

        if (rawPressed != 0U)
        {
            g_pressedMask |= eventBit;
        }
    }
}


void KEY_Scan10ms(void)
{
    uint8_t index;
    uint8_t rawPressed;
    uint8_t eventBit;

    for (index = 0U;
         index < KEY_COUNT;
         index++)
    {
        rawPressed =
            KEY_ReadRawPressed(index);

        eventBit =
            KEY_GetEventBit(index);

        /*
         * ????????:
         * ??1????????????
         */
        if (rawPressed !=
            g_keyFilter[index].lastRawPressed)
        {
            g_keyFilter[index].lastRawPressed =
                rawPressed;

            g_keyFilter[index].debounceCount =
                1U;

            continue;
        }

        /*
         * ????????,?????
         */
        if (g_keyFilter[index].debounceCount <
            KEY_DEBOUNCE_TICKS)
        {
            g_keyFilter[index].debounceCount++;
        }

        /*
         * ??????20ms?
         */
        if (g_keyFilter[index].debounceCount <
            KEY_DEBOUNCE_TICKS)
        {
            continue;
        }

        /*
         * ?????????
         */
        if (rawPressed ==
            g_keyFilter[index].stablePressed)
        {
            continue;
        }

        /*
         * ?????????
         */
        g_keyFilter[index].stablePressed =
            rawPressed;

        if (rawPressed != 0U)
        {
            g_pressedMask |= eventBit;

            /*
             * ????????????
             */
            g_pressEvents |= eventBit;
        }
        else
        {
            g_pressedMask &=
                (uint8_t)(~eventBit);
        }
    }
}


uint8_t KEY_GetPressEvents(void)
{
    uint8_t events;

    events = g_pressEvents;

    g_pressEvents = 0U;

    return events;
}


uint8_t KEY_GetPressedMask(void)
{
    return g_pressedMask;
}