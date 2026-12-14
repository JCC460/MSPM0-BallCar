#include "icm42688.h"

#include "board.h"
#include "ti_msp_dl_config.h"


/* ==================== ICM42688 ??? ==================== */

#define ICM42688_DEVICE_CONFIG        (0x11U)
#define ICM42688_ACCEL_DATA_X1        (0x1FU)
#define ICM42688_PWR_MGMT0            (0x4EU)
#define ICM42688_GYRO_CONFIG0         (0x4FU)
#define ICM42688_ACCEL_CONFIG0        (0x50U)
#define ICM42688_WHO_AM_I             (0x75U)
#define ICM42688_REG_BANK_SEL         (0x76U)

#define ICM42688_WHO_AM_I_VALUE       (0x47U)

/*
 * ACCEL_CONFIG0 = 0x47
 * ????:?4g,200Hz
 *
 * GYRO_CONFIG0 = 0x47
 * ???:?500dps,200Hz
 */
#define ICM42688_ACCEL_CONFIG_VALUE   (0x47U)
#define ICM42688_GYRO_CONFIG_VALUE    (0x47U)

/* ???????????????? */
#define ICM42688_READ_RETRY_COUNT     (5U)


/* ==================== ?? SPI ?? ==================== */

/*
 * ICM42688??:
 *
 * CS   ? PB7
 * SDI  ? PB17
 * SPC  ? PB18
 * SDO  ? PA13
 * INT1 ? PA17
 */

/*
 * Use the validated physical pins directly.
 *
 * The Keil pre-build SysConfig command is currently failing, so the
 * generated ICM aliases and GPIO initialization may be stale.
 */
#define ICM_HW_PORT_B               (GPIOB)
#define ICM_HW_PORT_A               (GPIOA)

#define ICM_HW_CS_PIN               (DL_GPIO_PIN_7)
#define ICM_HW_SDI_PIN              (DL_GPIO_PIN_17)
#define ICM_HW_SPC_PIN              (DL_GPIO_PIN_18)
#define ICM_HW_SDO_PIN              (DL_GPIO_PIN_13)
#define ICM_HW_INT1_PIN             (DL_GPIO_PIN_17)

#define ICM_HW_CS_IOMUX             (IOMUX_PINCM24)
#define ICM_HW_SDI_IOMUX            (IOMUX_PINCM43)
#define ICM_HW_SPC_IOMUX            (IOMUX_PINCM44)
#define ICM_HW_SDO_IOMUX            (IOMUX_PINCM35)
#define ICM_HW_INT1_IOMUX           (IOMUX_PINCM39)

#define ICM_SPC_LOW()                                                   \
    DL_GPIO_clearPins(                                                  \
        ICM_HW_PORT_B,                                                  \
        ICM_HW_SPC_PIN                                                  \
    )

#define ICM_SPC_HIGH()                                                  \
    DL_GPIO_setPins(                                                    \
        ICM_HW_PORT_B,                                                  \
        ICM_HW_SPC_PIN                                                  \
    )

#define ICM_SDI_LOW()                                                   \
    DL_GPIO_clearPins(                                                  \
        ICM_HW_PORT_B,                                                  \
        ICM_HW_SDI_PIN                                                  \
    )

#define ICM_SDI_HIGH()                                                  \
    DL_GPIO_setPins(                                                    \
        ICM_HW_PORT_B,                                                  \
        ICM_HW_SDI_PIN                                                  \
    )

#define ICM_CS_LOW()                                                    \
    DL_GPIO_clearPins(                                                  \
        ICM_HW_PORT_B,                                                  \
        ICM_HW_CS_PIN                                                   \
    )

#define ICM_CS_HIGH()                                                   \
    DL_GPIO_setPins(                                                    \
        ICM_HW_PORT_B,                                                  \
        ICM_HW_CS_PIN                                                   \
    )

#define ICM_SDO_READ()                                                  \
    (((DL_GPIO_readPins(                                                \
          ICM_HW_PORT_A,                                                \
          ICM_HW_SDO_PIN                                                \
      ) & ICM_HW_SDO_PIN) != 0U) ? 1U : 0U)

/*
 * ??SPI???
 * ????????,??????
 */
#define ICM_SPI_DELAY()                                                 \
    delay_cycles(32U)


static uint8_t g_icmWhoAmI = 0xFFU;


/* ==================== ?? SPI ??? ==================== */

/*
 * ????????,?????????
 *
 * ????????????????CS????
 * ????SPI???
 */
static uint32_t ICM42688_EnterCritical(void)
{
    uint32_t primask;

    primask = __get_PRIMASK();

    __disable_irq();

    return primask;
}


/*
 * ???????????????
 *
 * ???????????,??????
 * ??????????????,??????
 */
static void ICM42688_ExitCritical(uint32_t primask)
{
    if ((primask & 1U) == 0U)
    {
        __enable_irq();
    }
}



/*
 * Configure the software-SPI pins locally.
 *
 * This makes the ICM driver independent of stale SysConfig-generated
 * GPIO setup.
 */
static void ICM42688_ForcePinInit(void)
{
    DL_GPIO_initDigitalOutput(
        ICM_HW_CS_IOMUX
    );

    DL_GPIO_initDigitalOutput(
        ICM_HW_SDI_IOMUX
    );

    DL_GPIO_initDigitalOutput(
        ICM_HW_SPC_IOMUX
    );

    DL_GPIO_initDigitalInputFeatures(
        ICM_HW_SDO_IOMUX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_NONE,
        DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE
    );

    DL_GPIO_initDigitalInputFeatures(
        ICM_HW_INT1_IOMUX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_NONE,
        DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE
    );

    /*
     * Validated idle state:
     * CS=1, SDI=1, SPC=1.
     */
    DL_GPIO_setPins(
        ICM_HW_PORT_B,
        ICM_HW_CS_PIN |
        ICM_HW_SDI_PIN |
        ICM_HW_SPC_PIN
    );

    DL_GPIO_enableOutput(
        ICM_HW_PORT_B,
        ICM_HW_CS_PIN |
        ICM_HW_SDI_PIN |
        ICM_HW_SPC_PIN
    );

    delay_ms(5);
}


/* ==================== SPI ???? ==================== */

/*
 * ???SPI??????????
 */
static void ICM42688_SetBusIdle(void)
{
    ICM_CS_HIGH();
    ICM_SPC_HIGH();
    ICM_SDI_HIGH();

    ICM_SPI_DELAY();
}


/*
 * ??SPI???????
 */
static void ICM42688_WriteByte(uint8_t value)
{
    uint8_t bitIndex;

    for (bitIndex = 0U; bitIndex < 8U; bitIndex++)
    {
        ICM_SPC_LOW();

        if ((value & 0x80U) != 0U)
        {
            ICM_SDI_HIGH();
        }
        else
        {
            ICM_SDI_LOW();
        }

        ICM_SPI_DELAY();

        ICM_SPC_HIGH();
        ICM_SPI_DELAY();

        value <<= 1;
    }
}


/*
 * ??SPI???????
 */
static uint8_t ICM42688_ReadByte(void)
{
    uint8_t bitIndex;
    uint8_t value = 0U;

    for (bitIndex = 0U; bitIndex < 8U; bitIndex++)
    {
        ICM_SPC_LOW();
        ICM_SPI_DELAY();

        value <<= 1;

        if (ICM_SDO_READ() != 0U)
        {
            value |= 0x01U;
        }

        ICM_SPC_HIGH();
        ICM_SPI_DELAY();
    }

    return value;
}


/*
 * ???ICM42688????
 *
 * ?CS???CS??????????,
 * ????SPI??????
 */
static void ICM42688_WriteRegister(
    uint8_t registerAddress,
    uint8_t value)
{
    uint32_t primask;

    primask = ICM42688_EnterCritical();

    ICM_CS_LOW();
    ICM_SPI_DELAY();

    /*
     * ???:?????????0?
     */
    ICM42688_WriteByte(
        registerAddress & 0x7FU
    );

    ICM42688_WriteByte(value);

    ICM_SPI_DELAY();

    ICM_CS_HIGH();
    ICM_SPI_DELAY();

    ICM42688_ExitCritical(primask);
}


/*
 * ??????????
 *
 * ??SPI???????????,
 * ????12?????????????
 */
static void ICM42688_ReadRegisters(
    uint8_t registerAddress,
    uint8_t *buffer,
    uint16_t length)
{
    uint16_t index;
    uint32_t primask;

    primask = ICM42688_EnterCritical();

    ICM_CS_LOW();
    ICM_SPI_DELAY();

    /*
     * ???:?????????1?
     */
    ICM42688_WriteByte(
        registerAddress | 0x80U
    );

    for (index = 0U; index < length; index++)
    {
        buffer[index] =
            ICM42688_ReadByte();
    }

    ICM_SPI_DELAY();

    ICM_CS_HIGH();
    ICM_SPI_DELAY();

    ICM42688_ExitCritical(primask);
}


/*
 * ????????
 */
static uint8_t ICM42688_ReadRegister(
    uint8_t registerAddress)
{
    uint8_t value = 0xFFU;

    ICM42688_ReadRegisters(
        registerAddress,
        &value,
        1U
    );

    return value;
}


/* ==================== ??????? ==================== */

/*
 * ??12???????????0x00
 * ????0xFF?
 *
 * ??????????SPI?????
 */
static bool ICM42688_BufferInvalid(
    const uint8_t *bytes)
{
    uint8_t index;
    bool allZero = true;
    bool allFF = true;

    for (index = 0U; index < 12U; index++)
    {
        if (bytes[index] != 0x00U)
        {
            allZero = false;
        }

        if (bytes[index] != 0xFFU)
        {
            allFF = false;
        }
    }

    return allZero || allFF;
}


/*
 * ?????????
 *
 * ??????????????DROP,
 * ????Fusion?
 */
static void ICM42688_ClearData(
    ICM42688_Data *data)
{
    data->raw_acc_x = 0;
    data->raw_acc_y = 0;
    data->raw_acc_z = 0;

    data->raw_gyro_x = 0;
    data->raw_gyro_y = 0;
    data->raw_gyro_z = 0;

    data->accel_x_mg = 0;
    data->accel_y_mg = 0;
    data->accel_z_mg = 0;

    data->gyro_x_dps10 = 0;
    data->gyro_y_dps10 = 0;
    data->gyro_z_dps10 = 0;
}


/* ==================== ??? ==================== */

bool ICM42688_Init(void)
{
    uint8_t attempt;

    /*
     * Restore the validated pin mux and directions before
     * the first WHO_AM_I read.
     */
    ICM42688_ForcePinInit();

    /*
     * Set the software-SPI bus to its validated idle state.
     */
    ICM42688_SetBusIdle();

    delay_ms(20);

    /*
     * ????20???WHO_AM_I?
     */
    g_icmWhoAmI = 0xFFU;

    for (attempt = 0U; attempt < 20U; attempt++)
    {
        g_icmWhoAmI =
            ICM42688_ReadRegister(
                ICM42688_WHO_AM_I
            );

        if (g_icmWhoAmI ==
            ICM42688_WHO_AM_I_VALUE)
        {
            break;
        }

        ICM42688_SetBusIdle();
        delay_ms(5);
    }

    if (g_icmWhoAmI !=
        ICM42688_WHO_AM_I_VALUE)
    {
        return false;
    }

    /*
     * DEVICE_CONFIG bit0 = 1:
     * ???????
     */
    ICM42688_WriteRegister(
        ICM42688_DEVICE_CONFIG,
        0x01U
    );

    delay_ms(10);

    /*
     * ?????????SPI?????
     */
    ICM42688_SetBusIdle();

    /*
     * ??Bank 0?
     */
    ICM42688_WriteRegister(
        ICM42688_REG_BANK_SEL,
        0x00U
    );

    /*
     * ????????????????
     */
    ICM42688_WriteRegister(
        ICM42688_PWR_MGMT0,
        0x00U
    );

    delay_ms(2);

    /*
     * ????:
     * ?4g,200Hz?
     */
    ICM42688_WriteRegister(
        ICM42688_ACCEL_CONFIG0,
        ICM42688_ACCEL_CONFIG_VALUE
    );

    /*
     * ???:
     * ?500dps,200Hz?
     */
    ICM42688_WriteRegister(
        ICM42688_GYRO_CONFIG0,
        ICM42688_GYRO_CONFIG_VALUE
    );

    /*
     * GYRO_MODE  = 11:?????
     * ACCEL_MODE = 11:?????
     */
    ICM42688_WriteRegister(
        ICM42688_PWR_MGMT0,
        0x0FU
    );

    /*
     * ?????????????
     */
    delay_ms(50);

    /*
     * ??????ID,
     * ??????SPI?????
     */
    g_icmWhoAmI =
        ICM42688_ReadRegister(
            ICM42688_WHO_AM_I
        );

    if (g_icmWhoAmI !=
        ICM42688_WHO_AM_I_VALUE)
    {
        return false;
    }

    return true;
}


uint8_t ICM42688_GetWhoAmI(void)
{
    return g_icmWhoAmI;
}


/* ==================== ?????? ==================== */

void ICM42688_ReadData(
    ICM42688_Data *data)
{
    uint8_t bytes[12];
    uint8_t retry;
    bool readSuccess = false;

    if (data == 0)
    {
        return;
    }

    /*
     * ??????
     * ????????,?????????DROP?
     */
    ICM42688_ClearData(data);

    /*
     * ????5??
     */
    for (retry = 0U;
         retry < ICM42688_READ_RETRY_COUNT;
         retry++)
    {
        ICM42688_ReadRegisters(
            ICM42688_ACCEL_DATA_X1,
            bytes,
            12U
        );

        /*
         * ???0,????FF,
         * ?????????
         */
        if (ICM42688_BufferInvalid(bytes) == false)
        {
            readSuccess = true;
            break;
        }

        /*
         * ?????????,
         * ??1ms??????
         */
        ICM42688_SetBusIdle();
        delay_ms(1);
    }

    /*
     * ????????
     * ??data??????
     */
    if (readSuccess == false)
    {
        return;
    }

    /*
     * ?????,??????
     */
    data->raw_acc_x =
        (int16_t)(
            ((uint16_t)bytes[0] << 8) |
            (uint16_t)bytes[1]
        );

    data->raw_acc_y =
        (int16_t)(
            ((uint16_t)bytes[2] << 8) |
            (uint16_t)bytes[3]
        );

    data->raw_acc_z =
        (int16_t)(
            ((uint16_t)bytes[4] << 8) |
            (uint16_t)bytes[5]
        );

    data->raw_gyro_x =
        (int16_t)(
            ((uint16_t)bytes[6] << 8) |
            (uint16_t)bytes[7]
        );

    data->raw_gyro_y =
        (int16_t)(
            ((uint16_t)bytes[8] << 8) |
            (uint16_t)bytes[9]
        );

    data->raw_gyro_z =
        (int16_t)(
            ((uint16_t)bytes[10] << 8) |
            (uint16_t)bytes[11]
        );

    /*
     * ????????4g?
     *
     * ???32768??4000mg?
     */
    data->accel_x_mg =
        ((int32_t)data->raw_acc_x * 4000L) /
        32768L;

    data->accel_y_mg =
        ((int32_t)data->raw_acc_y * 4000L) /
        32768L;

    data->accel_z_mg =
        ((int32_t)data->raw_acc_z * 4000L) /
        32768L;

    /*
     * ???????500dps?
     *
     * ?????0.1dps?
     * ???32768??5000?0.1dps?
     */
    data->gyro_x_dps10 =
        ((int32_t)data->raw_gyro_x * 5000L) /
        32768L;

    data->gyro_y_dps10 =
        ((int32_t)data->raw_gyro_y * 5000L) /
        32768L;

    data->gyro_z_dps10 =
        ((int32_t)data->raw_gyro_z * 5000L) /
        32768L;
}