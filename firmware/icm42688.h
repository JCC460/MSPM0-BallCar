#ifndef __ICM42688_H
#define __ICM42688_H

#include <stdint.h>
#include <stdbool.h>

/*
 * ????????????
 *
 * accel_*_mg:
 * ?????? mg,1000mg???1g?
 *
 * gyro_*_dps10:
 * ??????0.1?/??
 * ??123??12.3?/??
 */
typedef struct
{
    int16_t raw_acc_x;
    int16_t raw_acc_y;
    int16_t raw_acc_z;

    int16_t raw_gyro_x;
    int16_t raw_gyro_y;
    int16_t raw_gyro_z;

    int32_t accel_x_mg;
    int32_t accel_y_mg;
    int32_t accel_z_mg;

    int32_t gyro_x_dps10;
    int32_t gyro_y_dps10;
    int32_t gyro_z_dps10;
} ICM42688_Data;

/*
 * ???ICM42688?
 *
 * ??:
 * true  = ??,WHO_AM_I??0x47
 * false = ??
 */
bool ICM42688_Init(void);

/* ??????????WHO_AM_I? */
uint8_t ICM42688_GetWhoAmI(void);

/* ??????????????12??? */
void ICM42688_ReadData(ICM42688_Data *data);

#endif