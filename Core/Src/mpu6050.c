#include "mpu6050.h"
#include "i2c.h"
#include <string.h>

MPU6050_t MPU6050_Data;

static uint8_t wr(uint8_t reg, uint8_t val)//辅助写入
{
    return (HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, reg, 1, &val, 1, 50) == HAL_OK) ? 0 : 1;
}

uint8_t MPU6050_Init(void)
{
    uint8_t id = 0;
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU_WHO, 1, &id, 1, 100) != HAL_OK)
        return 1;
    if (id != 0x68)
        return 2;

    if (wr(MPU_PWR, 0x80)) return 3;
    HAL_Delay(50);
    if (wr(MPU_PWR, 0x00)) return 4;
    if (wr(MPU_SMPLRT, 0x07)) return 5;
    if (wr(MPU_CONFIG, 0x03)) return 6;
    if (wr(MPU_G_C, 0x00)) return 7;
    if (wr(MPU_A_C, 0x00)) return 8;

    memset(&MPU6050_Data, 0, sizeof(MPU6050_Data));
    return 0;
}

uint8_t MPU6050_Read(void)
{
    uint8_t d[14];
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU_DATA_START, 1, d, 14, 50) != HAL_OK)
        return 1;
    //pinjie
    MPU6050_Data.A_X_RAW = (int16_t)((d[0] << 8) | d[1]);
    MPU6050_Data.A_Y_RAW = (int16_t)((d[2] << 8) | d[3]);
    MPU6050_Data.A_Z_RAW = (int16_t)((d[4] << 8) | d[5]);
    MPU6050_Data.G_X_RAW = (int16_t)((d[8] << 8) | d[9]);
    MPU6050_Data.G_Y_RAW = (int16_t)((d[10] << 8) | d[11]);
    MPU6050_Data.G_Z_RAW = (int16_t)((d[12] << 8) | d[13]);

    MPU6050_Data.Ax = MPU6050_Data.A_X_RAW / 16384.0f;
    MPU6050_Data.Ay = MPU6050_Data.A_Y_RAW / 16384.0f;
    MPU6050_Data.Az = MPU6050_Data.A_Z_RAW / 16384.0f;

    MPU6050_Data.Gx = MPU6050_Data.G_X_RAW / 131.0f - MPU6050_Data.Gx_bias;
    MPU6050_Data.Gy = MPU6050_Data.G_Y_RAW / 131.0f - MPU6050_Data.Gy_bias;
    MPU6050_Data.Gz = MPU6050_Data.G_Z_RAW / 131.0f - MPU6050_Data.Gz_bias;
    return 0;
}