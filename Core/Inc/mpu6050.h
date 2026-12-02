#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>

/* [FIX] HAL 要求 8 位地址 */
#define MPU6050_ADDR    (0x68 << 1)

#define MPU_WHO         0x75//id
#define MPU_PWR         0x6B//huanxing
#define MPU_SMPLRT      0x19//采样率
#define MPU_CONFIG      0x1A//滤波
#define MPU_G_C    0x1B//陀螺仪量程
#define MPU_A_C   0x1C//加速度量程
#define MPU_DATA_START  0x3B//qishi

typedef struct {
    int16_t A_X_RAW, A_Y_RAW, A_Z_RAW;//caiyangzhi
    int16_t G_X_RAW, G_Y_RAW, G_Z_RAW;

    float Ax, Ay, Az;        /* g */
    float Gx, Gy, Gz;        /* °/s*/
    float Gx_bias, Gy_bias, Gz_bias;//pianyi
} MPU6050_t;

extern MPU6050_t MPU6050_Data;

uint8_t MPU6050_Init(void);
uint8_t MPU6050_Read(void);

#endif