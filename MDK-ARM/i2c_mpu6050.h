#ifndef __I2C_MPU6050_H
#define __I2C_MPU6050_H

#include "main.h"
#include "i2c.h"

#define MPU6050_ADDR  (0x68U << 1)

typedef struct {
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
    float roll;
    float pitch;
} mpu_t;

uint8_t MPU6050_ReadID(void);
HAL_StatusTypeDef MPU6050_Init(void);
HAL_StatusTypeDef MPU6050_ReadData(mpu_t *dat);
void MPU6050_GetAngle(mpu_t *dat);
uint8_t MPU_Check_Fall(mpu_t *dat);
float MPU6050_GetAccelTotalG(const mpu_t *dat);

#endif
