#ifndef __I2C_MPU6050_H
#define __I2C_MPU6050_H

#include "main.h"
#include "i2c.h"
#include "lcd.h"

#define MPU6050_ADDR 0x68<<1

typedef struct {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
    float roll, pitch;
} mpu_t;

void MPU6050_I2C_Init(void);
void MPU6050_I2C_Read(mpu_t *dat);
void MPU_Calc_Angle(mpu_t *dat);

#endif