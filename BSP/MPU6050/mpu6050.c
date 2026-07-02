#include "mpu6050.h"
#define PI 3.14159f

void MPU6050_I2C_WriteReg(uint8_t reg, uint8_t data)
{
    uint8_t buf[2] = {reg, data};
    HAL_I2C_Master_Transmit(&hi2c1, MPU6050_ADDR, buf, 2, 100);
}

uint8_t MPU6050_I2C_ReadID(void)
{
    uint8_t id;
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x75, 1, &id, 1, 100);
    return id;
}

void MPU6050_I2C_Init(void)
{
    HAL_Delay(100);
    MPU6050_I2C_WriteReg(0x6B, 0x00);
    HAL_Delay(100);
}

void MPU6050_I2C_Read(mpu_t *dat)
{
    uint8_t buf[14];
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x3B, 1, buf, 14, 100);

    dat->ax = (buf[0]<<8)|buf[1];
    dat->ay = (buf[2]<<8)|buf[3];
    dat->az = (buf[4]<<8)|buf[5];
    dat->gx = (buf[8]<<8)|buf[9];
    dat->gy = (buf[10]<<8)|buf[11];
    dat->gz = (buf[12]<<8)|buf[13];
}

void MPU_Calc_Angle(mpu_t *dat)
{
    float ax = dat->ax/16384.0f;
    float ay = dat->ay/16384.0f;
    float az = dat->az/16384.0f;

    dat->roll = atan2f(ay, az)*57.3f;
    dat->pitch = atan2f(-ax, sqrt(ay*ay+az*az))*57.3f;
}