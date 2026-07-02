#ifndef __MPU6050_TEST_H
#define __MPU6050_TEST_H

#include "main.h"
#include "lcd.h"  // 引入lcd定义
#include "spi.h"

// ******** 引脚完全按你现在的接线定义 ********
#define MPU_CS_PORT    GPIOB
#define MPU_CS_PIN     GPIO_PIN_12

#define MPU_CS_LOW()   HAL_GPIO_WritePin(MPU_CS_PORT, MPU_CS_PIN, GPIO_PIN_RESET)
#define MPU_CS_HIGH()  HAL_GPIO_WritePin(MPU_CS_PORT, MPU_CS_PIN, GPIO_PIN_SET)

// 声明全局变量（在main.c中定义）
extern lcd lcd_desc;

// 函数声明
uint8_t MPU_SPI_ReadReg(uint8_t reg);
void    MPU_SPI_WriteReg(uint8_t reg, uint8_t data);
void    MPU6050_SPI_Test(void);

#endif