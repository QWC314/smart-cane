#include "mpu6050_test.h"
#include "lcd.h"
#include "spi.h"
#include "math.h"

// 最基础的 SPI 读写（提前声明）
static uint8_t SPI2_RW(uint8_t data)
{
    uint8_t rx;
    HAL_SPI_TransmitReceive(&hspi2, &data, &rx, 1, 100);
    return rx;
}

// 读寄存器
uint8_t MPU_SPI_ReadReg(uint8_t reg)
{
    uint8_t res;
    MPU_CS_LOW();
    SPI2_RW(reg | 0x80);   // SPI 读指令：最高位置1
    res = SPI2_RW(0xFF);    // 空读返回数据
    MPU_CS_HIGH();
    return res;
}

// 写寄存器（补充实现）
void MPU_SPI_WriteReg(uint8_t reg, uint8_t data)
{
    MPU_CS_LOW();
    SPI2_RW(reg & 0x7F);   // SPI 写指令：最高位清0
    SPI2_RW(data);
    MPU_CS_HIGH();
}

// 初始化 MPU6050（最简单的唤醒）
static void MPU6050_SPI_Init(void)
{
    HAL_Delay(10);
    MPU_CS_HIGH();
    HAL_Delay(10);

    // 复位
    MPU_SPI_WriteReg(0x6B, 0x80);
    HAL_Delay(100);

    // 唤醒并设置时钟源
    MPU_SPI_WriteReg(0x6B, 0x00);
    HAL_Delay(10);
}

// 测试主函数
void MPU6050_SPI_Test(void)
{
    uint8_t whoami;
    int16_t ax, ay, az;
    
    lcd_clear(&lcd_desc, BLACK);
    lcd_print(&lcd_desc, 0, 20, "MPU6050 SPI TEST...");

    // 初始化 SPI2 和 MPU
    MX_SPI2_Init();
    MPU6050_SPI_Init();

    while(1)
    {
        // 反复读 WHO_AM_I
        whoami = MPU_SPI_ReadReg(0x75);

        // 读取加速度数据
        ax = (int16_t)(MPU_SPI_ReadReg(0x3B) << 8 | MPU_SPI_ReadReg(0x3C));
        ay = (int16_t)(MPU_SPI_ReadReg(0x3D) << 8 | MPU_SPI_ReadReg(0x3E));
        az = (int16_t)(MPU_SPI_ReadReg(0x3F) << 8 | MPU_SPI_ReadReg(0x40));

        // 显示结果
        lcd_print(&lcd_desc, 0, 60, "WHO_AM_I: 0x%02X", whoami);
        lcd_print(&lcd_desc, 0, 90, "Acc: %d %d %d", ax, ay, az);
        HAL_Delay(200);
    }
}