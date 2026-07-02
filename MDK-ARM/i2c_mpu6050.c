#include "i2c_mpu6050.h"

#include <math.h>
#include <stdbool.h>

#define MPU6050_REG_SMPLRT_DIV     0x19U
#define MPU6050_REG_CONFIG         0x1AU
#define MPU6050_REG_GYRO_CONFIG    0x1BU
#define MPU6050_REG_ACCEL_CONFIG   0x1CU
#define MPU6050_REG_ACCEL_XOUT_H   0x3BU
#define MPU6050_REG_PWR_MGMT_1     0x6BU
#define MPU6050_REG_PWR_MGMT_2     0x6CU
#define MPU6050_REG_WHO_AM_I       0x75U

#define MPU6050_WHO_AM_I_6050      0x68U
#define MPU6050_WHO_AM_I_6500      0x70U
#define MPU6050_I2C_TIMEOUT_MS     50U

#define MPU6050_ACCEL_SENS_2G      16384.0f
#define MPU6050_GYRO_SENS_250DPS   131.0f
#define MPU6050_RAD_TO_DEG         57.2957795f
#define MPU6050_FILTER_ALPHA       0.15f

#define FALL_ANGLE_DEG             60.0f
#define FALL_ANGLE_SUM_DEG         90.0f
#define FALL_Z_LIMIT_G             0.82f
#define FALL_FREE_G                0.50f
#define FALL_IMPACT_G              1.65f
#define FALL_GYRO_TRIGGER_DPS      140.0f
#define FALL_TRIGGER_WINDOW_MS     1800U
#define FALL_MOTION_CONFIRM_MS     350U
#define FALL_STILL_CONFIRM_MS      1000U
#define FALL_HOLD_MS               3000U
#define FALL_RECOVER_ANGLE_DEG     35.0f
#define FALL_RECOVER_ACC_MIN_G     0.78f
#define FALL_RECOVER_ACC_MAX_G     1.28f

static float last_roll = 0.0f;
static float last_pitch = 0.0f;
static bool angle_filter_ready = false;
static uint32_t fall_candidate_tick = 0U;
static uint32_t fall_motion_tick = 0U;
static uint32_t fall_hold_tick = 0U;
static bool fall_latched = false;

static HAL_StatusTypeDef MPU6050_WriteReg(uint8_t reg, uint8_t data)
{
    uint8_t buf[2] = {reg, data};
    return HAL_I2C_Master_Transmit(&hi2c1, MPU6050_ADDR, buf, sizeof(buf), MPU6050_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef MPU6050_ReadRegs(uint8_t reg, uint8_t *data, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                            data, len, MPU6050_I2C_TIMEOUT_MS);
}

static int16_t MPU6050_ToInt16(uint8_t high, uint8_t low)
{
    return (int16_t)(((uint16_t)high << 8) | low);
}

static bool MPU6050_IsSupportedID(uint8_t id)
{
    return (id == MPU6050_WHO_AM_I_6050) || (id == MPU6050_WHO_AM_I_6500);
}

uint8_t MPU6050_ReadID(void)
{
    uint8_t id = 0U;
    (void)MPU6050_ReadRegs(MPU6050_REG_WHO_AM_I, &id, 1U);
    return id;
}

HAL_StatusTypeDef MPU6050_Init(void)
{
    uint8_t id = 0U;

    HAL_Delay(100U);

    if (MPU6050_ReadRegs(MPU6050_REG_WHO_AM_I, &id, 1U) != HAL_OK) {
        return HAL_ERROR;
    }

    if (!MPU6050_IsSupportedID(id)) {
        return HAL_ERROR;
    }

    if (MPU6050_WriteReg(MPU6050_REG_PWR_MGMT_1, 0x80U) != HAL_OK) {
        return HAL_ERROR;
    }
    HAL_Delay(100U);

    if (MPU6050_WriteReg(MPU6050_REG_PWR_MGMT_1, 0x01U) != HAL_OK) {
        return HAL_ERROR;
    }
    if (MPU6050_WriteReg(MPU6050_REG_PWR_MGMT_2, 0x00U) != HAL_OK) {
        return HAL_ERROR;
    }
    if (MPU6050_WriteReg(MPU6050_REG_SMPLRT_DIV, 0x09U) != HAL_OK) {
        return HAL_ERROR;
    }
    if (MPU6050_WriteReg(MPU6050_REG_CONFIG, 0x03U) != HAL_OK) {
        return HAL_ERROR;
    }
    if (MPU6050_WriteReg(MPU6050_REG_GYRO_CONFIG, 0x00U) != HAL_OK) {
        return HAL_ERROR;
    }
    if (MPU6050_WriteReg(MPU6050_REG_ACCEL_CONFIG, 0x00U) != HAL_OK) {
        return HAL_ERROR;
    }

    last_roll = 0.0f;
    last_pitch = 0.0f;
    angle_filter_ready = false;
    fall_candidate_tick = 0U;
    fall_motion_tick = 0U;
    fall_hold_tick = 0U;
    fall_latched = false;

    return HAL_OK;
}

HAL_StatusTypeDef MPU6050_ReadData(mpu_t *dat)
{
    uint8_t buf[14];

    if (dat == NULL) {
        return HAL_ERROR;
    }

    if (MPU6050_ReadRegs(MPU6050_REG_ACCEL_XOUT_H, buf, sizeof(buf)) != HAL_OK) {
        return HAL_ERROR;
    }

    dat->ax = MPU6050_ToInt16(buf[0], buf[1]);
    dat->ay = MPU6050_ToInt16(buf[2], buf[3]);
    dat->az = MPU6050_ToInt16(buf[4], buf[5]);
    dat->gx = MPU6050_ToInt16(buf[8], buf[9]);
    dat->gy = MPU6050_ToInt16(buf[10], buf[11]);
    dat->gz = MPU6050_ToInt16(buf[12], buf[13]);

    return HAL_OK;
}

void MPU6050_GetAngle(mpu_t *dat)
{
    float ax;
    float ay;
    float az;
    float roll;
    float pitch;

    if (dat == NULL) {
        return;
    }

    ax = dat->ax / MPU6050_ACCEL_SENS_2G;
    ay = dat->ay / MPU6050_ACCEL_SENS_2G;
    az = dat->az / MPU6050_ACCEL_SENS_2G;

    if ((fabsf(ax) + fabsf(ay) + fabsf(az)) < 0.05f) {
        return;
    }

    roll = atan2f(ay, az) * MPU6050_RAD_TO_DEG;
    pitch = atan2f(-ax, sqrtf((ay * ay) + (az * az))) * MPU6050_RAD_TO_DEG;

    if (!angle_filter_ready) {
        last_roll = roll;
        last_pitch = pitch;
        angle_filter_ready = true;
    } else {
        last_roll = (last_roll * (1.0f - MPU6050_FILTER_ALPHA)) + (roll * MPU6050_FILTER_ALPHA);
        last_pitch = (last_pitch * (1.0f - MPU6050_FILTER_ALPHA)) + (pitch * MPU6050_FILTER_ALPHA);
    }

    dat->roll = last_roll;
    dat->pitch = last_pitch;
}

uint8_t MPU_Check_Fall(mpu_t *dat)
{
    float ax_g;
    float ay_g;
    float az_g;
    float acc_total_g;
    float gx_dps;
    float gy_dps;
    float gz_dps;
    float gyro_total_dps;
    float abs_roll;
    float abs_pitch;
    float abs_z_g;
    bool angle_abnormal;
    bool z_axis_abnormal;
    bool free_fall;
    bool impact;
    bool gyro_trigger;
    bool motion_triggered;
    bool stable_gravity;
    bool fallen_pose;
    bool motion_fall;
    bool still_fall;
    bool recovered_pose;
    uint32_t confirm_ms;
    uint32_t now;

    if (dat == NULL) {
        return 0U;
    }

    now = HAL_GetTick();
    ax_g = dat->ax / MPU6050_ACCEL_SENS_2G;
    ay_g = dat->ay / MPU6050_ACCEL_SENS_2G;
    az_g = dat->az / MPU6050_ACCEL_SENS_2G;
    acc_total_g = sqrtf((ax_g * ax_g) + (ay_g * ay_g) + (az_g * az_g));
    gx_dps = dat->gx / MPU6050_GYRO_SENS_250DPS;
    gy_dps = dat->gy / MPU6050_GYRO_SENS_250DPS;
    gz_dps = dat->gz / MPU6050_GYRO_SENS_250DPS;
    gyro_total_dps = sqrtf((gx_dps * gx_dps) +
                           (gy_dps * gy_dps) +
                           (gz_dps * gz_dps));

    abs_roll = fabsf(dat->roll);
    abs_pitch = fabsf(dat->pitch);
    abs_z_g = fabsf(az_g);

    angle_abnormal = (abs_roll > FALL_ANGLE_DEG) ||
                     (abs_pitch > FALL_ANGLE_DEG) ||
                     ((abs_roll + abs_pitch) > FALL_ANGLE_SUM_DEG);
    z_axis_abnormal = (abs_z_g < FALL_Z_LIMIT_G);
    free_fall = (acc_total_g < FALL_FREE_G);
    impact = (acc_total_g > FALL_IMPACT_G);
    gyro_trigger = (gyro_total_dps > FALL_GYRO_TRIGGER_DPS);
    stable_gravity = (acc_total_g > 0.65f) && (acc_total_g < 1.35f);

    if (free_fall || impact || gyro_trigger) {
        fall_motion_tick = now;
    }

    motion_triggered = (fall_motion_tick != 0U) &&
                       ((now - fall_motion_tick) <= FALL_TRIGGER_WINDOW_MS);
    fallen_pose = angle_abnormal &&
                  (z_axis_abnormal || motion_triggered ||
                   ((abs_roll + abs_pitch) > FALL_ANGLE_SUM_DEG));
    motion_fall = fallen_pose && motion_triggered;
    still_fall = angle_abnormal && z_axis_abnormal && stable_gravity;

    if (fall_latched) {
        recovered_pose = (abs_roll < FALL_RECOVER_ANGLE_DEG) &&
                         (abs_pitch < FALL_RECOVER_ANGLE_DEG) &&
                         (acc_total_g > FALL_RECOVER_ACC_MIN_G) &&
                         (acc_total_g < FALL_RECOVER_ACC_MAX_G);
        if (recovered_pose && ((now - fall_hold_tick) >= FALL_HOLD_MS)) {
            fall_latched = false;
            fall_candidate_tick = 0U;
            fall_motion_tick = 0U;
        } else {
            return 1U;
        }
    }

    if (motion_fall || still_fall) {
        confirm_ms = motion_fall ? FALL_MOTION_CONFIRM_MS : FALL_STILL_CONFIRM_MS;
        if (fall_candidate_tick == 0U) {
            fall_candidate_tick = now;
        }
        if ((now - fall_candidate_tick) >= confirm_ms) {
            fall_latched = true;
            fall_hold_tick = now;
            return 1U;
        }
    } else {
        fall_candidate_tick = 0U;
        if (!motion_triggered) {
            fall_motion_tick = 0U;
        }
    }

    return 0U;
}

float MPU6050_GetAccelTotalG(const mpu_t *dat)
{
    float ax_g;
    float ay_g;
    float az_g;

    if (dat == NULL) {
        return 0.0f;
    }

    ax_g = dat->ax / MPU6050_ACCEL_SENS_2G;
    ay_g = dat->ay / MPU6050_ACCEL_SENS_2G;
    az_g = dat->az / MPU6050_ACCEL_SENS_2G;

    return sqrtf((ax_g * ax_g) + (ay_g * ay_g) + (az_g * az_g));
}
