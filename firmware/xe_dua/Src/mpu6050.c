/**
 * @file    mpu6050.c
 * @brief   Driver tối giản MPU6050 (cũng chạy với MPU6500/9250 bản GY-521) – chỉ đọc gyro Z.
 */
#include "main.h"
#include "mpu6050.h"

extern I2C_HandleTypeDef hi2c1;

#define MPU_ADDR            (0x68 << 1)
#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_GYRO_ZOUT_H     0x47
#define REG_PWR_MGMT_1      0x6B
#define REG_WHO_AM_I        0x75
#define GYRO_LSB_PER_DPS    65.5f       /* FS_SEL = 1 -> ±500 dps */

static HAL_StatusTypeDef wr(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 10);
}

bool MPU6050_Init(uint8_t *who_am_i)
{
    uint8_t id = 0;
    if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT, &id, 1, 10) != HAL_OK) {
        if (who_am_i) *who_am_i = 0;
        return false;
    }
    if (who_am_i) *who_am_i = id;

    if (wr(REG_PWR_MGMT_1, 0x80) != HAL_OK) return false;   /* reset thiết bị */
    HAL_Delay(100);
    if (wr(REG_PWR_MGMT_1, 0x01) != HAL_OK) return false;   /* thoát sleep, clock = PLL gyro X */
    HAL_Delay(10);
    if (wr(REG_CONFIG, 0x03) != HAL_OK) return false;       /* DLPF ~42 Hz, gyro 1 kHz */
    if (wr(REG_SMPLRT_DIV, 0x01) != HAL_OK) return false;   /* 1 kHz / (1+1) = 500 Hz */
    if (wr(REG_GYRO_CONFIG, 0x08) != HAL_OK) return false;  /* ±500 dps */
    HAL_Delay(50);
    return true;
}

bool MPU6050_ReadGyroZ(float *rad_s)
{
    uint8_t b[2];
    if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, REG_GYRO_ZOUT_H, I2C_MEMADD_SIZE_8BIT, b, 2, 5) != HAL_OK) {
        return false;
    }
    int16_t raw = (int16_t)((uint16_t)b[0] << 8 | b[1]);
    *rad_s = ((float)raw / GYRO_LSB_PER_DPS) * (3.14159265f / 180.0f);
    return true;
}
