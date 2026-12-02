/**
 * @file    tof_array.c
 * @brief   Quản lý 5 cảm biến VL53L0X dùng chung bus I2C1, phân địa chỉ bằng XSHUT.
 *          Cần đặt nhãn (User Label) trong CubeMX: XSHUT1..XSHUT5 cho PC8..PC12.
 */
#include "main.h"
#include "tof_array.h"
#include "vl53l0x.h"

#define TOF_BASE_ADDR7      0x30
#define TOF_BUDGET_US       33000u      /* ~30 Hz mỗi cảm biến */

static VL53L0X_t tof[NUM_TOF];
static uint8_t   ok_mask;
static uint8_t   rr;                     /* chỉ số xoay vòng */

static GPIO_TypeDef *const XS_PORT[NUM_TOF] = {
    XSHUT1_GPIO_Port, XSHUT2_GPIO_Port, XSHUT3_GPIO_Port, XSHUT4_GPIO_Port, XSHUT5_GPIO_Port
};
static const uint16_t XS_PIN[NUM_TOF] = {
    XSHUT1_Pin, XSHUT2_Pin, XSHUT3_Pin, XSHUT4_Pin, XSHUT5_Pin
};

uint8_t TofArray_InitAll(void)
{
    ok_mask = 0;
    for (uint8_t i = 0; i < NUM_TOF; i++) {
        HAL_GPIO_WritePin(XS_PORT[i], XS_PIN[i], GPIO_PIN_RESET);   /* tắt cả 5 */
    }
    HAL_Delay(20);

    for (uint8_t i = 0; i < NUM_TOF; i++) {
        HAL_GPIO_WritePin(XS_PORT[i], XS_PIN[i], GPIO_PIN_SET);     /* bật con thứ i */
        HAL_Delay(10);                                               /* boot >= 1.2 ms */

        tof[i].addr8 = (uint8_t)(VL53L0X_DEFAULT_ADDR7 << 1);
        if (!VL53L0X_SetAddress(&tof[i], (uint8_t)(TOF_BASE_ADDR7 + i))) continue;
        if (!VL53L0X_Init(&tof[i])) continue;
        VL53L0X_SetTimingBudget(&tof[i], TOF_BUDGET_US);
        if (!VL53L0X_StartContinuous(&tof[i])) continue;
        ok_mask |= (uint8_t)(1u << i);
    }
    return ok_mask;
}

bool TofArray_Poll(uint8_t *idx, float *dist_m)
{
    for (uint8_t tries = 0; tries < NUM_TOF; tries++) {
        uint8_t i = rr;
        rr = (uint8_t)((rr + 1u) % NUM_TOF);
        if (!(ok_mask & (1u << i))) continue;

        bool ready = false;
        if (!VL53L0X_DataReady(&tof[i], &ready) || !ready) return false;

        uint16_t mm = 0;
        if (!VL53L0X_ReadRangeMM(&tof[i], &mm)) return false;
        *idx = i;
        *dist_m = (float)mm * 0.001f;           /* >= 8.19 m nghĩa là ngoài tầm */
        return true;
    }
    return false;
}

uint8_t TofArray_OkMask(void)
{
    return ok_mask;
}
