/**
 * @file    bringup.c
 * @brief   Các bài test phần cứng, chọn bằng DIP switch. Code chặn (dùng HAL_Delay) – chỉ để test.
 */
#include "main.h"
#include "bringup.h"
#include "robot_config.h"
#include "motor.h"
#include "mpu6050.h"
#include "tof_array.h"
#include "comm.h"
#include <stdio.h>

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern uint16_t ir_adc_raw[4];

static int32_t  encR32;
static uint16_t prevR;
static float    gyro_angle_deg;
static float    gyro_bias_dps;
static uint32_t last_ms;
static int32_t  tof_mm[5];

static bool low(GPIO_TypeDef *p, uint16_t pin) { return HAL_GPIO_ReadPin(p, pin) == GPIO_PIN_RESET; }

static uint8_t read_dip(void)
{
    return (uint8_t)((low(DIP_BIT2_GPIO_Port, DIP_BIT2_Pin) << 1) | low(DIP_BIT1_GPIO_Port, DIP_BIT1_Pin));
}

static void enc_read(int32_t *L, int32_t *R)
{
    uint16_t c = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    encR32 += (int16_t)(c - prevR);
    prevR = c;
    *L = ENC_LEFT_SIGN * (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
    *R = ENC_RIGHT_SIGN * encR32;
}

static void leds(uint8_t m)
{
    HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, (m & 1) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, (m & 2) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, (m & 4) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, (m & 8) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Đo bias gyro 1 s lúc khởi động (để xe đứng yên) */
void Bringup_Init(void)
{
    prevR = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    encR32 = 0;
    float sum = 0.0f, g;
    int n = 0;
    for (int i = 0; i < 500; i++) {
        if (MPU6050_ReadGyroZ(&g)) { sum += g * 57.2958f; n++; }
        HAL_Delay(2);
    }
    gyro_bias_dps = (n > 0) ? sum / (float)n : 0.0f;
    gyro_angle_deg = 0.0f;
    last_ms = HAL_GetTick();
    for (int i = 0; i < 5; i++) tof_mm[i] = -1;
}

void Bringup_Loop(void)
{
    static uint8_t  led_i = 0;
    static uint32_t t_print = 0;
    char buf[180];
    uint8_t mode = read_dip();
    bool start = low(BTN_START_GPIO_Port, BTN_START_Pin);
    uint32_t now = HAL_GetTick();

    /* Gyro & ToF luôn được cập nhật nền */
    float g;
    if (MPU6050_ReadGyroZ(&g)) {
        float dt = (float)(now - last_ms) * 0.001f;
        gyro_angle_deg += (g * 57.2958f - gyro_bias_dps) * GYRO_SCALE * (float)GYRO_SIGN * dt;
    }
    last_ms = now;
    uint8_t idx; float d;
    if (TofArray_Poll(&idx, &d)) tof_mm[idx] = (int32_t)(d * 1000.0f);

    if (mode == 3) {
        /* ----- TEST 3: MOTOR. Nhấc xe lên trước khi nhấn START! ----- */
        static bool armed = false;      /* phải NHẢ nút trước (lúc vào bring-up đang giữ START) */
        Motor_Set_PWM(0, 0);
        if (!start) armed = true;
        if (start && armed) {
            armed = false;
            int32_t L0, R0, L1, R1;
            const int16_t P30 = 1260;           /* 30 % của 4200 */
            enc_read(&L0, &R0);
            Comm_PrintWait("[M3] TIEN 30% 1s\r\n");   Motor_Set_PWM(P30, P30);   HAL_Delay(1000);
            Motor_Set_PWM(0, 0); HAL_Delay(300);
            enc_read(&L1, &R1);
            snprintf(buf, sizeof(buf), "[M3] dEncL=%ld dEncR=%ld (ca hai phai DUONG)\r\n", (long)(L1 - L0), (long)(R1 - R0));
            Comm_PrintWait(buf);
            Comm_PrintWait("[M3] LUI 30% 1s\r\n");    Motor_Set_PWM(-P30, -P30); HAL_Delay(1000);
            Motor_Set_PWM(0, 0); HAL_Delay(300);
            Comm_PrintWait("[M3] QUAY TRAI 1s\r\n");  Motor_Set_PWM(-P30, P30);  HAL_Delay(1000);
            Motor_Set_PWM(0, 0);
            Comm_PrintWait("[M3] XONG\r\n");
        }
        HAL_Delay(20);
        return;
    }
    Motor_Set_PWM(0, 0);

    if (now - t_print < 200u) return;
    t_print = now;

    if (mode == 0) {
        /* ----- TEST 0: GPIO ----- */
        leds((uint8_t)(1u << led_i));
        led_i = (uint8_t)((led_i + 1u) % 4u);
        snprintf(buf, sizeof(buf), "[M0] START=%d AUTO=%d DIP=%u\r\n",
                 start, low(SW_MODE_GPIO_Port, SW_MODE_Pin), mode);
    } else if (mode == 1) {
        /* ----- TEST 1: IR + ENCODER. Quay tay bánh 10 vòng -> CPR = số xung / 10 ----- */
        int32_t L, R;
        enc_read(&L, &R);
        if (start) { __HAL_TIM_SET_COUNTER(&htim2, 0); encR32 = 0; L = R = 0; }   /* START = về 0 */
        leds(0);
        snprintf(buf, sizeof(buf), "[M1] IR=[%4u %4u %4u %4u] EncL=%ld EncR=%ld\r\n",
                 ir_adc_raw[0], ir_adc_raw[1], ir_adc_raw[2], ir_adc_raw[3], (long)L, (long)R);
    } else {
        /* ----- TEST 2: GYRO + TOF. Xoay xe 1 vòng ngược chiều kim đồng hồ -> ~ +360 ----- */
        if (start) gyro_angle_deg = 0.0f;
        leds((uint8_t)TofArray_OkMask());
        snprintf(buf, sizeof(buf), "[M2] goc=%ld do  ToF(mm)=[%ld %ld %ld %ld %ld] mask=0x%02X\r\n",
                 (long)gyro_angle_deg, (long)tof_mm[0], (long)tof_mm[1], (long)tof_mm[2],
                 (long)tof_mm[3], (long)tof_mm[4], TofArray_OkMask());
    }
    Comm_Print(buf);
}
