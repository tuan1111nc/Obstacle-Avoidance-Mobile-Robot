/**
 * @file    motor.c
 * @brief   Điều khiển 2 motor qua DRV8833 bằng TIM3, chế độ slow-decay (phanh).
 *
 * Bảng DRV8833:  IN1=1, IN2=0 -> tiến ; IN1=1, IN2=1 -> phanh (slow decay)
 *                IN1=0, IN2=1 -> lùi  ; IN1=0, IN2=0 -> thả trôi (coast)
 * Slow-decay: một chân giữ mức cao 100 %, chân kia băm xung đảo.
 */
#include "main.h"
#include "motor.h"
#include "robot_config.h"

extern TIM_HandleTypeDef htim3;

#define PWM_FULL    (PWM_ARR + 1)       /* CCR > ARR -> mức cao suốt chu kỳ */

static void set_bridge(uint32_t ch_in1, uint32_t ch_in2, int32_t duty)
{
    if (duty >  PWM_MAX_DUTY) duty =  PWM_MAX_DUTY;
    if (duty < -PWM_MAX_DUTY) duty = -PWM_MAX_DUTY;

    if (duty >= 0) {
        __HAL_TIM_SET_COMPARE(&htim3, ch_in1, PWM_FULL);
        __HAL_TIM_SET_COMPARE(&htim3, ch_in2, PWM_FULL - duty);
    } else {
        __HAL_TIM_SET_COMPARE(&htim3, ch_in1, PWM_FULL + duty);
        __HAL_TIM_SET_COMPARE(&htim3, ch_in2, PWM_FULL);
    }
}

void Motor_Init(void)
{
    Motor_Set_PWM(0, 0);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
}

void Motor_Set_PWM(int16_t left, int16_t right)
{
    /* Trái: PA6 = TIM3_CH1 (AIN1), PB5 = TIM3_CH2 (AIN2)
     * Phải: PB0 = TIM3_CH3 (BIN1), PB1 = TIM3_CH4 (BIN2)
     * Nếu bánh quay ngược: đổi MOTOR_x_SIGN trong robot_config.h */
    set_bridge(TIM_CHANNEL_1, TIM_CHANNEL_2, (int32_t)MOTOR_LEFT_SIGN  * left);
    set_bridge(TIM_CHANNEL_3, TIM_CHANNEL_4, (int32_t)MOTOR_RIGHT_SIGN * right);
}
