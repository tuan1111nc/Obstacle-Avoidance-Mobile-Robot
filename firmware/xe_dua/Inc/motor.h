#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

void Motor_Init(void);                                  /* bật 4 kênh PWM TIM3, dừng motor */
void Motor_Set_PWM(int16_t left, int16_t right);        /* -PWM_MAX_DUTY..+PWM_MAX_DUTY, dương = tiến */

#endif
