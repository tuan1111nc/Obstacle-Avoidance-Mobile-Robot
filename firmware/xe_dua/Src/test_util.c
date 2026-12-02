/**
 * @file    test_util.c
 * @brief   In/đọc UART kiểu polling (không dùng ngắt), LED, encoder, XSHUT.
 */
#include "main.h"
#include "test_app.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart6;
extern TIM_HandleTypeDef  htim1;
extern TIM_HandleTypeDef  htim2;

static char     pbuf[256];
static int32_t  encR32;
static uint16_t prevR;

static void vprint(bool also_bt, const char *fmt, va_list ap)
{
    int n = vsnprintf(pbuf, sizeof(pbuf), fmt, ap);
    if (n <= 0) return;
    if (n >= (int)sizeof(pbuf)) n = sizeof(pbuf) - 1;
    HAL_UART_Transmit(&huart1, (uint8_t *)pbuf, (uint16_t)n, 200);
    if (also_bt) HAL_UART_Transmit(&huart6, (uint8_t *)pbuf, (uint16_t)n, 400);
}

void T_Print(const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt); vprint(true, fmt, ap); va_end(ap);
}

void T_Print1(const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt); vprint(false, fmt, ap); va_end(ap);
}

/* Đọc 1 byte không chặn, bằng thanh ghi trực tiếp (không cần ngắt UART) */
static int rx_poll(UART_HandleTypeDef *h)
{
    uint32_t sr = h->Instance->SR;
    if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        (void)h->Instance->DR;                  /* đọc SR rồi DR để xoá cờ lỗi */
        return -1;
    }
    if (sr & USART_SR_RXNE) return (int)(h->Instance->DR & 0xFF);
    return -1;
}

int T_GetKey1(void) { return rx_poll(&huart1); }

int T_GetKey(void)
{
    int k = rx_poll(&huart1);
    if (k < 0) k = rx_poll(&huart6);
    if (k == '\r' || k == '\n') return -1;
    return k;
}

bool T_IsQuit(int k) { return k == 'q' || k == 'Q' || k == 27; }

bool T_DelayOrQuit(uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < ms) {
        if (T_IsQuit(T_GetKey())) return true;
    }
    return false;
}

void T_Leds(uint8_t m)
{
    HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, (m & 1) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, (m & 2) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, (m & 4) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, (m & 8) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool T_PinLow(void *port, uint16_t pin)
{
    return HAL_GPIO_ReadPin((GPIO_TypeDef *)port, pin) == GPIO_PIN_RESET;
}

void T_EncReset(void)
{
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    prevR = 0;
    encR32 = 0;
}

void T_EncRead(int32_t *left, int32_t *right)
{
    uint16_t c = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);   /* TIM1 16-bit -> mở rộng 32-bit */
    encR32 += (int16_t)(c - prevR);
    prevR = c;
    *left  = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
    *right = encR32;
}

static GPIO_TypeDef *const XS_PORT[5] = {
    XSHUT1_GPIO_Port, XSHUT2_GPIO_Port, XSHUT3_GPIO_Port, XSHUT4_GPIO_Port, XSHUT5_GPIO_Port
};
static const uint16_t XS_PIN[5] = { XSHUT1_Pin, XSHUT2_Pin, XSHUT3_Pin, XSHUT4_Pin, XSHUT5_Pin };

void T_Xshut(uint8_t i, bool on)
{
    if (i < 5) HAL_GPIO_WritePin(XS_PORT[i], XS_PIN[i], on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void T_XshutAll(bool on)
{
    for (uint8_t i = 0; i < 5; i++) T_Xshut(i, on);
}
