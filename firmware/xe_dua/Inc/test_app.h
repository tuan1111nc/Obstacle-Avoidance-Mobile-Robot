/**
 * @file    test_app.h
 * @brief   Bộ test linh kiện. Trong main.c gọi TestApp_Init() và TestApp_Loop().
 *          Điều khiển bằng menu qua UART1 (J9, 115200) hoặc Bluetooth HC-06.
 */
#ifndef TEST_APP_H
#define TEST_APP_H

#include <stdint.h>
#include <stdbool.h>

void TestApp_Init(void);
void TestApp_Loop(void);

/* ---------- Tiện ích dùng chung (test_util.c) ---------- */
void    T_Print(const char *fmt, ...);      /* in ra UART1 + UART6 */
void    T_Print1(const char *fmt, ...);     /* chỉ in ra UART1 */
int     T_GetKey(void);                     /* -1 nếu chưa có phím; đọc UART1 và UART6 */
int     T_GetKey1(void);                    /* chỉ đọc UART1 */
bool    T_IsQuit(int key);                  /* 'q', 'Q' hoặc ESC */
bool    T_DelayOrQuit(uint32_t ms);         /* chờ ms, trả true nếu người dùng bấm q */
void    T_Leds(uint8_t mask);
bool    T_PinLow(void *port, uint16_t pin);
void    T_EncReset(void);
void    T_EncRead(int32_t *left, int32_t *right);   /* số xung THÔ (chưa nhân dấu) */
void    T_XshutAll(bool on);
void    T_Xshut(uint8_t i, bool on);

/* ---------- Các bài test ---------- */
void Test_SelfCheck(void);      /* 0 */
void Test_Gpio(void);           /* 1 */
void Test_Ir(void);             /* 2 */
void Test_Encoder(void);        /* 3 */
void Test_Motor(void);          /* 4 */
void Test_I2cScan(void);        /* 5 */
void Test_Mpu6050(void);        /* 6 */
void Test_Tof(void);            /* 7 */
void Test_Bluetooth(void);      /* 8 */
void Test_Power(void);          /* 9: sut ap nguon khi motor + cam bien chay */

extern uint16_t t_ir_raw[4];    /* buffer DMA ADC của bộ test */

#endif
