/**
 * @file    comm.c
 * @brief   Bluetooth HC-06 (USART6): nhận lệnh lái tay, gửi log. USART1: log debug.
 *          Gửi bằng ngắt (không chặn) – nếu UART đang bận thì bỏ dòng log đó.
 */
#include "main.h"
#include "comm.h"
#include "robot_config.h"
#include "robot_core.h"
#include <string.h>

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart6;

#define V_FWD   0.20f
#define V_BACK  0.15f
#define W_TURN  2.5f
#define TX_LEN  200

static uint8_t           rx_byte;
static volatile float    man_v, man_w;
static volatile uint32_t last_cmd_ms;
static volatile bool     telemetry_on = true;
static char              tx1[TX_LEN], tx6[TX_LEN];

void Comm_Init(void)
{
    last_cmd_ms = 0;
    man_v = man_w = 0.0f;
    HAL_UART_Receive_IT(&huart6, &rx_byte, 1);
}

static volatile int8_t   speed_ack = -1;        /* -1 = chưa có lệnh; 0 = bị từ chối (đang chạy); 1 = đã nhận */

/* Lệnh tốc độ (2 chữ số = cm/s), chỉ có tác dụng khi xe đang chờ / về đích / lái tay:
 *   'V' + 2 số: ô 4/5 = giá trị, tuyến chung giữ tỉ lệ (vd "V18" = 0.18 m/s)
 *   'C' + 2 số: CHỈ tuyến chung (ô 1-3)      'N' + 2 số: CHỈ ô 4/5
 *   '+' / '-' : tăng / giảm 1 cm/s (như V). */
static int8_t v_digits = -1;                     /* -1 = không đang đọc lệnh; 0..1 = số chữ số đã nhận */
static uint8_t v_val;
static char v_cmd;                               /* 'V', 'C' hoặc 'N' */

static void speed_set(float v) { speed_ack = RobotCore_SetSpeed(v) ? 1 : 0; }

static void handle_byte(uint8_t c)
{
    float v = 0.0f, w = 0.0f;
    if (v_digits >= 0) {
        if (c >= '0' && c <= '9') {
            v_val = (uint8_t)(v_val * 10u + (uint8_t)(c - '0'));
            if (++v_digits == 2) {
                float s = v_val * 0.01f;
                bool ok = (v_cmd == 'C') ? RobotCore_SetSpeedCommon(s) :
                          (v_cmd == 'N') ? RobotCore_SetSpeedBranch(s) : RobotCore_SetSpeed(s);
                speed_ack = ok ? 1 : 0;
                v_digits = -1;
            }
            return;
        }
        v_digits = -1;                           /* ký tự lạ: bỏ lệnh, xử lý ký tự như bình thường */
    }
    if (c == 'V' || c == 'v') { v_cmd = 'V'; v_digits = 0; v_val = 0; return; }
    if (c == 'C' || c == 'c') { v_cmd = 'C'; v_digits = 0; v_val = 0; return; }
    if (c == 'N' || c == 'n') { v_cmd = 'N'; v_digits = 0; v_val = 0; return; }
    if (c == '+' || c == '-') {
        speed_set(RobotCore_GetSpeed() + (c == '+' ? 0.01f : -0.01f));
        return;
    }
    if (c == 'T' || c == 't') { telemetry_on = !telemetry_on; return; }
#if BT_PROTOCOL == 0
    switch (c) {
    case 'W': case 'w': v =  V_FWD;  break;
    case 'S': case 's': v = -V_BACK; break;
    case 'A': case 'a': w =  W_TURN; break;
    case 'D': case 'd': w = -W_TURN; break;
    case 'Q': case 'q': v =  V_FWD; w =  W_TURN * 0.5f; break;
    case 'E': case 'e': v =  V_FWD; w = -W_TURN * 0.5f; break;
    case 'X': case 'x': break;
    default: return;                    /* bỏ qua \r \n và ký tự lạ */
    }
#else
    switch (c) {
    case 'F': v =  V_FWD;  break;
    case 'B': v = -V_BACK; break;
    case 'L': w =  W_TURN; break;
    case 'R': w = -W_TURN; break;
    case 'G': v =  V_FWD;  w =  W_TURN * 0.5f; break;
    case 'I': v =  V_FWD;  w = -W_TURN * 0.5f; break;
    case 'H': v = -V_BACK; w = -W_TURN * 0.5f; break;
    case 'J': v = -V_BACK; w =  W_TURN * 0.5f; break;
    case 'S': break;
    default: return;
    }
#endif
    man_v = v;
    man_w = w;
    last_cmd_ms = HAL_GetTick();
}

void Comm_GetManual(float *v, float *w)
{
    if ((HAL_GetTick() - last_cmd_ms) > BT_TIMEOUT_MS) {
        *v = 0.0f; *w = 0.0f;
    } else {
        *v = man_v; *w = man_w;
    }
}

bool Comm_TelemetryEnabled(void)
{
    return telemetry_on;
}

int8_t Comm_TakeSpeedAck(void)
{
    int8_t a = speed_ack;
    speed_ack = -1;
    return a;
}

bool Comm_TxReady(void)
{
    return huart1.gState == HAL_UART_STATE_READY && huart6.gState == HAL_UART_STATE_READY;
}

void Comm_Print(const char *s)
{
    size_t n = strlen(s);
    if (n >= TX_LEN) n = TX_LEN - 1;
    if (huart1.gState == HAL_UART_STATE_READY) {
        memcpy(tx1, s, n);
        HAL_UART_Transmit_IT(&huart1, (uint8_t *)tx1, (uint16_t)n);
    }
    if (huart6.gState == HAL_UART_STATE_READY) {
        memcpy(tx6, s, n);
        HAL_UART_Transmit_IT(&huart6, (uint8_t *)tx6, (uint16_t)n);
    }
}

void Comm_PrintWait(const char *s)
{
    uint32_t t0 = HAL_GetTick();
    while ((huart1.gState != HAL_UART_STATE_READY || huart6.gState != HAL_UART_STATE_READY) &&
           (HAL_GetTick() - t0) < 300u) {
    }
    Comm_Print(s);
}

/* ---------- Callback HAL (tên cố định, HAL tự gọi) ---------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6) {
        handle_byte(rx_byte);
        HAL_UART_Receive_IT(&huart6, &rx_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6) {
        /* Lỗi overrun/noise -> xoá cờ và nhận lại, nếu không UART6 sẽ "chết" */
        __HAL_UART_CLEAR_OREFLAG(huart);
        HAL_UART_Receive_IT(&huart6, &rx_byte, 1);
    }
}
