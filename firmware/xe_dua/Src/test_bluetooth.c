/**
 * @file    test_bluetooth.c
 * @brief   Test 8: HC-06 trên USART6. Lệnh test gõ từ UART1 (J9); dữ liệu từ điện thoại hiện lên UART1.
 */
#include "main.h"
#include "test_app.h"
#include <string.h>

extern UART_HandleTypeDef huart6;

static int bt_rx(void)
{
    uint32_t sr = huart6.Instance->SR;
    if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) { (void)huart6.Instance->DR; return -1; }
    if (sr & USART_SR_RXNE) return (int)(huart6.Instance->DR & 0xFF);
    return -1;
}

static void bt_send(const char *s)
{
    HAL_UART_Transmit(&huart6, (uint8_t *)s, (uint16_t)strlen(s), 300);
}

/* Gửi lệnh AT, gom trả lời trong wait_ms, in ra UART1 */
static void at_cmd(const char *cmd, uint32_t wait_ms)
{
    char rep[64];
    int n = 0;
    while (bt_rx() >= 0) { }                         /* xả dữ liệu cũ */
    bt_send(cmd);
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < wait_ms && n < (int)sizeof(rep) - 1) {
        int c = bt_rx();
        if (c >= 0) rep[n++] = (char)c;
    }
    rep[n] = 0;
    T_Print1("  gui \"%s\" -> tra loi: \"%s\"%s\r\n", cmd[0] ? cmd : "", rep, n ? "" : " (KHONG CO)");
}

static void set_mcu_baud(uint32_t baud)
{
    HAL_UART_DeInit(&huart6);
    huart6.Init.BaudRate = baud;
    HAL_UART_Init(&huart6);
    T_Print1("  USART6 cua STM32 = %lu baud\r\n", (unsigned long)baud);
}

void Test_Bluetooth(void)
{
    T_Print1("\r\n--- TEST BLUETOOTH HC-06 (USART6: PC6=TX, PC7=RX) --- baud hien tai %lu\r\n"
             "Ket noi dien thoai voi HC-06 (PIN 1234), mo app Serial Bluetooth Terminal.\r\n"
             "  - Moi giay STM32 gui \"ping N\" sang dien thoai.\r\n"
             "  - Ky tu dien thoai gui sang se hien o day (va duoc gui nguoc lai).\r\n"
             "Lenh (go tren terminal UART1):\r\n"
             "  a = gui AT (CHI KHI CHUA KET NOI dien thoai, den HC-06 nhay nhanh)\r\n"
             "  b = doi HC-06 sang 115200 (AT+BAUD8) roi doi STM32 theo\r\n"
             "  9 / 1 = doi rieng STM32 sang 9600 / 115200 (thu baud)\r\n"
             "  q = thoat\r\n", (unsigned long)huart6.Init.BaudRate);

    uint32_t t_ping = 0, n_ping = 0;
    for (;;) {
        int k = T_GetKey1();
        if (T_IsQuit(k)) return;
        if (k == 'a') {
            at_cmd("AT", 1500);
            at_cmd("AT\r\n", 1500);                 /* firmware HC-06 mới cần CRLF */
            at_cmd("AT+VERSION", 1500);
        } else if (k == 'b') {
            at_cmd("AT+BAUD8", 1500);
            at_cmd("AT+BAUD8\r\n", 1500);
            set_mcu_baud(115200);
            at_cmd("AT", 1500);
            T_Print1("  Neu thay OK o 115200: nho doi USART6 Baud Rate = 115200 trong CubeMX.\r\n");
        } else if (k == '9') {
            set_mcu_baud(9600);
        } else if (k == '1') {
            set_mcu_baud(115200);
        }

        int c = bt_rx();
        if (c >= 0) {
            if (c >= 32 && c < 127) T_Print1("[BT nhan] '%c' (0x%02X)\r\n", c, c);
            else                    T_Print1("[BT nhan] 0x%02X\r\n", c);
            char e[2] = { (char)c, 0 };
            bt_send(e);                              /* echo */
        }

        if (HAL_GetTick() - t_ping >= 1000u) {
            t_ping = HAL_GetTick();
            char s[24];
            n_ping++;
            int len = 0;
            /* "ping N\r\n" không dùng printf để khỏi đụng buffer chung */
            memcpy(s, "ping ", 5); len = 5;
            char num[11]; int m = 0; uint32_t v = n_ping;
            do { num[m++] = (char)('0' + v % 10u); v /= 10u; } while (v && m < 10);
            while (m) s[len++] = num[--m];
            s[len++] = '\r'; s[len++] = '\n'; s[len] = 0;
            bt_send(s);
        }
    }
}
