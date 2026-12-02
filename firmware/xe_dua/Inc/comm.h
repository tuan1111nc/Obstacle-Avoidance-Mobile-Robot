#ifndef COMM_H
#define COMM_H

#include <stdint.h>
#include <stdbool.h>

/* Giao thức lái tay:
 *   0 = bàn phím WASD: W tiến, S lùi, A quay trái, D quay phải, X dừng
 *   1 = app Android "Bluetooth RC Controller": F,B,L,R,G,I,H,J, S = dừng
 * Với cả hai, phải gửi lặp lại (giữ phím) – mất lệnh quá BT_TIMEOUT_MS thì xe dừng. */
#define BT_PROTOCOL     0

void Comm_Init(void);                               /* bắt đầu nhận UART6 bằng ngắt */
void Comm_GetManual(float *v, float *w);            /* lệnh lái tay (0 nếu hết hạn) */
void Comm_Print(const char *s);                     /* gửi không chặn ra UART1 + UART6 (bận thì bỏ) */
void Comm_PrintWait(const char *s);                 /* chờ UART rảnh (tối đa 300 ms) rồi gửi – chỉ dùng lúc khởi động/test */
bool Comm_TelemetryEnabled(void);                   /* bật/tắt bằng phím 'T' */
bool Comm_TxReady(void);                            /* cả 2 UART rảnh (gửi bây giờ thì không bị bỏ dòng) */
int8_t Comm_TakeSpeedAck(void);                     /* kết quả lệnh tốc độ gần nhất: -1 chưa có, 0 bị từ chối, 1 đã nhận */

#endif
