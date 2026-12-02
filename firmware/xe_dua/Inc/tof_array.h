#ifndef TOF_ARRAY_H
#define TOF_ARRAY_H

#include <stdint.h>
#include <stdbool.h>
#include "map_data.h"       /* NUM_TOF */

/* Bật lần lượt 5 cảm biến qua XSHUT, gán địa chỉ 0x30..0x34, khởi tạo, đo liên tục.
 * Trả về bitmask cảm biến khởi tạo thành công (bit i = ToF i). */
uint8_t TofArray_InitAll(void);

/* Gọi liên tục trong vòng lặp chính. Mỗi lần kiểm tra 1 cảm biến (xoay vòng).
 * Có mẫu mới -> trả true, *idx = chỉ số cảm biến, *dist_m = khoảng cách (m). */
bool TofArray_Poll(uint8_t *idx, float *dist_m);

/* Bitmask cảm biến đang hoạt động */
uint8_t TofArray_OkMask(void);

#endif
