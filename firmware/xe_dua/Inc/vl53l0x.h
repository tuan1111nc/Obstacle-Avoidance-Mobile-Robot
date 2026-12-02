/**
 * @file    vl53l0x.h
 * @brief   Driver VL53L0X tối giản (không cần ST API), viết theo trình tự khởi tạo
 *          của ST API (DataInit, StaticInit, RefSpad, RefCalibration) như thư viện
 *          Pololu vl53l0x-arduino, port sang STM32 HAL.
 */
#ifndef VL53L0X_H
#define VL53L0X_H

#include <stdint.h>
#include <stdbool.h>

#define VL53L0X_DEFAULT_ADDR7   0x29

typedef struct {
    uint8_t  addr8;             /* địa chỉ 8-bit (7-bit << 1) dùng cho HAL */
    uint8_t  stop_variable;
    uint32_t budget_us;
    bool     ok;
    uint8_t  last_status;       /* DeviceRangeStatus mẫu cuối ((RESULT_RANGE_STATUS >> 3) & 0x0F), 11 = hợp lệ */
    uint16_t n_invalid;         /* số mẫu ngắn bị bỏ vì status != 11 */
} VL53L0X_t;

/* 29/11: số đo ngắn (< 8000 mm) mà status != 11 (range complete) thì trả 0 = mẫu lỗi (lõi bỏ qua).
 * Log 28/11: ToF3 đọc 7 mm, 32 mm ở chỗ trống -> dừng gấp + vật ảo. Số đo ngoài tầm (8190/8191) giữ nguyên
 * vì lõi dùng nó để xoá vật ảo. Đặt 0 để tắt (nếu xe thật bỗng thấy acc= giảm hẳn / không thấy vật). */
#ifndef VL53L0X_CHECK_STATUS
#define VL53L0X_CHECK_STATUS    1
#endif
#define VL53L0X_STATUS_VALID    11u

/* Đổi địa chỉ I2C (7-bit). Cảm biến phải đang ở địa chỉ dev->addr8. */
bool VL53L0X_SetAddress(VL53L0X_t *dev, uint8_t new_addr7);

/* Khởi tạo đầy đủ (gọi sau khi đã đặt địa chỉ). */
bool VL53L0X_Init(VL53L0X_t *dev);

/* Đặt thời gian đo một lần (us), mặc định ~33000. Tối thiểu ~20000. */
bool VL53L0X_SetTimingBudget(VL53L0X_t *dev, uint32_t budget_us);

/* Bắt đầu đo liên tục (back-to-back). */
bool VL53L0X_StartContinuous(VL53L0X_t *dev);

/* Không chặn: *ready = true nếu đã có kết quả mới. */
bool VL53L0X_DataReady(VL53L0X_t *dev, bool *ready);

/* Đọc kết quả (mm) và xoá cờ ngắt. Gọi khi DataReady = true.
 * Giá trị >= 8190 nghĩa là ngoài tầm đo. */
bool VL53L0X_ReadRangeMM(VL53L0X_t *dev, uint16_t *mm);

/* Đọc Model ID (thanh ghi 0xC0, chuẩn = 0xEE). */
bool VL53L0X_ReadModelId(VL53L0X_t *dev, uint8_t *id);

#endif
