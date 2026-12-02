#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include <stdbool.h>

/* Khởi tạo: thoát sleep, DLPF ~42 Hz, 500 Hz, thang ±500 dps.
 * who_am_i (có thể NULL) nhận giá trị thanh ghi 0x75. Trả true nếu OK. */
bool MPU6050_Init(uint8_t *who_am_i);

/* Đọc vận tốc góc trục Z (rad/s). Trả false nếu lỗi I2C. */
bool MPU6050_ReadGyroZ(float *rad_s);

#endif
