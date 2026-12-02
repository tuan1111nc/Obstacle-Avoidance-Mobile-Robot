/**
 * @file    robot_core.h
 * @brief   Lõi thuật toán (C thuần, KHÔNG dùng HAL): EKF, raycast, dẫn đường,
 *          máy trạng thái nhiệm vụ, PI bánh xe. Chạy trong ngắt TIM5 1 kHz.
 */
#ifndef ROBOT_CORE_H
#define ROBOT_CORE_H

#include <stdint.h>
#include <stdbool.h>
#include "map_data.h"

/* Dữ liệu đầu vào mỗi 1 ms (Port -> Core) */
typedef struct {
    int32_t  enc_left_ticks;            /* tổng xung tích luỹ, đã nhân dấu */
    int32_t  enc_right_ticks;
    float    gyro_z_rad_s;              /* mẫu gyro mới nhất (rad/s), CHƯA trừ bias */
    float    tof_m[NUM_TOF];            /* mẫu ToF mới nhất (m) */
    uint32_t tof_seq[NUM_TOF];          /* tăng 1 mỗi khi có mẫu mới */
    uint16_t ir_adc[4];
    bool     btn_start;                 /* true = đang nhấn */
    bool     auto_mode;                 /* true = tự hành, false = lái tay */
    uint8_t  dip;
    float    manual_v;                  /* lệnh lái tay (đã = 0 nếu mất Bluetooth) */
    float    manual_w;
    uint8_t  gyro_fail;                 /* 1 = quá GYRO_FAIL_MS không đọc được gyro (I2C lỗi): giá trị gyro là số CŨ */
} SensorFrame_t;

/* Lệnh đầu ra (Core -> Port) */
typedef struct {
    int16_t  pwm_left;                  /* -PWM_MAX_DUTY..+PWM_MAX_DUTY, dương = tiến */
    int16_t  pwm_right;
    uint8_t  led_mask;                  /* bit0..3 = LED0..LED3 */
} ActuatorCmd_t;

typedef enum {
    ST_MANUAL = 0,      /* lái tay (lượt 1) */
    ST_IDLE,            /* tự hành: chờ nút START, đồng thời đo bias gyro */
    ST_RUN_COMMON,      /* chạy tuyến chung tới Q */
    ST_OBSERVE,         /* tại Q: xoay quét, chọn nhánh */
    ST_RUN_BRANCH,      /* chạy nhánh về đích */
    ST_LIFTED,          /* bị nhấc xe: tắt motor, chờ đặt lại + START */
    ST_FINISH,          /* đã qua vạch đích */
    ST_REPLAN,          /* lớp 2: dừng, chờ vòng lặp chính lập lại đường né vật lạ */
    ST_STUCK,           /* lớp 2: không tìm được đường -> chờ người chỉnh xe */
    ST_PAIR_LOOK        /* PAIR_MODE: dừng ở P nhìn vị trí 4/1 để chọn G/X/Y */
} MissionState_t;

/* Ảnh chụp trạng thái để in log */
typedef struct {
    MissionState_t state;
    float    x, y, theta;
    float    sxx, syy, sth;             /* độ lệch chuẩn ước lượng */
    float    vL, vR;
    float    gyro_bias;
    uint32_t gyro_cal_ms;
    uint8_t  wp_idx, route_len;
    int8_t   last_line;
    int8_t   branch;
    float    scan_J[NUM_RANDOM_POS];
    uint8_t  scan_n;
    uint32_t tof_accepted, tof_rejected;
    float    tof_last[NUM_TOF];
    int16_t  pwm_left, pwm_right;
    Pose2D_t resume_pose;               /* nơi cần đặt xe khi chỉnh xe */
    bool     branch_confident;          /* kết quả quét tại Q có chắc chắn không */
    uint8_t  n_occupied;                /* số ô vật lạ lớp 2 đã phát hiện */
    uint8_t  n_replans;                 /* số lần đã lập lại đường */
    int8_t   route_id;                  /* đường đang đi: -1 = tuyến lập sẵn, 0..4 = tuyến cố định G/B/R/Y/X, 5 = A* (ROUTE_ASTAR) */
    bool     odo_test;                  /* đang chạy chế độ test odometry (DIP bit1) */
    bool     odo_full;                  /* bit1+bit2: chạy full tới đích chỉ bằng odometry + gyro */
    bool     q_scan;                    /* lượt này có dừng quét ở Q không */
    float    press_dth;                 /* góc xe bị xoay do tay bấm nút (rad), đã bù vào hướng */
    float    v_set;                     /* m/s: tốc độ trần đang dùng (đặt qua Bluetooth lúc chờ) */
    uint32_t run_ms;                    /* ms từ lúc xe bắt đầu chạy tới khi về đích (giữ số sau khi về đích) */
    bool     run_active;                /* đang đếm giờ lượt chạy */
    float    gyro_rate;                 /* rad/s: tốc độ quay theo gyro, đã trừ bias, nhân dấu/hệ số */
    int8_t   pair_route;                /* PAIR_MODE: -1 chưa quyết, 0 = G, 3 = Y, 4 = X */
    uint8_t  pair_occ[4];               /* số phiếu "có vật" ở vị trí 1..4 */
    uint8_t  pair_free[4];              /* số phiếu "trống" ở vị trí 1..4 */
} RobotTelemetry_t;

void  RobotCore_Init(void);
void  RobotCore_Step_1ms(const SensorFrame_t *in, ActuatorCmd_t *out);
void  RobotCore_GetTelemetry(RobotTelemetry_t *t);

/* Gọi liên tục trong VÒNG LẶP CHÍNH: chạy việc nặng (lập lại đường A*) khi ngắt yêu cầu. */
void  RobotCore_Background(void);

/* Đặt tốc độ trần (m/s), kẹp trong [V_SET_MIN, V_SET_MAX]. Chỉ nhận khi xe đang CHỜ / VỀ ĐÍCH / LÁI TAY.
 * Trả về false nếu đang chạy (không đổi). Mất khi reset (quay về V_MAX trong robot_config.h). */
bool  RobotCore_SetSpeed(float v);         /* ô 4/5 = v, tuyến chung giữ tỉ lệ đang dùng (lệnh V..) */
float RobotCore_GetSpeed(void);            /* tốc độ ô 4/5 (và đoạn vào Q) */
bool  RobotCore_SetSpeedCommon(float v);   /* chỉ tuyến chung (ô 1-3, chỉ có khối tĩnh) (lệnh C..) */
bool  RobotCore_SetSpeedBranch(float v);   /* chỉ ô 4/5 (lệnh N..) */
float RobotCore_GetSpeedCommon(void);

/* Chép tuyến đường hiện tại (cho log / mô phỏng). Trả số điểm. */
uint8_t RobotCore_GetRoute(Point2D_t *dst, uint8_t max);

/* Khoảng cách dự đoán của ToF thứ s tại tư thế (x, y, th);
 * random_idx = -1 (không có vật ngẫu nhiên) hoặc 0..3. Dùng được cả để test. */
float RobotCore_Raycast(float x, float y, float th, uint8_t s, int8_t random_idx);

#endif /* ROBOT_CORE_H */
