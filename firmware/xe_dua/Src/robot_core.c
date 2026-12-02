/**
 * @file    robot_core.c
 * @brief   Lõi thuật toán chạy trong ngắt 1 kHz. Không gọi HAL, không chờ (delay).
 *
 * Mỗi 1 ms   : tính vận tốc bánh (cửa sổ 10 ms), tích phân gyro, xử lý mẫu ToF mới,
 *              phát hiện nhấc xe, lái tay, PI bánh xe -> PWM.
 * Mỗi 5 ms   : EKF predict (odometry), theo dõi vạch chia phần, máy trạng thái,
 *              dẫn đường (xoay tại chỗ / đi thẳng bám đoạn).
 */
#include "robot_core.h"
#include "robot_config.h"
#include "obstacle_avoid.h"
#include <math.h>
#include <string.h>
#include <stddef.h>

#define NAV_DT          0.005f
#define MAX_ROUTE       (40)

/* ============================== BIẾN TRẠNG THÁI ============================== */
static uint32_t       tick_ms;
/* Tốc độ trần lúc chạy: KHÔNG đặt lại trong RobotCore_Init để giữ giá trị đã chỉnh qua Bluetooth */
static float          v_max_rt  = V_MAX;
static float box_dist(float x, float y, const Box2D_t *b);   /* định nghĩa phía dưới (dùng ở motion_step) */
static float          v_fast_rt = V_FAST;
static uint32_t       run_t0, run_ms;             /* đồng hồ lượt chạy */
static bool           run_active;
static float          gyro_rate_last;
static bool           first_frame;
static MissionState_t state;
static bool           prev_btn;
static bool           prev_auto;

/* Vận tốc bánh */
static int32_t encL_hist[VEL_WINDOW_MS], encR_hist[VEL_WINDOW_MS];
static uint8_t hist_idx;
static float   vL_meas, vR_meas;
static float   integ_L, integ_R;

/* Gyro */
static float    gyro_bias;
static uint32_t gyro_cal_ms;
static float    dth_acc;            /* góc tích phân từ gyro, cộng dồn trong 5 ms */

/* Odometry */
static int32_t odoL_prev, odoR_prev;

/* EKF: X = [x, y, theta], P = hiệp phương sai */
static const float TOF_OFFSET_M[NUM_TOF] = TOF_OFFSET_INIT;
static float    X[3];
static float    P[3][3];
static int8_t   ekf_random_idx;     /* vật ngẫu nhiên đã biết (sau Q) để raycast */
static uint32_t tof_seq_seen[NUM_TOF];
static float    tof_last[NUM_TOF];
static uint32_t n_acc, n_rej;
static uint8_t  common_end;         /* số điểm tuyến chung trong route[] (sau đó là nhánh nối sẵn) */
static int8_t   route_id = -1;      /* -1 tuyến lập sẵn, 0..NUM_CORRIDORS-1 = G/B/R/Y/X (tuyến cố định), ROUTE_ASTAR = A* */
static volatile int8_t plan_route_id; /* kết quả lập đường ở vòng lặp chính */

/* Lệnh vận tốc */
static float target_v, target_w;    /* do dẫn đường đặt */
#if IR_EDGE_ENABLE
static uint16_t edge_slow_ms;
#endif
static float cmd_v, cmd_w;          /* sau giới hạn gia tốc */

/* Tuyến đường */
static Point2D_t route[MAX_ROUTE];
static uint8_t   route_len;
static uint8_t   wp_idx;            /* đang đi tới route[wp_idx] */
static bool      rotating;
static uint8_t   rot_hold;
static uint16_t  rot_steps;          /* số chu kỳ 5 ms liên tục đang xoay mà chưa tới hướng */
static bool      rot_timeout;        /* xoay quá ROT_TIMEOUT_MS: gyro có thể đã chết -> dừng */
static bool      gyro_suspect;       /* encoder thấy xe quay mà gyro không thấy: KHÔNG tự thử lại, chờ người */
static float     rot_enc_acc, rot_gyr_acc;   /* góc quay theo encoder / theo gyro trong lần xoay hiện tại */
static Point2D_t seg_a;             /* điểm đầu đoạn đang bám (chốt khi xoay xong) */
static int8_t    branch;
static int8_t    last_line;
static Pose2D_t  resume_pose;
static MissionState_t state_before_lift;

/* An toàn */
static uint16_t lift_cnt;

/* Quét tại Q */
static uint8_t  scan_i;
static bool     scan_collecting;
static uint32_t scan_t0;
static float    scan_J[NUM_RANDOM_POS];
static uint8_t  scan_n;
static bool     branch_confident;

/* Lớp 2: né vật không biết trước. Lập đường chạy ở vòng lặp chính (RobotCore_Background). */
static volatile uint8_t   replan_req;       /* ngắt -> nền: hãy lập đường */
static volatile uint8_t   replan_res;       /* nền -> ngắt: 1 = xong, 2 = thất bại */
static volatile Point2D_t plan_buf[OA_MAX_WP];
static volatile uint8_t   plan_n;
static volatile float     plan_sx, plan_sy;    /* 29/11: volatile (ngắt ghi, nền đọc) để build -O2 không đổi thứ tự ghi */
static volatile int8_t    plan_extra;
static uint8_t            n_replans;
static bool               emergency;
static float              omega_now;                /* tốc độ xoay đo bằng gyro (rad/s) */
static float              oa_last_x[NUM_TOF], oa_last_y[NUM_TOF], oa_last_th[NUM_TOF];
static uint8_t            close_cnt[NUM_TOF];
static uint16_t           stuck_ms;
static uint8_t            stuck_retries;
static MissionState_t     state_before_stuck;
static MissionState_t     replan_from;              /* trạng thái lúc yêu cầu lập đường */
static bool               q_scan;                   /* lượt này có dừng quét ở Q (chốt lúc bấm START) */
#if PAIR_MODE
static const float        PAIR_POS[4][2] = PAIR_POS_CM;
static uint8_t            pair_occ[4], pair_free[4];
static int8_t             pair_route = -1;
static uint32_t           pair_t0;
static uint8_t            pair_look_cnt[NUM_TOF];
#endif

/* Nút START: bấm xong -> đếm START_ARM_MS cho tay rời xe -> mới chạy.
 * Gyro đo góc xe bị xoay do ngón tay từ lúc ấn tới lúc chạy (press_dth) rồi bù vào hướng ban đầu. */
static bool               start_req;                /* đã bấm ở IDLE, chờ gyro sẵn sàng */
static bool               arming;
static uint16_t           arm_ms;
static float              press_dth;
static float              last_press_dth;           /* để in log */

/* 28/11: bias gyro DÙNG ĐỂ CHẠY đo SAU khi bấm START (tay đã rời xe, xe đặt xong), không phải lúc reset/bật nguồn.
 * Trình tự: bấm-nhả START -> START_ARM_MS bỏ tay (D5 nháy) -> START_CAL_MS đo bias (D1 sáng, xe phải đứng yên) -> chạy. */
static bool               start_cal;
static void arm_begin(void) { arming = true; arm_ms = START_ARM_MS; }
static void arm_cancel(void) { arming = false; arm_ms = 0; start_req = false; start_cal = false; }
/* Gọi mỗi nhịp 5 ms. Trả true đúng 1 lần khi đếm xong. */
static bool arm_done(void)
{
    if (!arming) return false;
    if (arm_ms > 5u) { arm_ms = (uint16_t)(arm_ms - 5u); return false; }
    arming = false;
    arm_ms = 0;
    return true;
}

/* TEST ODOMETRY: DIP bit1 = ON lúc bấm START -> chỉ dùng encoder + gyro (không EKF-ToF,
 * không lớp 2), chạy hết tuyến chung rồi DỪNG tại Q để đo sai số bằng thước. */
static uint8_t            cur_dip;
static bool               odo_test;
static bool               odo_full;          /* bit1+bit2: chạy full, không dừng ở Q */

static void request_replan(void);
#if PAIR_MODE
static void pair_vote(float ox, float oy, float ca, float sa, float z, float pred);
#endif

/* ============================== TIỆN ÍCH ============================== */
static float wrap_pi(float a)
{
    while (a >  PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* Tăng độ lớn thì bị giới hạn tốc độ thay đổi; giảm độ lớn (phanh) thì cho ngay. */
static float slew(float cur, float tgt, float max_step)
{
    if (fabsf(tgt) <= fabsf(cur) && (tgt * cur) >= 0.0f) return tgt;
    float d = tgt - cur;
    if (d >  max_step) d =  max_step;
    if (d < -max_step) d = -max_step;
    return cur + d;
}

/* ============================== RAYCAST ============================== */
/* Khoảng cách từ (ox,oy) theo hướng (dx,dy) tới hộp b (thuật toán slab). */
static float ray_box(float ox, float oy, float dx, float dy, const Box2D_t *b)
{
    float tmin = 0.0f, tmax = RAY_MAX_RANGE;

    if (fabsf(dx) < 1e-6f) {
        if (ox < b->x_min || ox > b->x_max) return RAY_MAX_RANGE;
    } else {
        float t1 = (b->x_min - ox) / dx, t2 = (b->x_max - ox) / dx;
        if (t1 > t2) { float t = t1; t1 = t2; t2 = t; }
        if (t1 > tmin) tmin = t1;
        if (t2 < tmax) tmax = t2;
        if (tmin > tmax) return RAY_MAX_RANGE;
    }
    if (fabsf(dy) < 1e-6f) {
        if (oy < b->y_min || oy > b->y_max) return RAY_MAX_RANGE;
    } else {
        float t1 = (b->y_min - oy) / dy, t2 = (b->y_max - oy) / dy;
        if (t1 > t2) { float t = t1; t1 = t2; t2 = t; }
        if (t1 > tmin) tmin = t1;
        if (t2 < tmax) tmax = t2;
        if (tmin > tmax) return RAY_MAX_RANGE;
    }
    return (tmin > 0.0f) ? tmin : RAY_MAX_RANGE;
}

static float ray_map(float ox, float oy, float ang, int8_t rnd)
{
    float dx = cosf(ang), dy = sinf(ang);
    float d = RAY_MAX_RANGE;
    for (uint8_t i = 0; i < MAP_NUM_STATIC; i++) {
        float t = ray_box(ox, oy, dx, dy, &MAP_STATIC_OBS[i]);
        if (t < d) d = t;
    }
    if (rnd >= 0 && rnd < NUM_RANDOM_POS) {
        float t = ray_box(ox, oy, dx, dy, &MAP_RANDOM_OBS[rnd]);
        if (t < d) d = t;
    }
    return d;
}

float RobotCore_Raycast(float x, float y, float th, uint8_t s, int8_t random_idx)
{
    const TofMount_t *m = &TOF_MOUNT[s];
    float c = cosf(th), sn = sinf(th);
    float ox = x + m->lx * c - m->ly * sn;
    float oy = y + m->lx * sn + m->ly * c;
    float a  = th + m->alpha;
#if TOF_NUM_RAYS == 3
    float d0 = ray_map(ox, oy, a, random_idx);
    float d1 = ray_map(ox, oy, a - TOF_RAY_SPREAD, random_idx);
    float d2 = ray_map(ox, oy, a + TOF_RAY_SPREAD, random_idx);
    return fminf(d0, fminf(d1, d2));
#else
    return ray_map(ox, oy, a, random_idx);
#endif
}

/* ============================== EKF ============================== */
static void ekf_reset(float x, float y, float th)
{
    X[0] = x; X[1] = y; X[2] = wrap_pi(th);
    memset(P, 0, sizeof(P));
    P[0][0] = EKF_P0_XY;
    P[1][1] = EKF_P0_XY;
    P[2][2] = EKF_P0_TH;
}

static void ekf_predict(float ds, float dth)
{
    float thm = X[2] + 0.5f * dth;
    float c = cosf(thm), s = sinf(thm);

    X[0] += ds * c;
    X[1] += ds * s;
    X[2]  = wrap_pi(X[2] + dth);

    /* P = F P F^T + Q, F = [[1,0,-ds*s],[0,1,ds*c],[0,0,1]] */
    const float F[3][3] = {{1.0f, 0.0f, -ds * s}, {0.0f, 1.0f, ds * c}, {0.0f, 0.0f, 1.0f}};
    float FP[3][3], Pn[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            FP[i][j] = F[i][0] * P[0][j] + F[i][1] * P[1][j] + F[i][2] * P[2][j];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            Pn[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2];

    float qs  = EKF_ALPHA_S  * fabsf(ds);
    float qth = EKF_ALPHA_TH * fabsf(dth);
    Pn[0][0] += qs * qs + EKF_Q_XY0;
    Pn[1][1] += qs * qs + EKF_Q_XY0;
    Pn[2][2] += qth * qth + EKF_Q_TH0;
    memcpy(P, Pn, sizeof(P));
}

static void ekf_update_tof(uint8_t s, float z)
{
    if (z < TOF_Z_MIN || z > TOF_Z_MAX) return;

    float h0 = RobotCore_Raycast(X[0], X[1], X[2], s, ekf_random_idx);
    if (h0 >= TOF_PRED_MAX) return;

    float H[3];
    H[0] = (RobotCore_Raycast(X[0] + JAC_EPS_XY, X[1], X[2], s, ekf_random_idx) - h0) / JAC_EPS_XY;
    H[1] = (RobotCore_Raycast(X[0], X[1] + JAC_EPS_XY, X[2], s, ekf_random_idx) - h0) / JAC_EPS_XY;
    H[2] = (RobotCore_Raycast(X[0], X[1], X[2] + JAC_EPS_TH, s, ekf_random_idx) - h0) / JAC_EPS_TH;

    /* Tia đang nằm ở mép hộp -> đạo hàm số vô nghĩa -> bỏ */
    if (fabsf(H[0]) > H_XY_MAX || fabsf(H[1]) > H_XY_MAX || fabsf(H[2]) > H_TH_MAX) {
        n_rej++;
        return;
    }

    float nu = z - h0;
    float sz = TOF_SIGMA0 + TOF_SIGMA_K * z;
    float R  = sz * sz;

    float PHt[3];
    for (int i = 0; i < 3; i++)
        PHt[i] = P[i][0] * H[0] + P[i][1] * H[1] + P[i][2] * H[2];
    float S = H[0] * PHt[0] + H[1] * PHt[1] + H[2] * PHt[2] + R;

    if ((nu * nu) / S > TOF_GATE) {     /* cổng Mahalanobis */
        n_rej++;
        return;
    }

    float K[3] = { PHt[0] / S, PHt[1] / S, PHt[2] / S };
    X[0] += K[0] * nu;
    X[1] += K[1] * nu;
    X[2]  = wrap_pi(X[2] + K[2] * nu);

    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            P[i][j] -= K[i] * PHt[j];
    for (int i = 0; i < 3; i++)          /* giữ P đối xứng */
        for (int j = i + 1; j < 3; j++) {
            float m = 0.5f * (P[i][j] + P[j][i]);
            P[i][j] = m; P[j][i] = m;
        }
    n_acc++;
}

/* ============================== BÁNH XE ============================== */
static void wheel_velocity(int32_t encL, int32_t encR)
{
    int32_t dL = encL - encL_hist[hist_idx];    /* phần tử cũ nhất = VEL_WINDOW_MS ms trước */
    int32_t dR = encR - encR_hist[hist_idx];
    encL_hist[hist_idx] = encL;
    encR_hist[hist_idx] = encR;
    hist_idx = (uint8_t)((hist_idx + 1u) % VEL_WINDOW_MS);

    const float k = METERS_PER_TICK / ((float)VEL_WINDOW_MS * 0.001f);
    vL_meas = VEL_LPF_ALPHA * vL_meas + (1.0f - VEL_LPF_ALPHA) * ((float)dL * k);
    vR_meas = VEL_LPF_ALPHA * vR_meas + (1.0f - VEL_LPF_ALPHA) * ((float)dR * k);
}

static float wheel_pi(float vref, float v, float *integ)
{
    if (fabsf(vref) < WHEEL_VREF_ZERO) {
        *integ = 0.0f;
        return 0.0f;                    /* PWM 0 = phanh (slow decay) */
    }
    float e = vref - v;
    *integ = clampf(*integ + WHEEL_KI * e * 0.001f, -WHEEL_I_MAX, WHEEL_I_MAX);
    float u = ((vref > 0.0f) ? WHEEL_DEADZONE : -WHEEL_DEADZONE)
            + WHEEL_KFF * vref + WHEEL_KP * e + *integ;
    return clampf(u, -(float)PWM_MAX_DUTY, (float)PWM_MAX_DUTY);
}

static void stop_now(void)
{
    target_v = target_w = 0.0f;
    cmd_v = cmd_w = 0.0f;
    integ_L = integ_R = 0.0f;
}

/* ============================== GYRO BIAS ============================== */
/* Gọi mỗi 1 ms khi xe đứng yên chờ START. */
static void gyro_calibrate(float g)
{
    /* Đo lại sau START: bỏ mẫu rung ngay từ đầu (so với bias đã có lúc chờ), không đợi GYRO_CAL_MIN_MS */
    if ((gyro_cal_ms > GYRO_CAL_MIN_MS || start_cal) && fabsf(g - gyro_bias) > GYRO_STILL_RAD_S) {
        return;                         /* bị chạm/rung -> bỏ mẫu */
    }
    if (fabsf(vL_meas) > 0.01f || fabsf(vR_meas) > 0.01f) {
        return;                         /* bánh đang lăn */
    }
    if (gyro_cal_ms < GYRO_CAL_AVG_MS) {
        gyro_bias += (g - gyro_bias) / (float)(gyro_cal_ms + 1u);       /* trung bình cộng */
    } else {
        gyro_bias += (g - gyro_bias) * (0.001f / GYRO_CAL_TAU_S);         /* lọc mũ */
    }
    gyro_cal_ms++;
}

/* ============================== TUYẾN ĐƯỜNG ============================== */
static void route_load_common(void)
{
    route_len = 0;
    for (uint8_t i = 0; i < ROUTE_COMMON_LEN && route_len < MAX_ROUTE; i++)
        route[route_len++] = ROUTE_COMMON[i];
}

static void route_append_branch(int8_t k)
{
    /* Bỏ điểm đầu nhánh vì trùng Q (điểm cuối tuyến chung) */
    for (uint8_t i = 1; i < ROUTE_BRANCH_LEN[k] && route_len < MAX_ROUTE; i++)
        route[route_len++] = ROUTE_BRANCH[k][i];
}

static const float PEEK_OFF[PEEK_N] = PEEK_OFFSETS;
static uint8_t  peek_i;                 /* góc nhìn đang làm; PEEK_N = đã nhìn xong đoạn này */
static bool     peek_collecting;
static uint32_t peek_t0;
static float    backup_left;            /* còn phải lùi bao nhiêu (m) trước khi lập đường */
static uint32_t backup_t0;
static void     look_reset(void);

static bool rot_clear(float x, float y);

/* 28/11: cung bo góc có omega tiến sẵn (CORNER_FF). Lúc chuyển sang đoạn kế (còn t_corner tới đỉnh) bắt đầu 1 cung bán kính R,
 * quay phi; trong cung: hướng mong muốn = hướng đoạn cũ + (quãng đi / R), omega = v/R + K_H*(sai hướng so với cung). */
static float odo_s;
static bool  arc_on;
static float arc_psi0, arc_sgn, arc_R, arc_phi, arc_s0, arc_vcap;

static void begin_segment(uint8_t idx)
{
    arc_on = false;
    rot_steps = 0;
    peek_i = 0;
    peek_collecting = false;
    backup_left = 0.0f;
    wp_idx   = idx;
    rotating = true;
    rot_hold = 0;
    target_v = target_w = 0.0f;
}

/* ============================== DẪN ĐƯỜNG ============================== */
/* Xoay tại chỗ tới hướng 'heading'. Trả về true khi đã đứng đúng hướng đủ 50 ms. */
static bool rotate_to(float heading)
{
    float e = wrap_pi(heading - X[2]);
    target_v = 0.0f;
    if (fabsf(e) < ROT_TOL_RAD) {
        target_w = 0.0f;
        rot_steps = 0;
        if (rot_hold < 255u) rot_hold++;
        return rot_hold >= ROT_HOLD_STEPS;
    }
    rot_hold = 0;
    if (rot_steps < 0xFFFFu) rot_steps++;
    if (rot_steps >= ROT_TIMEOUT_MS / 5u) { rot_timeout = true; rot_steps = 0; }
    float w = clampf(K_ROT * e, -W_MAX, W_MAX);
    if (fabsf(w) < W_MIN_ROT) w = (w > 0.0f) ? W_MIN_ROT : -W_MIN_ROT;
    target_w = w;
    return false;
}

/* Đoạn sắp đi có cần nhìn trước không: chỉ trong ô 4/5 (nhánh, hoặc đoạn cuối vào Q), và đủ chỗ xoay */
static bool peeking(void)
{
#if PEEK_ENABLE && OA_ENABLE
    if (!rotating || peek_i >= PEEK_N || !q_scan || wp_idx >= route_len) return false;
    if (state != ST_RUN_BRANCH && !(state == ST_RUN_COMMON && wp_idx + 1u >= route_len)) return false;
    if (last_line >= (int8_t)NUM_SECTION_LINES - 2) return false;
    if (peek_collecting) return true;
    if (OA_DistOccupied(X[0], X[1]) < OA_ROT_CLEAR) return false;
    return rot_clear(X[0], X[1]);
#else
    return false;
#endif
}

static void peek_step(float psi)
{
    if (!peek_collecting) {
        if (rotate_to(wrap_pi(psi + PEEK_OFF[peek_i]))) {
            peek_collecting = true;
            peek_t0 = tick_ms;
            look_reset();
        }
        return;
    }
    target_v = target_w = 0.0f;
    if (tick_ms - peek_t0 >= SCAN_SETTLE_MS + SCAN_COLLECT_MS) {
        peek_collecting = false;
        peek_i++;
        rot_hold = 0;
    }
}

static void motion_step(void)
{
    if (wp_idx >= route_len) {
        target_v = target_w = 0.0f;
        return;
    }
    Point2D_t b = route[wp_idx];

    if (rotating) {
        float psi = atan2f(b.y - X[1], b.x - X[0]);
        if (peeking()) { peek_step(psi); return; }
#if CORNER_ENABLE
        /* Tuyến chung: lệch hướng ít (vd 18 độ lúc xuất phát) thì vừa đi vừa quay, không đứng xoay */
        /* 28/11: sau lập đường lại (ST_RUN_BRANCH) cũng vừa đi vừa quay khi lệch < ROT_SKIP_BRANCH_RAD (trước: luôn đứng xoay,
         * mô phỏng mất 0,7-2 s mỗi lần đổi tuyến). Tốc độ vẫn bị HEAD_V_* hạn chế khi còn lệch hướng. */
        float skip_lim = (state == ST_RUN_COMMON && wp_idx + 1u < route_len) ? ROT_SKIP_RAD :
                         (state == ST_RUN_BRANCH) ? ROT_SKIP_BRANCH_RAD : 0.0f;
#if OA_ENABLE && OA_SINGLE_LOCK
        {   /* 30/11: đổi tuyến khi còn xa vật đã chốt (> ROT_SKIP_FAR_DIST) -> vừa đi vừa quay tới ROT_SKIP_FAR_RAD, không đứng xoay */
            float lkx, lky;
            if (state == ST_RUN_BRANCH && ROT_SKIP_FAR_RAD > skip_lim && OA_Locked(&lkx, &lky) &&
                (lkx - X[0]) * (lkx - X[0]) + (lky - X[1]) * (lky - X[1]) > ROT_SKIP_FAR_DIST * ROT_SKIP_FAR_DIST)
                skip_lim = ROT_SKIP_FAR_RAD;
        }
#endif
        if (fabsf(wrap_pi(psi - X[2])) < skip_lim) {
            rotating = false;
            rot_steps = 0;
            seg_a.x = X[0];
            seg_a.y = X[1];
            return;
        }
#endif
        if (rotate_to(psi)) {
            rotating = false;
            seg_a.x = X[0];             /* bám đoạn từ vị trí thật hiện tại tới b */
            seg_a.y = X[1];
        }
        return;
    }

    float dx = b.x - seg_a.x, dy = b.y - seg_a.y;
    float L  = sqrtf(dx * dx + dy * dy) + 1e-6f;
    float ux = dx / L, uy = dy / L;
    float rx = X[0] - seg_a.x, ry = X[1] - seg_a.y;

    float s_along = rx * ux + ry * uy;
    float e_y     = -rx * uy + ry * ux;     /* dương = xe lệch sang TRÁI đường */
    float rem     = L - s_along;

    /* Tốc độ trần của đoạn: tuyến chung đã biết (trừ đoạn vào Q) chạy nhanh hơn */
    /* Đoạn P -> Q (vào ô 4/5, có thể có vật sát Q) dùng tốc độ ô 4/5. Phải so với common_end, không phải route_len:
     * chế độ nhanh nối sẵn nhánh G sau Q nên route_len lớn hơn (mô phỏng C30: vật (124,74) bị tông). */
    bool on_common = (state == ST_RUN_COMMON && wp_idx + 1u < common_end);
    float vmax_cur = on_common ? v_fast_rt : v_max_rt;
#if OA_ENABLE && OA_SINGLE_LOCK
    /* 29/11: ô 4/5 khi CHƯA chốt vật: chạy V_SEARCH để ToF kịp thấy vật và phanh (log 29/11: vật sát đích (134-136; 4-17)
     * ở 0,71 m/s -> 3/4 lượt hỏng; mô phỏng 0,30 qua hết). Đã chốt vật = đã biết vật duy nhất -> chạy v_max_rt. */
    if (!on_common && !odo_test && V_SEARCH > 0.0f && vmax_cur > V_SEARCH
#if PAIR_MODE
        && pair_route < 0
#endif
       ) {
        float lkx, lky;
        if (PAIR_MODE || !OA_Locked(&lkx, &lky)) vmax_cur = V_SEARCH;
    }
    /* 30/11: trên tuyến chung (gần P) đã có điểm chạm vật chưa đủ chốt -> chậm lại để kịp chốt từ xa rồi rẽ Y sớm */
    if (!PAIR_MODE && on_common && !odo_test && V_SUSPECT > 0.0f && vmax_cur > V_SUSPECT && X[0] > 0.60f && OA_PendingEstimates() > 0u) {
        float lkx, lky;
        if (!OA_Locked(&lkx, &lky)) vmax_cur = V_SUSPECT;
    }
#endif
#if PAIR_MODE
    if (on_common && !odo_test && pair_route < 0 && wp_idx + 2u == common_end && X[0] > 0.85f && vmax_cur > PAIR_APPROACH_V) {
        vmax_cur = PAIR_APPROACH_V;
    }
#endif
#if OA_ENABLE
    /* Gần vật đã thấy: đi chậm để ToF kịp thấy rõ mép vật (ô vật có thể lệch vài cm) và phanh kịp */
    /* 27/11: chỉ chậm khi ĐƯỜNG PHÍA TRƯỚC (OA_SLOW_DIST) đi sát vật (< OA_DRIVE_CLEAR + OA_SLOW_EXTRA).
     * Trước đây cứ cách ô vật < 25 cm là chậm, kể cả khi tuyến mới đã tránh xa: log 16:59 cả đoạn nối + xuống x=160 chỉ 0.15 m/s. */
    {
        static uint32_t near_t = 0;
        static bool near_slow = false;
        if (tick_ms - near_t >= 20u) {          /* tính 50 lần/s là đủ, đỡ tốn ngắt */
            near_t = tick_ms;
            near_slow = OA_NumOccupied() > 0u && wp_idx < route_len &&
                        OA_DistOccupied(X[0], X[1]) < OA_SLOW_DIST &&
                        OA_PathBlockedMargin(X[0], X[1], &route[wp_idx], (uint8_t)(route_len - wp_idx), OA_SLOW_DIST, OA_SLOW_EXTRA);
        }
        if (vmax_cur > V_NEAR_OBS && !odo_test && near_slow) vmax_cur = V_NEAR_OBS;
    }
#endif
#if NEAR_STATIC_ENABLE
    if (state == ST_RUN_BRANCH && !odo_test && vmax_cur > V_NEAR_STATIC) {
        static uint32_t ns_t = 0;
        static bool ns_slow = false;
        if (tick_ms - ns_t >= 20u) {
            ns_t = tick_ms;
            ns_slow = false;
            float cx = cosf(X[2]), sx = sinf(X[2]);
            for (uint8_t k = 0; k < 3u && !ns_slow; k++) {          /* tại xe, +10 cm, +20 cm phía trước (hãm 0,7 -> 0,45 cần ~12 cm) */
                float px = X[0] + 0.10f * (float)k * cx, py = X[1] + 0.10f * (float)k * sx;
                for (uint8_t i = 0; i < MAP_NUM_STATIC; i++)
                    if (box_dist(px, py, &MAP_STATIC_OBS[i]) < NEAR_STATIC_DIST) { ns_slow = true; break; }
            }
        }
        if (ns_slow) vmax_cur = V_NEAR_STATIC;
    }
#endif
    /* 28/11: vào góc Q chậm hơn (đoạn P -> Q), và 25 cm đầu sau Q chạy chậm cho xe thẳng hướng rồi mới tăng tốc
     * (người dùng thấy cua nhanh ở Q, chưa thẳng đã lao xuống nên lệch). Không áp lúc test odometry. */
    if (!odo_test && route_id != ROUTE_ASTAR && common_end > 0u) {          /* A*: không áp */
        if (Q_APPROACH_V > 0.0f && state == ST_RUN_COMMON && wp_idx + 1u == common_end && vmax_cur > Q_APPROACH_V)
            vmax_cur = Q_APPROACH_V;
        if (Q_EXIT_DIST > 0.0f && wp_idx == common_end && route_len > common_end &&
            s_along < Q_EXIT_DIST && vmax_cur > Q_EXIT_V)
            vmax_cur = Q_EXIT_V;
    }
    float t_corner = 0.0f, v_corner = 0.0f;       /* t = khoảng cách trước đỉnh góc bắt đầu bo */
    float R_corner = 0.0f, phi_corner = 0.0f, sgn_corner = 1.0f;
#if CORNER_ENABLE
    /* Chỉ bo góc trên TUYẾN CHUNG (ô 1-3, chỉ có khối tĩnh đã biết), không bo góc vào P (đỉnh trước Q):
     * ở đó và trong ô 4/5 xe vẫn dừng, nhìn trước rồi mới đi (vật ngẫu nhiên). */
    /* Chế độ nhanh (không quét Q, có ToF4): bo góc mọi tuyến, TRỪ đường A* (đi sát vật/băng dính, bo góc lấn biên).
     * Chế độ quét (DIP): chỉ bo góc tuyến chung như bản đã thử. */
    bool corner_all = CORNER_EVERYWHERE && !q_scan && route_id != ROUTE_ASTAR;
#if PAIR_MODE
    if (state == ST_RUN_COMMON && wp_idx + 2u == common_end && pair_route < 0) corner_all = false;
#endif
    if ((corner_all || (state == ST_RUN_COMMON && wp_idx + 2u < route_len
#if PAIR_MODE
         && !(state == ST_RUN_COMMON && wp_idx + 2u == common_end && pair_route < 0)
#endif
        )) && wp_idx + 1u < route_len) {
        Point2D_t n = route[wp_idx + 1u];
        float nx = n.x - b.x, ny = n.y - b.y;
        float Ln = sqrtf(nx * nx + ny * ny) + 1e-6f;
        float phi = fabsf(wrap_pi(atan2f(ny, nx) - atan2f(uy, ux)));
        if (phi < CORNER_MAX_TURN) {
            if (phi < DEG2RAD(3.0f)) {
                v_corner = vmax_cur;                      /* gần thẳng hàng: đi thẳng qua */
            } else {
                t_corner = CORNER_CUT_M / tanf(0.25f * phi);
                t_corner = fminf(t_corner, fminf(CORNER_T_MAX_M, 0.4f * fminf(L, Ln)));
                float R = t_corner / tanf(0.5f * phi);
                R_corner = R; phi_corner = phi; sgn_corner = (ux * ny - uy * nx > 0.0f) ? 1.0f : -1.0f;
                bool next_fast = (state == ST_RUN_COMMON && wp_idx + 2u < common_end);
                v_corner = fminf(next_fast ? v_fast_rt : v_max_rt, CORNER_W_RAD_S * R);
                if (v_corner < V_MIN) v_corner = V_MIN;
            }
            if (rem <= t_corner + WP_REACHED_M) {         /* sang đoạn kế KHÔNG dừng, bám đường lý thuyết b -> kế */
                seg_a = b;
                wp_idx++;
#if CORNER_FF
                if (R_corner > 0.02f && !odo_test) {
                    arc_on = true;
                    arc_psi0 = atan2f(uy, ux);
                    arc_sgn = sgn_corner;
                    arc_R = R_corner;
                    arc_phi = phi_corner;
                    arc_s0 = odo_s;
                    arc_vcap = v_corner;
                }
#endif
                return;
            }
        }
    }
#endif
    if (rem <= WP_REACHED_M) {
        begin_segment((uint8_t)(wp_idx + 1u));
        return;
    }

    float psi_seg = atan2f(uy, ux);
    /* K_Y giảm khi đi nhanh: tốc độ kéo về đường ~ v*K_Y phải chậm hơn hẳn vòng bám hướng K_H, không thì xe đánh võng */
    float v_now = fabsf(target_v);
    float k_y = (v_now > K_Y_V_REF) ? K_Y * (K_Y_V_REF / v_now) : K_Y;
    float psi_des = psi_seg - atanf(k_y * e_y);
    float e_th    = wrap_pi(psi_des - X[2]);
    target_w = clampf(K_H * e_th, -W_MAX, W_MAX);
#if CORNER_FF
    if (arc_on) {
        float trav = odo_s - arc_s0;
        if (trav >= arc_R * arc_phi) {
            arc_on = false;
        } else {
            if (trav < 0.0f) trav = 0.0f;
            float psi_arc = arc_psi0 + arc_sgn * (trav / arc_R);
            e_th = wrap_pi(psi_arc - X[2]);
            float vm = 0.5f * (vL_meas + vR_meas);
            target_w = clampf(arc_sgn * ((vm > 0.0f) ? vm : 0.0f) / arc_R + K_H * e_th, -W_MAX, W_MAX);
        }
    }
#endif

    float d_brake = rem - t_corner;
    if (d_brake < 0.0f) d_brake = 0.0f;
    float v = sqrtf(v_corner * v_corner + 2.0f * A_DEC * d_brake);
    if (v > vmax_cur) v = vmax_cur;
#if CORNER_FF
    if (arc_on && v > arc_vcap) v = arc_vcap;            /* trong cung không tăng tốc quá tốc độ vào góc */
#endif
    if (v_corner == 0.0f && v < V_MIN) v = V_MIN;
    /* Còn lệch hướng (vừa ra khỏi góc): chưa tăng tốc lại, tránh vọt ra ngoài đường (xe thật 0.6 m/s 27/11) */
    {
        float ae = fabsf(e_th) * (180.0f / PI_F);
        if (ae > HEAD_V_FULL_DEG && v > V_TURN) {
            float k = (ae >= HEAD_V_SLOW_DEG) ? 0.0f : 1.0f - (ae - HEAD_V_FULL_DEG) / (HEAD_V_SLOW_DEG - HEAD_V_FULL_DEG);
            float vl = V_TURN + (v - V_TURN) * k;
            if (vl < v) v = vl;
        }
    }
    float c = cosf(e_th);
    target_v = v * ((c > 0.0f) ? c : 0.0f);
#if IR_EDGE_ENABLE
    if (edge_slow_ms && target_v > 0.08f) target_v = 0.08f;   /* vua cham bien: di cham de keo ve */
#endif
}

/* ============================== VẠCH CHIA PHẦN ============================== */
#define HALF_WIDTH_M    0.0415f
#define LINE_MARGIN_M   0.010f      /* phải qua vạch thêm 1 cm cho chắc */

static void track_section_lines(void)
{
    /* "Cả xe qua vạch" = CẢ HAI góc đuôi xe đều đã qua (đi chéo thì một góc qua trước) */
    float c = cosf(X[2]), s = sinf(X[2]);
    float tx = X[0] - AXLE_TO_TAIL_M * c, ty = X[1] - AXLE_TO_TAIL_M * s;   /* giữa đuôi */
    float c1x = tx - HALF_WIDTH_M * s, c1y = ty + HALF_WIDTH_M * c;         /* góc đuôi trái */
    float c2x = tx + HALF_WIDTH_M * s, c2y = ty - HALF_WIDTH_M * c;         /* góc đuôi phải */

    while (last_line + 1 < (int8_t)NUM_SECTION_LINES) {
        const SectionLine_t *ln = &SECTION_LINES[last_line + 1];
        /* Vạch ĐÍCH là băng dính có bề rộng: đuôi xe phải qua hết băng (ảnh + log 27/11 19:01: dừng ở y = -5.1 cm,
         * IR0/IR2 phía sau còn thấy đen 3700 -> đuôi nằm trên băng). */
        float margin = (last_line + 2 == (int8_t)NUM_SECTION_LINES) ? FINISH_MARGIN_M : LINE_MARGIN_M;
        float s1 = (c1x - ln->a.x) * ln->nx + (c1y - ln->a.y) * ln->ny;
        float s2 = (c2x - ln->a.x) * ln->nx + (c2y - ln->a.y) * ln->ny;
        float lx = ln->b.x - ln->a.x, ly = ln->b.y - ln->a.y;
        float len = sqrtf(lx * lx + ly * ly);
        float along = ((tx - ln->a.x) * lx + (ty - ln->a.y) * ly) / len;
        if (s1 > margin && s2 > margin && along > -0.05f && along < len + 0.05f) {
            last_line++;
        } else {
            break;
        }
    }
}

/* Khoảng cách từ điểm tới hộp (0 nếu nằm trong) */
static float box_dist(float x, float y, const Box2D_t *b)
{
    float dx = fmaxf(fmaxf(b->x_min - x, 0.0f), x - b->x_max);
    float dy = fmaxf(fmaxf(b->y_min - y, 0.0f), y - b->y_max);
    return sqrtf(dx * dx + dy * dy);
}

/* Tâm trục ở (x,y): xoay tại chỗ không quệt khối tĩnh nào (bán kính quét ~6.9 cm + chừa 1 cm) */
static bool rot_clear(float x, float y)
{
    for (uint8_t i = 0; i < MAP_NUM_STATIC; i++)
        if (box_dist(x, y, &MAP_STATIC_OBS[i]) < OA_ROT_CLEAR) return false;
    return true;
}

/* Thân xe (8 điểm trên viền) đặt tại (x,y,th) cách mọi khối tĩnh >= RESUME_BODY_CLEAR */
static bool body_clear(float x, float y, float th)
{
    const float N = AXLE_TO_NOSE_M, T = -AXLE_TO_TAIL_M, W = HALF_WIDTH_M, M = 0.5f * (N + T);
    const float PX[8] = { N, N, T, T, N, T, M, M };
    const float PY[8] = { W, -W, W, -W, 0.0f, 0.0f, W, -W };
    float c = cosf(th), s = sinf(th);
    for (int k = 0; k < 8; k++) {
        float px = x + PX[k] * c - PY[k] * s, py = y + PX[k] * s + PY[k] * c;
        for (uint8_t i = 0; i < MAP_NUM_STATIC; i++)
            if (box_dist(px, py, &MAP_STATIC_OBS[i]) < RESUME_BODY_CLEAR) return false;
    }
    return true;
}

/* Đoạn đi thẳng (ax,ay)->(bx,by): tâm xe cách mọi khối tĩnh >= nửa bề rộng xe + RESUME_SEG_MARGIN */
static bool seg_clear(float ax, float ay, float bx, float by)
{
    float dx = bx - ax, dy = by - ay;
    int n = (int)(sqrtf(dx * dx + dy * dy) / 0.02f) + 1;
    for (int k = 0; k <= n; k++) {
        float t = (float)k / (float)n, x = ax + dx * t, y = ay + dy * t;
        for (uint8_t i = 0; i < MAP_NUM_STATIC; i++)
            if (box_dist(x, y, &MAP_STATIC_OBS[i]) < HALF_WIDTH_M + RESUME_SEG_MARGIN) return false;
    }
    return true;
}

/* Tìm nơi đặt lại xe: giao điểm của vạch last_line với tuyến đường đang dùng.
 * Đuôi xe đặt sát vạch -> tâm trục = giao điểm + n * (khoảng trục-đuôi + 5 mm). */
static void compute_resume(void)
{
    if (last_line < 0) {
        resume_pose = START_POSE;
        begin_segment(1);
        return;
    }
    const SectionLine_t *ln = &SECTION_LINES[last_line];
    float px = 0.5f * (ln->a.x + ln->b.x), py = 0.5f * (ln->a.y + ln->b.y);
    uint8_t next_wp = route_len;     /* mặc định: không tìm thấy */

    for (uint8_t i = 0; i + 1u < route_len; i++) {
        /* giao đoạn route[i]->route[i+1] với đoạn ln->a -> ln->b */
        float r_x = route[i + 1].x - route[i].x, r_y = route[i + 1].y - route[i].y;
        float s_x = ln->b.x - ln->a.x,          s_y = ln->b.y - ln->a.y;
        float den = r_x * s_y - r_y * s_x;
        if (fabsf(den) < 1e-9f) continue;
        float qx = ln->a.x - route[i].x, qy = ln->a.y - route[i].y;
        float t = (qx * s_y - qy * s_x) / den;
        float u = (qx * r_y - qy * r_x) / den;
        if (t >= 0.0f && t <= 1.0f && u >= 0.0f && u <= 1.0f) {
            px = route[i].x + t * r_x;
            py = route[i].y + t * r_y;
            next_wp = (uint8_t)(i + 1u);
            break;
        }
    }
    if (next_wp >= route_len) {
        /* Không cắt tuyến: đi tới waypoint gần nhất phía trước vạch */
        next_wp = (uint8_t)(route_len - 1u);
        for (uint8_t i = 1; i < route_len; i++) {
            float side = (route[i].x - ln->a.x) * ln->nx + (route[i].y - ln->a.y) * ln->ny;
            if (side > 0.0f) { next_wp = i; break; }
        }
    }
    float off = AXLE_TO_TAIL_M + 0.005f;
    resume_pose.x = px + ln->nx * off;
    resume_pose.y = py + ln->ny * off;
    resume_pose.theta = atan2f(ln->ny, ln->nx);

    /* Giao điểm có thể nằm sát khối tĩnh (đo mô phỏng: 3 mm cạnh T7) -> đặt xe vào là chạm khối,
     * xoay tại chỗ là đâm. Luật cho nhóm tự chọn vị trí ngang trong làn: dò dọc vạch, ưu tiên chỗ gần
     * giao điểm nhất mà (0) đủ rộng để xoay VÀ đoạn đi thẳng tới waypoint kế tiếp thoáng, nếu không có thì
     * (1) đủ rộng để xoay, nếu vẫn không có thì (2) ít nhất thân xe không chạm khối. */
    float lx = ln->b.x - ln->a.x, ly = ln->b.y - ln->a.y;
    float len = sqrtf(lx * lx + ly * ly);
    float ux = lx / len, uy = ly / len;
    float t0 = (px - ln->a.x) * ux + (py - ln->a.y) * uy;
    bool has_next = next_wp < route_len;
    for (int pass = has_next ? 0 : 1; pass < 3; pass++) {
        float edge = (pass < 2) ? OA_TAPE_ROT : HALF_WIDTH_M + 0.005f;    /* cách băng dính 2 đầu vạch */
        bool found = false;
        for (int k = 0; k <= 2 * RESUME_SEARCH_CM; k++) {
            float t = t0 + 0.01f * (float)((k + 1) / 2) * ((k & 1) ? 1.0f : -1.0f);   /* 0, +1, -1, +2, -2 cm ... */
            if (t < edge || t > len - edge) continue;
            float cx = ln->a.x + ux * t + ln->nx * off, cy = ln->a.y + uy * t + ln->ny * off;
            bool ok = (pass == 0) ? (rot_clear(cx, cy) && seg_clear(cx, cy, route[next_wp].x, route[next_wp].y))
                    : (pass == 1) ? rot_clear(cx, cy)
                    :               body_clear(cx, cy, resume_pose.theta);
            if (ok) {
                resume_pose.x = cx; resume_pose.y = cy;
                found = true;
                break;
            }
        }
        if (found) break;
    }
    begin_segment(next_wp);
}

static void ekf_reset_resume(void)
{
    ekf_reset(resume_pose.x, resume_pose.y, resume_pose.theta);
    if (last_line >= 0) {
        /* Dọc theo vạch (vị trí ngang trong làn) kém chắc chắn hơn: sigma 3 cm */
        const SectionLine_t *ln = &SECTION_LINES[last_line];
        float nx = ln->nx, ny = ln->ny, tx = -ny, ty = nx;
        float sn = 0.01f * 0.01f, st = 0.03f * 0.03f;
        P[0][0] = sn * nx * nx + st * tx * tx;
        P[0][1] = P[1][0] = sn * nx * ny + st * tx * ty;
        P[1][1] = sn * ny * ny + st * ty * ty;
        P[2][2] = DEG2RAD(5.0f) * DEG2RAD(5.0f);
    }
}

/* ============================== QUÉT TẠI Q ==============================
 * Vật ngẫu nhiên có thể ở BẤT KỲ đâu trong ô 4/5 (không chỉ R0–R3), nên không còn chọn nhánh theo giả thuyết R.
 * Tại Q xe đứng xoay sang vài góc để NHÌN: số đo ToF được đánh dấu vào lưới né vật (detect_unknown, tối đa
 * OA_HIT_MIN lần mỗi ToF mỗi góc). Quét xong: đường mặc định còn thoáng thì đi đường đó, bị chắn thì A* lập đường
 * mới từ Q về đích, đi qua lối nào còn trống. */
static uint8_t look_cnt[NUM_TOF];      /* số lần mỗi ToF đã được cộng điểm chạm ở góc quét hiện tại */

static void look_reset(void)
{
    for (int i = 0; i < NUM_TOF; i++) look_cnt[i] = 0;
}

/* Đang đứng yên ở một góc quét, ToF đã ổn định */
static bool looking(void)
{
    if (peek_collecting && (state == ST_RUN_COMMON || state == ST_RUN_BRANCH))
        return (tick_ms - peek_t0) >= SCAN_SETTLE_MS;
    return state == ST_OBSERVE && scan_collecting && (tick_ms - scan_t0) >= SCAN_SETTLE_MS;
}

static void start_observe(void)
{
    state = ST_OBSERVE;
    scan_i = 0;
    scan_collecting = false;
    scan_n = 0;
    rot_hold = 0;
    look_reset();
    for (int k = 0; k < NUM_RANDOM_POS; k++) scan_J[k] = 0.0f;
}

static void observe_step(void)
{
    if (scan_i < Q_NUM_SCANS) {
        if (!scan_collecting) {
            if (rotate_to(Q_SCAN_HEADINGS[scan_i])) {
                scan_collecting = true;
                scan_t0 = tick_ms;
                look_reset();
            }
        } else {
            target_v = target_w = 0.0f;
            if (tick_ms - scan_t0 >= SCAN_SETTLE_MS + SCAN_COLLECT_MS) {
                scan_collecting = false;
                scan_i++;
                rot_hold = 0;
            }
        }
        return;
    }
    /* Quét xong: không giả định vị trí vật, đi nhánh mặc định nếu lưới cho thấy nó còn thoáng */
    branch = DEFAULT_BRANCH;
    branch_confident = false;
    ekf_random_idx = -1;
    route_id = -1;
    uint8_t first = route_len;          /* chỉ số điểm đầu tiên của nhánh */
    route_append_branch(branch);
    begin_segment(first);
    state = ST_RUN_BRANCH;

#if OA_ENABLE
    if (OA_PathBlocked(X[0], X[1], &route[first], (uint8_t)(route_len - first), 5.0f)) {
        request_replan();
    }
#endif
}

/* ============================== LỚP 2: NÉ VẬT KHÔNG BIẾT TRƯỚC ============================== */
static void enter_stuck(MissionState_t from)
{
    stop_now();
    state_before_stuck = (from == ST_RUN_BRANCH) ? ST_RUN_BRANCH : ST_RUN_COMMON;
    stuck_ms = 0;
    state = ST_STUCK;
}

/* STUCK thường do vật ảo lấp kín đường. Chờ 1 s, xoá lưới vật lạ rồi đi tiếp tuyến đang có:
 * nếu vật là thật, ToF sẽ thấy lại khi xe tiến tới và lập đường né như bình thường. */
static void stuck_retry_now(void)
{
    stuck_retries++;
    OA_Decay();                         /* không xoá sạch: giữ vật thật (log 26/11 15:57: xoá xong xe quay lại tuyến G đã bị chắn) */
    n_replans = 0;
    emergency = false;
    for (int i = 0; i < NUM_TOF; i++) close_cnt[i] = 0;
    state = state_before_stuck;
    if (wp_idx < route_len) begin_segment(wp_idx);      /* xoay lại về waypoint đang tới */
}

static void stuck_step(void)
{
    if (stuck_retries >= STUCK_MAX_RETRY) return;       /* đã thử đủ: chờ người xử lý (bấm ngắn = thử lại) */
    stuck_ms = (uint16_t)(stuck_ms + 5u);
    if (stuck_ms < STUCK_RETRY_MS) return;
    stuck_retry_now();
}

/* Ngắt yêu cầu lập đường; xe đứng yên chờ vòng lặp chính tính xong. */
static void request_replan(void)
{
    if (n_replans >= OA_MAX_REPLANS || !OA_InRegion(X[0], X[1])) {
        enter_stuck(state);                /* đường bị chắn mà không lập được: KHÔNG đi tiếp, dừng 1 s, xoá lưới, nhìn lại */
        emergency = false;
        return;
    }
    stop_now();
    peek_collecting = false;
    backup_left = 0.0f;
#if BACKUP_ENABLE
    if (!rotating && OA_DistOccupied(X[0], X[1]) < OA_ROT_CLEAR) {
        float gone = sqrtf((X[0] - seg_a.x) * (X[0] - seg_a.x) + (X[1] - seg_a.y) * (X[1] - seg_a.y));
        backup_t0 = tick_ms;
        backup_left = fminf(gone, BACKUP_MAX_M);           /* chỉ lùi trên đoạn vừa đi qua */
    }
#endif
    plan_sx = X[0];
    plan_sy = X[1];
    plan_extra = branch_confident ? branch : -1;
    replan_from = state;
    replan_res = 0;
    if (backup_left <= 0.0f) replan_req = 1;
    n_replans++;
    emergency = false;
    state = ST_REPLAN;
}

/* Số đo ToF ngắn hơn hẳn bản đồ -> có vật lạ ở cuối tia.
 * Chống vật ảo (nguyên nhân chính gây STUCK):
 *  - chỉ nhận điểm chạm trong ô 4/5 (OA_Accepts), vì vật ngẫu nhiên chỉ nằm ở đó;
 *  - mỗi ToF chỉ cộng 1 lần chạm khi xe đã đổi vị trí/hướng (đứng yên đọc 1 số sai 30 lần/s không thành vật);
 *  - không đánh dấu khi đang xoay nhanh (ToF trễ ~33 ms -> điểm chạm lệch);
 *  - tia đi xuyên qua ô nào thì trừ điểm ô đó;
 *  - dừng gấp phải có OA_EMERG_CONFIRM mẫu liên tiếp. */
/* ToF4 (giữa) từng đọc 5-44 cm ở chỗ trống (22/11, nghi thấy sàn). Chỉ tin số đo của nó khi xe đang TIẾN và
 * khoảng cách giảm đúng bằng quãng xe vừa đi (vật đứng yên phía trước). Số đo sàn gần như không đổi khi xe tiến,
 * số đo lỗi ngẫu nhiên thì giảm không đều -> bị bỏ. */
static float    odo_s;                       /* quãng đi tích luỹ (m), cộng cả lùi (âm) */
static float    t4_z[TOF4_HIST], t4_s[TOF4_HIST];
static uint8_t  t4_n, t4_head;
#if PAIR_MODE
static float    t4_still_prev;
#endif
static bool tof4_consistent(float z)
{
    if (z < TOF_Z_MIN) return false;                 /* mẫu lỗi (status VL53L0X sai -> 0): bỏ, không xoá lịch sử */
#if PAIR_MODE
    if (state == ST_PAIR_LOOK) {
        bool steady = (t4_still_prev > TOF_Z_MIN) && (fabsf(z - t4_still_prev) <= 0.025f);
        t4_still_prev = z;
        if (z > OA_DETECT_MAX) { t4_n = 0; return true; }
        return steady;
    }
    t4_still_prev = 0.0f;
#endif
    if (z > OA_DETECT_MAX) { t4_n = 0; return true; }   /* xa / ngoài tầm: dùng được để XOÁ vật ảo */
    if (t4_n > 0u) {
        uint8_t last = (uint8_t)((t4_head + TOF4_HIST - 1u) % TOF4_HIST);
        if (odo_s - t4_s[last] < -0.002f) t4_n = 0;   /* xe lùi: làm lại */
    }
    bool ok = false;
    for (uint8_t k = 0; k < t4_n; k++) {          /* mẫu cũ nhất mà xe đã đi được >= TOF4_CHECK_M */
        uint8_t i = (uint8_t)((t4_head + TOF4_HIST - t4_n + k) % TOF4_HIST);
        float trav = odo_s - t4_s[i];
        if (trav < TOF4_CHECK_M) break;
        float dz = t4_z[i] - z;
        ok = fabsf(dz - trav) <= 0.4f * trav + 0.015f;
        break;
    }
    uint8_t last = (uint8_t)((t4_head + TOF4_HIST - 1u) % TOF4_HIST);
    if (t4_n == 0u || odo_s - t4_s[last] >= 0.01f) {         /* lưu 1 mẫu mỗi 1 cm xe đi */
        t4_z[t4_head] = z; t4_s[t4_head] = odo_s;
        t4_head = (uint8_t)((t4_head + 1u) % TOF4_HIST);
        if (t4_n < TOF4_HIST) t4_n++;
    }
    return ok;
}

static void detect_unknown(uint8_t s, float z)
{
    if (z < TOF_Z_MIN) { close_cnt[s] = 0; return; }           /* số đo lỗi (0) */
    bool turning = fabsf(omega_now) > OA_W_GATE;

    const TofMount_t *m = &TOF_MOUNT[s];
    float c = cosf(X[2]), sn = sinf(X[2]);
    float ox = X[0] + m->lx * c - m->ly * sn;
    float oy = X[1] + m->lx * sn + m->ly * c;
    float a  = X[2] + m->alpha;
    float ca = cosf(a), sa = sinf(a);

    bool moved = (fabsf(X[0] - oa_last_x[s]) + fabsf(X[1] - oa_last_y[s]) >= OA_MOVE_GATE) ||
                 (fabsf(wrap_pi(X[2] - oa_last_th[s])) >= OA_TURN_GATE);
    bool look  = looking() && look_cnt[s] < LOOK_MAX_HITS;          /* đứng nhìn: được cộng tối đa LOOK_MAX_HITS lần mỗi góc */
    bool pair_look = false;
#if PAIR_MODE
    pair_look = (state == ST_PAIR_LOOK) && ((tick_ms - pair_t0) >= SCAN_SETTLE_MS) && (pair_look_cnt[s] < PAIR_LOOK_MAX_HITS);
#endif
    bool fresh = (moved && !turning) || look || pair_look;      /* mẫu này là bằng chứng mới */

#if OA_CLEAR_ENABLE
    if (fresh) {
        float free_to = ((z < OA_DETECT_MAX) ? z : OA_DETECT_MAX) - 0.04f;   /* chừa 4 cm trước mặt vật */
        if (free_to > 0.02f) OA_ClearRay(ox, oy, a, free_to);
    }
#endif

    /* Dự đoán theo CẢ CHÙM ToF (±OA_CONE_DEG, thật ~±12.5°), không chỉ ±5° như EKF: mép chùm chạm góc
     * khối tĩnh (T5, T12...) làm số đo ngắn -> trước đây thành ô vật ảo cạnh khối, chặn tuyến, STUCK (log 26/11 21:04, 21:08). */
    float pred = RobotCore_Raycast(X[0], X[1], X[2], s, -1);
#if OA_CONE_DEG > 0
    pred = fminf(pred, fminf(ray_map(ox, oy, a - DEG2RAD(OA_CONE_DEG), -1), ray_map(ox, oy, a + DEG2RAD(OA_CONE_DEG), -1)));
#endif
#if PAIR_MODE
    if (!odo_test && pair_route < 0 && fresh && !turning) {
        pair_vote(ox, oy, ca, sa, z, pred);
        if (pair_look) pair_look_cnt[s]++;
    }
#endif
    bool hit = (z <= OA_DETECT_MAX) && (pred - z >= OA_DETECT_DIFF);   /* ngắn hơn bản đồ 17 vật tĩnh */
    float hx = ox + z * ca, hy = oy + z * sa;
    bool front = (m->lx > 0.0f);                                /* cảm biến phía trước trục bánh (ToF giữa + 2 chéo) */
    bool close = hit && front && (z < OA_EMERG_DIST) && OA_Accepts(hx, hy);
    close_cnt[s] = close ? (uint8_t)(close_cnt[s] + (close_cnt[s] < 255u)) : 0u;
    bool confirmed = close_cnt[s] >= OA_EMERG_CONFIRM;

    if (!hit || (!fresh && !confirmed)) return;

    oa_last_x[s] = X[0]; oa_last_y[s] = X[1]; oa_last_th[s] = X[2];
    if (look) look_cnt[s]++;
    /* ToF chỉ thấy MẶT trước của vật; vật dày 10 cm -> đánh dấu cả phần phía sau mặt.
     * OA_SINGLE_LOCK: ô đầu tiên đủ tin -> chốt 1 khối 10x10, điểm chạm xa sau đó bị bỏ (chỉ có 1 vật). */
    OA_AddFace(ox, oy, ca, sa, z, confirmed);
    if (confirmed && (state == ST_RUN_COMMON || state == ST_RUN_BRANCH) && !rotating) {
        emergency = true;
    }
}

static bool path_ahead_blocked(void)
{
    if (wp_idx >= route_len || peeking()) return false;       /* đang nhìn: nhìn xong mới xét */
    return OA_PathBlocked(X[0], X[1], &route[wp_idx], (uint8_t)(route_len - wp_idx), (q_scan && PEEK_ENABLE && rotating) ? 5.0f : OA_LOOKAHEAD);
}

/* Gọi từ VÒNG LẶP CHÍNH (không phải ngắt): chạy A* khi có yêu cầu. */
/* Đoạn nối từ chỗ xe đang đứng tới 1 tuyến cố định: không sát khối tĩnh, không ra ngoài sân,
 * không cắt vào chữ U. (Vật lạ được kiểm riêng bằng OA_PathBlocked.) */
static bool corr_seg_ok(float ax, float ay, float bx, float by)
{
    static const Box2D_t U_BOX = { 0.60f, -1.0f, 1.20f, 0.60f };
    float L = sqrtf((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
    int n = (int)(L / 0.01f) + 1;
    for (int k = 0; k <= n; k++) {
        float t = (float)k / (float)n, x = ax + (bx - ax) * t, y = ay + (by - ay) * t;
        /* 30/11: gần chỗ xe đang đứng chỉ đòi CORR_STATIC_MIN, tăng dần lên CORR_STATIC_CLEAR sau 3 cm.
         * Log 30/11 08:47: chốt vật ở (104; 77) cách góc T9 8,06 cm < 8,5 -> cả 5 tuyến bị loại -> A* dừng xoay. */
        float req = fminf(CORR_STATIC_CLEAR, CORR_STATIC_MIN + t * L);
        if (x < OA_TAPE_DRIVE || x > 1.80f - OA_TAPE_DRIVE || y > 1.20f - OA_TAPE_DRIVE) return false;
        if (box_dist(x, y, &U_BOX) < OA_TAPE_DRIVE) return false;
        for (uint8_t i = 0; i < MAP_NUM_STATIC; i++)
            if (box_dist(x, y, &MAP_STATIC_OBS[i]) < req) return false;
    }
    return true;
}

#if PAIR_MODE
/* Bỏ phiếu "có vật / trống" cho 4 vị trí cố định (KE_HOACH_2_VAT.md) bằng tia giữa của ToF. */
static void pair_vote(float ox, float oy, float ca, float sa, float z, float pred)
{
    for (uint8_t i = 0; i < 4u; i++) {
        float cx = PAIR_POS[i][0] * 0.01f, cy = PAIR_POS[i][1] * 0.01f;
        Box2D_t b = { cx - PAIR_HALF, cy - PAIR_HALF, cx + PAIR_HALF, cy + PAIR_HALF };
        float zb = ray_box(ox, oy, ca, sa, &b);
        if (zb > PAIR_MAX_RANGE || zb > pred - 0.03f) continue;
        if (fabsf(z - zb) <= PAIR_HIT_TOL + 0.01f) {
            if (pair_occ[i] < 255u) pair_occ[i]++;
        } else {
            /* Phiếu TRỐNG tính khi tia xuyên qua lõi ±3.5 cm */
            Box2D_t bc = { cx - 0.035f, cy - 0.035f, cx + 0.035f, cy + 0.035f };
            float zc = ray_box(ox, oy, ca, sa, &bc);
            if (zc <= PAIR_MAX_RANGE && z > zc + PAIR_PASS_TOL) {
                if (pair_free[i] < 255u) pair_free[i]++;
            }
        }
    }
}

static int8_t pair_state(uint8_t i)
{
    uint8_t occ = pair_occ[i], fr = pair_free[i];
    if (occ >= PAIR_OCC_VOTES && occ > fr) return 1;
    if (fr >= PAIR_FREE_VOTES && (uint16_t)fr > (uint16_t)occ * 2u) return 0;
    return -1;
}

/* Nạp tuyến X (k=4) hoặc Y (k=3) từ vị trí xe hiện tại. Trả false nếu Y phải rơi về request_replan(). */
static bool pair_apply(int8_t k, bool moving)
{
    if (k == 4 && moving) {
        /* Đang chạy tới P: giữ P = route[3], thay phần sau P bằng X[1..], giữ nguyên ST_RUN_COMMON để bo mượt qua P. */
        route_len = 4u;
        for (uint8_t i = 1u; i < CORRIDOR_LEN[4] && route_len < MAX_ROUTE; i++)
            route[route_len++] = CORRIDOR[4][i];
        common_end = 4u;
        route_id = 4;
        pair_route = 4;
        return true;
    }
    if (k == 4) {
        route_len = 0u;
        route[route_len++] = (Point2D_t){ X[0], X[1] };
        float dx = CORRIDOR[4][0].x - X[0], dy = CORRIDOR[4][0].y - X[1];
        uint8_t start_j = (dx * dx + dy * dy > 0.04f * 0.04f) ? 0u : 1u;
        for (uint8_t i = start_j; i < CORRIDOR_LEN[4] && route_len < MAX_ROUTE; i++)
            route[route_len++] = CORRIDOR[4][i];
        route_id = 4;
        pair_route = 4;
        common_end = 0u;
        branch = DEFAULT_BRANCH;
        begin_segment(1u);
        state = ST_RUN_BRANCH;
        return true;
    }
    if (k == 3) {
        Point2D_t y0 = CORRIDOR[3][2];
        bool direct_ok = corr_seg_ok(X[0], X[1], y0.x, y0.y);
        bool via_ok = false;
        if (!direct_ok) {
            via_ok = corr_seg_ok(X[0], X[1], 1.10f, 0.94f) && corr_seg_ok(1.10f, 0.94f, y0.x, y0.y);
        }
        if (!direct_ok && !via_ok) {
            request_replan();
            return false;
        }
        route_len = 0u;
        route[route_len++] = (Point2D_t){ X[0], X[1] };
        if (!direct_ok) route[route_len++] = (Point2D_t){ 1.10f, 0.94f };
        for (uint8_t i = 2u; i < CORRIDOR_LEN[3] && route_len < MAX_ROUTE; i++)
            route[route_len++] = CORRIDOR[3][i];
        route_id = 3;
        pair_route = 3;
        common_end = 0u;
        branch = DEFAULT_BRANCH;
        begin_segment(1u);
        state = ST_RUN_BRANCH;
        return true;
    }
    return false;
}
#endif

/* Chọn tuyến cố định ngắn nhất còn thoáng từ (px,py): thử vào tuyến k ở mọi điểm j,
 * đoạn nối + phần còn lại của tuyến không chạm vật lạ đã thấy. Trả số tuyến (-1 nếu cả 4 bị chắn). */
/* Góc phải xoay (rad, 0..pi) giữa hai hướng */
static float turn_abs(float a, float b) { return fabsf(wrap_pi(a - b)); }

/* 27/11: nhập làn ở BẤT KỲ điểm nào trên cạnh tuyến (lấy mẫu mỗi CORR_MERGE_STEP), không chỉ ở đỉnh.
 * Trước đây chỉ vào được ở đỉnh -> xe chạy chéo lên đỉnh (110,98) của Y rồi mới quay sang phải (ảnh 27/11).
 * Chi phí = đường nối + phần còn lại của tuyến + CORR_TURN_PEN x (góc xoay lúc đi + góc xoay lúc nhập). */
static int8_t corridor_plan(float px, float py, Point2D_t *out, uint8_t max_out, uint8_t *n_out)
{
    int8_t best_k = -1, best_j = 0;
    Point2D_t best_e = { 0.0f, 0.0f };
    float best_cost = 1e9f;
    float th0 = X[2];
    float lock_extra = OA_Locked(NULL, NULL) ? CORR_OBS_EXTRA_LOCK : CORR_OBS_EXTRA;
    for (int8_t k = 0; k < NUM_CORRIDORS; k++) {
        const Point2D_t *c = CORRIDOR[k];
        uint8_t len = CORRIDOR_LEN[k];
        float rest = 0.0f;                                  /* chiều dài từ c[j+1] tới cuối tuyến */
        for (int8_t j = (int8_t)(len - 2); j >= 0; j--) {
            float sx = c[j + 1].x - c[j].x, sy = c[j + 1].y - c[j].y;
            float L = sqrtf(sx * sx + sy * sy);
            if (L < 1e-3f) continue;
            float seg_th = atan2f(sy, sx);
            if ((uint8_t)(len - j + 1) <= max_out) {
                int ns = (int)(L / CORR_MERGE_STEP);
                for (int i = 0; i <= ns; i++) {
                    float t = (float)i * CORR_MERGE_STEP;
                    if (t > L - 0.08f) break;                   /* sát đỉnh sau (< 8 cm): vào thẳng đỉnh sau, tránh đoạn vụn */
                    Point2D_t e = { c[j].x + sx * t / L, c[j].y + sy * t / L };
                    float dx = e.x - px, dy = e.y - py;
                    float dc = sqrtf(dx * dx + dy * dy);
                    float pen = 0.0f;
                    if (dc > 0.02f) {
                        float cth = atan2f(dy, dx);
                        pen = CORR_TURN_PEN * (turn_abs(cth, th0) + turn_abs(seg_th, cth));
                    } else {
                        pen = CORR_TURN_PEN * turn_abs(seg_th, th0);
                    }
                    float cost = dc + (L - t) + rest + pen;
                    if (cost >= best_cost) continue;
                    if (!corr_seg_ok(px, py, e.x, e.y)) continue;
#if OA_ENABLE
                    Point2D_t tail[MAX_CORRIDOR_LEN + 1];
                    uint8_t nt = 0;
                    tail[nt++] = e;
                    for (uint8_t q = (uint8_t)(j + 1); q < len && nt < MAX_CORRIDOR_LEN + 1; q++) tail[nt++] = c[q];
                    if (OA_PathBlockedMargin(px, py, tail, nt, 5.0f, lock_extra)) continue;
#endif
                    best_cost = cost; best_k = k; best_j = j; best_e = e;
                }
            }
            rest += L;
        }
    }
    if (best_k < 0) return -1;
    uint8_t n = 0;
    out[n].x = px; out[n].y = py; n++;
    float de = fabsf(best_e.x - px) + fabsf(best_e.y - py);
    if (de > 0.02f) out[n++] = best_e;
    for (uint8_t j = (uint8_t)(best_j + 1); j < CORRIDOR_LEN[best_k] && n < max_out; j++) out[n++] = CORRIDOR[best_k][j];
    *n_out = n;
    return best_k;
}

void RobotCore_Background(void)
{
    if (!replan_req) return;
    replan_req = 0;
    Point2D_t tmp[OA_MAX_WP];
    uint8_t n = 0;
    /* Ưu tiên 4 tuyến cố định (đã kiểm khoảng hở trước); cả 4 bị chắn mới dùng A* */
    int8_t k = corridor_plan(plan_sx, plan_sy, tmp, OA_MAX_WP, &n);
    if (k >= 0) {
        for (uint8_t i = 0; i < n; i++) { plan_buf[i].x = tmp[i].x; plan_buf[i].y = tmp[i].y; }
        plan_n = n;
        plan_route_id = k;
        replan_res = 1;
        return;
    }
    plan_route_id = ROUTE_ASTAR;
    /* Chỉ dùng hộp R_k khi ToF thật sự thấy vật ở gần đó (tránh "vật ảo" khi quét tại Q kết luận sai) */
    const Box2D_t *extra = NULL;
    if (plan_extra >= 0 && OA_HitsNearBox(&MAP_RANDOM_OBS[plan_extra], 0.04f)) {
        extra = &MAP_RANDOM_OBS[plan_extra];
    }
    bool ok = OA_Plan(plan_sx, plan_sy, extra, tmp, OA_MAX_WP, &n);
    if (!ok && extra) {
        ok = OA_Plan(plan_sx, plan_sy, NULL, tmp, OA_MAX_WP, &n);       /* thử lại chỉ với vật đã thấy */
    }
    if (ok) {
        for (uint8_t i = 0; i < n; i++) { plan_buf[i].x = tmp[i].x; plan_buf[i].y = tmp[i].y; }
        plan_n = n;
        replan_res = 1;
    } else {
        replan_res = 2;
    }
}


/* ============================== IR CHONG RA BIEN ============================== */
#if IR_EDGE_ENABLE
/* Vi tri 4 IR (he than xe: x toi truoc, y sang trai), doc tu xe_dua.kicad_pcb:
 * IR0 = Q4 sau-phai, IR1 = Q2 truoc-phai, IR2 = Q5 sau-trai, IR3 = Q3 truoc-trai */
static const float IR_POS[4][2] = {
    {-0.0330f, -0.0391f}, { 0.0217f, -0.0391f}, {-0.0330f, 0.0392f}, { 0.0218f, 0.0390f}
};
/* Mep trong cua bang dinh bien (khong tinh vach y = 0: xuat phat / dich).
 * a-b la doan mep, (nx, ny) chi vao PHIA TRONG san. */
static const struct { float ax, ay, bx, by, nx, ny; } EDGE[] = {
    {0.0f, 0.0f, 0.0f, 1.2f,  1.0f,  0.0f},     /* bien trai   */
    {1.8f, 0.0f, 1.8f, 1.2f, -1.0f,  0.0f},     /* bien phai   */
    {0.0f, 1.2f, 1.8f, 1.2f,  0.0f, -1.0f},     /* bien tren   */
    {0.6f, 0.0f, 0.6f, 0.6f, -1.0f,  0.0f},     /* khoi giua: canh trai */
    {0.6f, 0.6f, 1.2f, 0.6f,  0.0f,  1.0f},     /* khoi giua: canh tren */
    {1.2f, 0.0f, 1.2f, 0.6f,  1.0f,  0.0f},     /* khoi giua: canh phai */
};
static uint16_t ir_black_ms[4];
static bool     ir_armed[4] = {true, true, true, true};
static uint16_t n_edge_hits;

/* IR k vua cham mep bang dinh: dua vi tri uoc luong sao cho IR nam dung tren mep gan nhat. */
static void edge_correct(uint8_t k)
{
    float c = cosf(X[2]), sn = sinf(X[2]);
    float px = X[0] + IR_POS[k][0] * c - IR_POS[k][1] * sn;
    float py = X[1] + IR_POS[k][0] * sn + IR_POS[k][1] * c;
    if (py < IR_EDGE_BAND_Y) return;
    float best = 1e9f, sx = 0.0f, sy = 0.0f;
    for (unsigned i = 0; i < sizeof EDGE / sizeof EDGE[0]; i++) {
        float ex = EDGE[i].bx - EDGE[i].ax, ey = EDGE[i].by - EDGE[i].ay;
        float t = ((px - EDGE[i].ax) * ex + (py - EDGE[i].ay) * ey) / (ex * ex + ey * ey);
        if (t < 0.0f || t > 1.0f) continue;
        float d = (px - EDGE[i].ax) * EDGE[i].nx + (py - EDGE[i].ay) * EDGE[i].ny;  /* >0: con trong san */
        if (fabsf(d) < best) { best = fabsf(d); sx = -d * EDGE[i].nx; sy = -d * EDGE[i].ny; }
    }
    if (best > IR_EDGE_MAX_SHIFT) return;       /* khong gan bien nao: vet den la tren san, bo qua */
    X[0] += sx; X[1] += sy;                     /* chi doi vi tri, giu huong */
    edge_slow_ms = IR_EDGE_SLOW_MS;
    n_edge_hits++;
}
#endif

/* ============================== KHỞI TẠO ============================== */
static void start_auto_run(void)
{
    ekf_reset(START_POSE.x, START_POSE.y, START_POSE.theta);
    ekf_random_idx = -1;
    route_id = -1;
    branch = -1;
    branch_confident = false;
    last_line = -1;
    route_load_common();
    begin_segment(1);
    lift_cnt = 0;
    odo_test = (cur_dip & ODO_TEST_DIP_MASK) != 0u;
    odo_full = (cur_dip & ODO_FULL_DIP_MASK) == ODO_FULL_DIP_MASK;
    q_scan   = !odo_test && ((Q_SCAN_ENABLE != 0) != ((cur_dip & 0x03u) == Q_SCAN_DIP_VALUE));   /* DIP bit2 = đảo mặc định */
    common_end = route_len;
    if (odo_full || (!q_scan && !odo_test)) route_append_branch(odo_full ? ODO_FULL_BRANCH : DEFAULT_BRANCH);   /* không dừng ở Q */
    t4_n = 0;
    OA_Reset();
    n_replans = 0;
    emergency = false;
    replan_req = 0;
    replan_res = 0;
    stuck_retries = 0;
    gyro_suspect = false;
#if PAIR_MODE
    pair_route = -1;
    for (int i = 0; i < 4; i++) { pair_occ[i] = 0u; pair_free[i] = 0u; }
    for (int i = 0; i < NUM_TOF; i++) pair_look_cnt[i] = 0u;
#endif
    for (int i = 0; i < NUM_TOF; i++) { oa_last_x[i] = 1e3f; oa_last_y[i] = 1e3f; oa_last_th[i] = 0.0f; close_cnt[i] = 0; }
    run_t0 = tick_ms;               /* bắt đầu bấm giờ lượt chạy */
    run_ms = 0;
    run_active = true;
    state = ST_RUN_COMMON;
}

void RobotCore_Init(void)
{
    tick_ms = 0;
    first_frame = true;
    state = ST_IDLE;
    prev_btn = false;
    prev_auto = true;
    hist_idx = 0;
    vL_meas = vR_meas = 0.0f;
    integ_L = integ_R = 0.0f;
    gyro_bias = 0.0f;
    gyro_cal_ms = 0;
    dth_acc = 0.0f;
    n_acc = n_rej = 0;
    stop_now();
    ekf_reset(START_POSE.x, START_POSE.y, START_POSE.theta);
    ekf_random_idx = -1;
    route_id = -1;
    branch = -1;
    last_line = -1;
    route_load_common();
    wp_idx = 1;
    resume_pose = START_POSE;
#if PAIR_MODE
    pair_route = -1;
    for (int i = 0; i < 4; i++) { pair_occ[i] = 0u; pair_free[i] = 0u; }
    for (int i = 0; i < NUM_TOF; i++) pair_look_cnt[i] = 0u;
#endif
    lift_cnt = 0;
    for (int i = 0; i < NUM_TOF; i++) { tof_last[i] = -1.0f; tof_seq_seen[i] = 0; }
}

/* ============================== VÒNG 1 ms ============================== */
void RobotCore_Step_1ms(const SensorFrame_t *in, ActuatorCmd_t *out)
{
    tick_ms++;
    cur_dip = in->dip;
    if (run_active) {               /* đồng hồ: dừng khi về đích, huỷ lượt (về CHỜ) hoặc chuyển lái tay */
        run_ms = tick_ms - run_t0;
        if (state == ST_FINISH || state == ST_IDLE || state == ST_MANUAL) run_active = false;
    }

    bool init_frame = first_frame;
    if (first_frame) {
        first_frame = false;
        for (int i = 0; i < VEL_WINDOW_MS; i++) {
            encL_hist[i] = in->enc_left_ticks;
            encR_hist[i] = in->enc_right_ticks;
        }
        odoL_prev = in->enc_left_ticks;
        odoR_prev = in->enc_right_ticks;
        for (int i = 0; i < NUM_TOF; i++) tof_seq_seen[i] = in->tof_seq[i];
        prev_auto = in->auto_mode;
        prev_btn  = in->btn_start;
        state = in->auto_mode ? ST_IDLE : ST_MANUAL;
    }

    /* Cạnh nhấn nút được chốt lại cho tới nhịp 5 ms kế tiếp xử lý (không bị mất) */
    /* Nut START co chong doi:
     *  - BAM NGAN (giu 30 ms .. 3 s roi NHA) -> tac dung khi NHA tay
     *  - GIU >= 3 s -> HUY luot, ve cho xuat phat (thoat STUCK / LIFTED / dang chay) */
    static bool btn_pending = false, long_pending = false;
    static uint16_t btn_ms = 0;
    /* 28/11: nút đang bị giữ từ lúc reset (tay còn chạm START) -> lần NHẢ đó không tính là bấm, không huỷ lượt */
    if (init_frame && in->btn_start) btn_ms = 0xFFFFu;
    if (in->btn_start) {
        if (btn_ms < 0xFFFFu) btn_ms++;
        if (btn_ms == BTN_LONG_MS) long_pending = true;
    } else {
        if (btn_ms >= BTN_DEBOUNCE_MS && btn_ms < BTN_LONG_MS) btn_pending = true;
        btn_ms = 0;
    }
    prev_btn = in->btn_start;
    bool btn_edge = false, btn_long = false;
    if ((tick_ms % 5u) == 0u) {
        btn_edge = btn_pending;
        btn_long = long_pending;
        btn_pending = false;
        long_pending = false;
    }
    if (btn_long && state != ST_IDLE && state != ST_MANUAL) {
        stop_now();
        ekf_reset(START_POSE.x, START_POSE.y, START_POSE.theta);
        gyro_cal_ms = 0;
        arm_cancel();
        state = ST_IDLE;
        btn_edge = false;
    }

    /* ---------- 1. Vận tốc bánh & gyro ---------- */
    wheel_velocity(in->enc_left_ticks, in->enc_right_ticks);

    /* Đo bias gyro khi đứng chờ, NHƯNG không lấy mẫu lúc tay đang ấn nút / đang đếm (xe bị lay) */
    if (state == ST_IDLE && !in->btn_start && !arming) {
        if (in->gyro_fail) gyro_cal_ms = 0;                 /* gyro hỏng: không sẵn sàng (chỉ D1), bấm START không chạy */
        else gyro_calibrate(in->gyro_z_rad_s);
    }
    float omega = (float)GYRO_SIGN * GYRO_SCALE * (in->gyro_z_rad_s - gyro_bias);
    gyro_rate_last = omega;
    dth_acc += omega * 0.001f;
    omega_now = omega;

    /* Góc xe bị xoay do ngón tay: tính từ lúc ẤN nút tới lúc xe bắt đầu chạy */
    if (in->btn_start && btn_ms == 1u && !start_req && !arming) press_dth = 0.0f;
    if ((state == ST_IDLE || state == ST_LIFTED) && (in->btn_start || arming)) press_dth += omega * 0.001f;

    /* ---------- 2. Đổi chế độ Manual / Auto ---------- */
    if (in->auto_mode != prev_auto) {
        prev_auto = in->auto_mode;
        stop_now();
        ekf_reset(START_POSE.x, START_POSE.y, START_POSE.theta);
        state = in->auto_mode ? ST_IDLE : ST_MANUAL;
        gyro_cal_ms = 0;
        arm_cancel();
    }

    /* ---------- 3. Mẫu ToF mới ---------- */
    for (uint8_t s = 0; s < NUM_TOF; s++) {
        if (in->tof_seq[s] == tof_seq_seen[s]) continue;
        tof_seq_seen[s] = in->tof_seq[s];
        if ((TOF_USE_MASK & (1u << s)) == 0u) continue;     /* cam bien bi tat trong robot_config.h */
        float z = in->tof_m[s];
        if (z < TOF_FAR_CUTOFF) z -= TOF_OFFSET_M[s];          /* bu sai so rieng tung cam bien */
        if (z < 0.0f) z = 0.0f;                                  /* so do 0 (loi) tru offset ra am -> giu 0, bi bo qua o duoi */
        tof_last[s] = z;
        bool tof4 = (s == TOF4_IDX);
        if (tof4 && q_scan) continue;                    /* chế độ quét (dự phòng): bỏ ToF4 như bản cũ */
        if (tof4 && !tof4_consistent(z)) continue;       /* ToF4 doc san / so ngau nhien: bo, khong danh dau vat */
#if EKF_ENABLE_TOF
        if (!odo_test && (state == ST_RUN_COMMON || state == ST_RUN_BRANCH || state == ST_MANUAL) && !peek_collecting
            && !(tof4 && !TOF4_EKF)) {
            ekf_update_tof(s, z);
        }
#endif
        if (looking() && z >= TOF_Z_MIN && scan_n < 255u) scan_n++;   /* chỉ để in log: số mẫu đã nhìn ở Q */
#if OA_ENABLE
        if (!odo_test && (state == ST_RUN_COMMON || state == ST_OBSERVE || state == ST_RUN_BRANCH || state == ST_REPLAN || state == ST_PAIR_LOOK)) {
            detect_unknown(s, z);
        }
#endif
    }

    /* ---------- 4. Phát hiện nhấc xe (4 IR cùng mất phản xạ 40 ms) ---------- */
    if (state == ST_RUN_COMMON || state == ST_OBSERVE || state == ST_RUN_BRANCH ||
        state == ST_REPLAN || state == ST_STUCK || state == ST_PAIR_LOOK) {
        bool all_high = in->ir_adc[0] > IR_LIFT_THRESHOLD && in->ir_adc[1] > IR_LIFT_THRESHOLD &&
                        in->ir_adc[2] > IR_LIFT_THRESHOLD && in->ir_adc[3] > IR_LIFT_THRESHOLD;
        /* Tắt ở phần cuối (vạch đích ca-rô có thể làm IR báo đen) */
        bool near_finish = (last_line >= (int8_t)NUM_SECTION_LINES - 2);
        lift_cnt = (all_high && !near_finish) ? (uint16_t)(lift_cnt + 1u) : 0u;
        if (lift_cnt >= IR_LIFT_MS) {
            state_before_lift = state;
            state = ST_LIFTED;
            stop_now();
            if (state_before_lift == ST_OBSERVE) {
                route_load_common();        /* chưa chọn nhánh: tuyến chung */
            }
            compute_resume();
        }
    }

#if IR_EDGE_ENABLE
    /* ---------- 4b. IR cham bang dinh bien -> sua vi tri, giam toc ---------- */
    if (state == ST_RUN_COMMON || state == ST_RUN_BRANCH || state == ST_REPLAN || state == ST_OBSERVE) {
        uint8_t nb = 0;
        for (uint8_t k = 0; k < 4u; k++) if (in->ir_adc[k] > IR_TAPE_THRESHOLD) nb++;
        for (uint8_t k = 0; k < 4u; k++) {
            if (in->ir_adc[k] > IR_TAPE_THRESHOLD && nb < 4u) {           /* ca 4 den = bi nhac, khong phai bien */
                if (ir_black_ms[k] < 0xFFFFu) ir_black_ms[k]++;
                if (ir_black_ms[k] >= IR_TAPE_MS && ir_armed[k]) { ir_armed[k] = false; edge_correct(k); }
            } else {
                ir_black_ms[k] = 0;
                ir_armed[k] = true;
            }
        }
    }
    if (edge_slow_ms) edge_slow_ms--;
#endif

    /* ---------- 5. Nhịp 5 ms: odometry + nhiệm vụ + dẫn đường ---------- */
    if ((tick_ms % 5u) == 0u) {
        int32_t dL = in->enc_left_ticks  - odoL_prev;
        int32_t dR = in->enc_right_ticks - odoR_prev;
        odoL_prev = in->enc_left_ticks;
        odoR_prev = in->enc_right_ticks;
        float ds  = 0.5f * (float)(dL + dR) * METERS_PER_TICK;
        odo_s += ds;
        float dth = dth_acc;
        dth_acc = 0.0f;

        /* So encoder với gyro mỗi khi xe đang chạy (xoay tại chỗ hoặc vừa đi vừa quay):
         * bánh đã quay xe > 60 độ mà gyro thấy < 1/3 -> gyro đứng số. Đủ 60 độ thì xét rồi đếm lại. */
        if (state == ST_RUN_COMMON || state == ST_RUN_BRANCH || state == ST_OBSERVE) {
            rot_enc_acc += (float)(dR - dL) * METERS_PER_TICK / WHEEL_BASE_M;
            rot_gyr_acc += dth;
            if (fabsf(rot_enc_acc) > GYRO_CHECK_RAD) {
                if (fabsf(rot_gyr_acc) < 0.33f * fabsf(rot_enc_acc)) {
                    rot_timeout = true;
                    gyro_suspect = true;
                }
                rot_enc_acc = rot_gyr_acc = 0.0f;
            }
        } else {
            rot_enc_acc = rot_gyr_acc = 0.0f;
        }

        if (state != ST_IDLE && state != ST_LIFTED && state != ST_FINISH) {
            ekf_predict(ds, dth);
        }

        /* Gyro hỏng (I2C treo) hoặc xoay mãi không tới hướng: DỪNG, không để xe quay vòng tròn */
        if (state == ST_RUN_COMMON || state == ST_RUN_BRANCH || state == ST_OBSERVE || state == ST_REPLAN || state == ST_PAIR_LOOK) {
            /* 27/11: ST_REPLAN bỏ qua gyro_fail: lập đường chạy ở vòng lặp chính (A* > 20 ms ở -O0) nên gyro không được
             * đọc trong lúc đó -> trước đây mọi lần lập đường đầu tiên đều thành STUCK (log 15:28, 15:30, 15:31). Xe đứng yên. */
            if ((in->gyro_fail && state != ST_REPLAN) || rot_timeout) {
                enter_stuck(state == ST_REPLAN ? replan_from : state);
                replan_req = 0;
                if (gyro_suspect || rot_timeout) stuck_retries = STUCK_MAX_RETRY;   /* nghi gyro: không tự thử lại, chờ người (D1 nháy nhanh) */
            }
        }
        rot_timeout = false;
        if (state != ST_RUN_COMMON && state != ST_RUN_BRANCH && state != ST_OBSERVE) rot_steps = 0;

        switch (state) {
        case ST_MANUAL:
            if (btn_edge) {                 /* START trong lái tay = đặt lại toạ độ xuất phát */
                ekf_reset(START_POSE.x, START_POSE.y, START_POSE.theta);
            }
            break;

        case ST_IDLE:
            target_v = target_w = 0.0f;
            /* Bấm ngắn: nếu gyro chưa đo xong bias (mới chỉ D1) thì ghi nhớ, đo xong tự chạy -> bấm sớm không bị mất */
            if (btn_edge && start_cal) {                     /* bấm lại lúc đang đo bias = huỷ, về chờ */
                start_cal = false;
                btn_edge = false;
            }
            if (btn_edge) start_req = true;
            if (start_req && !arming && !start_cal && gyro_cal_ms >= GYRO_CAL_MIN_MS && !in->gyro_fail) arm_begin();
            if (arm_done()) {                                /* tay đã rời xe: đo lại bias từ đầu */
                start_req = false;
                start_cal = true;
                gyro_cal_ms = 0;
            }
            if (start_cal) {
                if (in->gyro_fail) {
                    start_cal = false;                       /* gyro hỏng giữa chừng: không chạy (chỉ D1) */
                } else if (gyro_cal_ms >= START_CAL_MS) {    /* chỉ đếm mẫu lúc xe đứng yên (gyro_calibrate) */
                    start_cal = false;
                    start_auto_run();
                    X[2] = wrap_pi(X[2] + press_dth);       /* bù góc tay làm xoay xe lúc bấm */
                    last_press_dth = press_dth;
                }
            }
            break;

        case ST_RUN_COMMON:
            track_section_lines();
#if OA_ENABLE
            /* Vật ngẫu nhiên chỉ ở ô 4/5 (x >= 1.2 m) nên chỉ ĐOẠN CUỐI (vào Q) mới có thể bị chắn thật.
             * Các đoạn trước chỉ phản ứng khi dừng gấp: 22/11 11:45 ToF4 thấy sàn, vật ảo chắn đoạn cuối từ xa
             * làm xe lập lại đường sớm ở (95, 80), bỏ quét, kẹt ở khe T2-T5. */
            {
                bool oa_blk = (wp_idx + 1u >= common_end && path_ahead_blocked());
#if PAIR_MODE
                if (pair_route >= 0) oa_blk = false;
#endif
                if (!odo_test && (emergency || oa_blk)) {
                    request_replan();
                    if (state != ST_RUN_COMMON) break;
                }
            }
#endif
#if PAIR_MODE
            if (!odo_test && pair_route < 0 && wp_idx + 2u == common_end) {
                int8_t s4 = pair_state(3u);
                if (s4 == 0) {
                    pair_route = 0;
                    route_id = 0;
                } else if (s4 == 1 && pair_state(0u) >= 0) {
                    int8_t k = (pair_state(0u) == 1) ? 3 : 4;
                    if (k == 3) {
                        stop_now();
                        pair_apply(3, false);
                        break;
                    } else {
                        pair_apply(4, true);
                    }
                } else {
                    Point2D_t P = route[wp_idx];
                    float dP = sqrtf((P.x - X[0]) * (P.x - X[0]) + (P.y - X[1]) * (P.y - X[1]));
                    if (dP <= PAIR_DECIDE_DIST) {
                        stop_now();
                        pair_t0 = tick_ms;
                        t4_still_prev = 0.0f;
                        for (int i = 0; i < NUM_TOF; i++) pair_look_cnt[i] = 0u;
                        state = ST_PAIR_LOOK;
                        break;
                    }
                }
            }
#endif
            motion_step();
            if (route_len > common_end && wp_idx >= common_end) {   /* nhánh đã nối sẵn: qua Q không dừng */
                branch = odo_full ? ODO_FULL_BRANCH : DEFAULT_BRANCH;
                branch_confident = false;
                state = ST_RUN_BRANCH;
                break;
            }
            if (wp_idx >= route_len) {
                if (odo_full || (!q_scan && !odo_test)) {          /* chạy full / không quét: đi thẳng nhánh cố định */
                    branch = odo_full ? ODO_FULL_BRANCH : DEFAULT_BRANCH;
                    branch_confident = false;
                    uint8_t first = route_len;
                    route_append_branch(branch);
                    begin_segment(first);
                    state = ST_RUN_BRANCH;
                } else if (odo_test) { state = ST_FINISH; stop_now(); }   /* test: dừng tại Q */
                else          start_observe();
            }
            break;

#if PAIR_MODE
        case ST_PAIR_LOOK:
            target_v = target_w = 0.0f;
            {
                int8_t s4 = pair_state(3u);
                if (s4 == 0) {
                    pair_route = 0;
                    route_id = 0;
                    state = ST_RUN_COMMON;
                    break;
                }
                if (s4 == 1 && pair_state(0u) >= 0) {
                    int8_t k = (pair_state(0u) == 1) ? 3 : 4;
                    pair_apply(k, false);
                    break;
                }
                /* Xoay nhẹ về -38° để ToF4 nhìn thẳng tâm v4 và ToF1 nhìn thẳng tâm v1 cùng lúc */
                {
                    float h1 = DEG2RAD(-38.0f);
                    if (fabsf(wrap_pi(h1 - X[2])) > ROT_TOL_RAD) rotate_to(h1);
                }
                if ((tick_ms - pair_t0) >= PAIR_LOOK_MS) {
                    request_replan();
                    break;
                }
            }
            break;
#endif

        case ST_REPLAN:                     /* đứng yên chờ vòng lặp chính lập đường xong */
            target_v = target_w = 0.0f;
            if (backup_left > 0.0f) {       /* đang sát vật: lùi thẳng ra cho đủ chỗ xoay rồi mới lập đường */
                backup_left -= fabsf(ds);
                if (backup_left <= 0.0f || tick_ms - backup_t0 > BACKUP_MAX_MS ||
                    OA_DistOccupied(X[0], X[1]) >= OA_ROT_CLEAR + 0.01f) {
                    backup_left = 0.0f;
                    stop_now();
                    plan_sx = X[0];
                    plan_sy = X[1];
                    replan_req = 1;
                } else {
                    target_v = -BACKUP_V;
                }
                break;
            }
            if (replan_res == 1u) {
                route_len = 0;
                for (uint8_t i = 0; i < plan_n && route_len < MAX_ROUTE; i++) {
                    route[route_len].x = plan_buf[i].x;
                    route[route_len].y = plan_buf[i].y;
                    route_len++;
                }
                if (branch < 0) branch = DEFAULT_BRANCH;    /* đánh dấu "đã qua giai đoạn chọn nhánh" */
                route_id = plan_route_id;
                replan_res = 0;
                begin_segment(1);
                state = ST_RUN_BRANCH;
            } else if (replan_res == 2u) {
                replan_res = 0;
                enter_stuck(replan_from);
            }
            break;

        case ST_STUCK:                      /* không tìm được đường: tự xoá vật ảo và thử lại */
            target_v = target_w = 0.0f;
            if (in->gyro_fail) { stuck_ms = 0; break; }     /* gyro chưa đọc lại được: đứng yên chờ */
            if (btn_edge) stuck_retry_now();                /* bấm ngắn = thử lại ngay (kể cả khi đã hết 3 lần tự thử) */
            else stuck_step();
            break;

        case ST_OBSERVE:
            track_section_lines();
            observe_step();
            break;

        case ST_RUN_BRANCH: {
            static float creep = 0.0f;
            track_section_lines();
            if (last_line == (int8_t)NUM_SECTION_LINES - 1) {      /* cả xe đã qua vạch đích */
                state = ST_FINISH;
                stop_now();
                creep = 0.0f;
                break;
            }
#if OA_ENABLE
            {
                bool oa_blk = path_ahead_blocked();
#if PAIR_MODE
                if (pair_route >= 0) oa_blk = false;
#endif
                if (!odo_test && (emergency || oa_blk)) { request_replan(); if (state != ST_RUN_BRANCH) break; }
            }
#endif
            if (wp_idx < route_len) {
                motion_step();
                creep = 0.0f;
            } else {
                /* Hết waypoint mà đuôi xe chưa qua vạch đích: đi thẳng thêm tối đa 15 cm.
                 * 27/11: FINISH_MARGIN_M 7 cm nên thường còn ~5 cm sau điểm cuối A* hoặc nhánh R_k (y = -6.5 cm): đi FINISH_V thay vì V_MIN cho nhanh. */
                target_v = (v_max_rt < FINISH_V) ? v_max_rt : FINISH_V;
                target_w = 0.0f;
                creep += fabsf(ds);
                if (creep > 0.15f) { state = ST_FINISH; stop_now(); creep = 0.0f; }
            }
            break;
        }

        case ST_LIFTED: {
            target_v = target_w = 0.0f;
            bool on_floor = in->ir_adc[0] < IR_LIFT_THRESHOLD || in->ir_adc[1] < IR_LIFT_THRESHOLD ||
                            in->ir_adc[2] < IR_LIFT_THRESHOLD || in->ir_adc[3] < IR_LIFT_THRESHOLD;
            if (btn_edge && on_floor && !arming) arm_begin();   /* đặt xe xong bấm ngắn -> đếm 0.4 s rồi chạy tiếp */
            if (arm_done() && on_floor) {                       /* lại bị nhấc trong lúc đếm -> bỏ, chờ bấm lại */
                ekf_reset_resume();
                X[2] = wrap_pi(X[2] + press_dth);               /* bù góc tay làm xoay xe lúc bấm */
                last_press_dth = press_dth;
                emergency = false;
                odoL_prev = in->enc_left_ticks;
                odoR_prev = in->enc_right_ticks;
                dth_acc = 0.0f;
                if (branch >= 0) {
                    state = ST_RUN_BRANCH;
                } else {
                    state = ST_RUN_COMMON;
                }
            }
            break;
        }

        case ST_FINISH:
            target_v = target_w = 0.0f;
            if (btn_edge) {                 /* bam START sau khi xong luot -> ve cho, do lai bias gyro */
                stop_now();
                ekf_reset(START_POSE.x, START_POSE.y, START_POSE.theta);
                gyro_cal_ms = 0;
                arm_cancel();
                state = ST_IDLE;
            }
            break;

        default:
            target_v = target_w = 0.0f;
            break;
        }
    }

    /* ---------- 6. Lệnh vận tốc -> PI bánh xe ---------- */
    if (state == ST_MANUAL) {
        target_v = in->manual_v;
        target_w = in->manual_w;
    }
    if (state == ST_LIFTED || state == ST_FINISH || state == ST_IDLE ||
        (state == ST_REPLAN && backup_left <= 0.0f) || state == ST_STUCK) {
        stop_now();
    }
    cmd_v = slew(cmd_v, target_v, V_ACC * 0.001f);
    cmd_w = slew(cmd_w, target_w, W_ACC * 0.001f);

    float vL_ref = cmd_v - 0.5f * WHEEL_BASE_M * cmd_w;
    float vR_ref = cmd_v + 0.5f * WHEEL_BASE_M * cmd_w;
    out->pwm_left  = (int16_t)wheel_pi(vL_ref, vL_meas, &integ_L);
    out->pwm_right = (int16_t)wheel_pi(vR_ref, vR_meas, &integ_R);

    /* ---------- 7. LED trạng thái ----------
     * Bit: 0x01 = D1, 0x02 = D5, 0x04 = D4 (HỎNG, không dùng để báo gì), 0x08 = D6.
     * Chỉ dùng D1, D5, D6 để mọi trạng thái đều đọc được. */
    const bool fast = ((tick_ms / 100u) & 1u) != 0u;     /* nháy 5 Hz */
    const bool slow = ((tick_ms / 500u) & 1u) != 0u;     /* nháy 1 Hz */
    uint8_t led;
    switch (state) {
    case ST_MANUAL:     led = 0x09; break;                                  /* D1 + D6 */
    case ST_IDLE:
        if (start_cal) { led = 0x01; break; }                               /* D1 sáng: đang đo bias sau START, không chạm xe */
        if (arming || start_req) { led = fast ? 0x02 : 0x00; break; }      /* D5 nháy nhanh: bỏ tay ra, sắp chạy */
        led = (gyro_cal_ms >= GYRO_CAL_MIN_MS) ? 0x03 : 0x01;              /* D1 = đang đo gyro, D1+D5 = sẵn sàng */
        if (cur_dip & ODO_TEST_DIP_MASK)                  led |= slow ? 0x08 : 0x00;  /* D6 nháy chậm: DIP đang ở chế độ TEST */
        else if ((cur_dip & 0x03u) == Q_SCAN_DIP_VALUE)   led |= 0x08;                /* D6 sáng: DIP bit2 đảo chế độ quét ở Q */
        break;
    case ST_RUN_COMMON: led = 0x02; break;                                  /* D5 */
    case ST_OBSERVE:    led = fast ? 0x0A : 0x00; break;                    /* D5 + D6 nháy */
    case ST_RUN_BRANCH: led = 0x08; break;                                  /* D6 */
    case ST_REPLAN:     led = 0x0A; break;                                  /* D5 + D6 */
    case ST_PAIR_LOOK:  led = 0x0A; break;                                  /* D5 + D6 (giống REPLAN) */
    case ST_STUCK:
        if (stuck_retries >= STUCK_MAX_RETRY) led = fast ? 0x01 : 0x00;    /* D1 nháy nhanh: hết lượt tự gỡ, cần người */
        else led = ((tick_ms / 250u) & 1u) ? 0x01 : 0x0A;                  /* D1 <-> D5+D6: đang chờ tự gỡ */
        break;
    case ST_LIFTED:     led = arming ? (fast ? 0x02 : 0x00)                 /* D5 nháy nhanh: sắp chạy tiếp */
                                     : (fast ? 0x0F : 0x00); break;         /* tất cả nháy: bị nhấc */
    case ST_FINISH:     led = 0x0F; break;                                  /* tất cả sáng đứng */
    default:            led = 0x00; break;
    }
    out->led_mask = led;
}

void RobotCore_GetTelemetry(RobotTelemetry_t *t)
{
    t->state = state;
    t->x = X[0]; t->y = X[1]; t->theta = X[2];
    t->sxx = sqrtf(fmaxf(P[0][0], 0.0f));
    t->syy = sqrtf(fmaxf(P[1][1], 0.0f));
    t->sth = sqrtf(fmaxf(P[2][2], 0.0f));
    t->vL = vL_meas; t->vR = vR_meas;
    t->gyro_bias = gyro_bias;
    t->gyro_cal_ms = gyro_cal_ms;
    t->wp_idx = wp_idx; t->route_len = route_len;
    t->last_line = last_line;
    t->branch = branch;
    for (int k = 0; k < NUM_RANDOM_POS; k++) t->scan_J[k] = scan_J[k];
    t->scan_n = scan_n;
    t->tof_accepted = n_acc; t->tof_rejected = n_rej;
    for (int i = 0; i < NUM_TOF; i++) t->tof_last[i] = tof_last[i];
    t->pwm_left = 0; t->pwm_right = 0;
    t->resume_pose = resume_pose;
    t->branch_confident = branch_confident;
    t->n_occupied = OA_NumOccupied();
    t->n_replans = n_replans;
    t->route_id = route_id;
    t->odo_test = odo_test;
    t->odo_full = odo_full;
    t->q_scan = q_scan;
    t->press_dth = last_press_dth;
    t->v_set = v_max_rt;
    t->run_ms = run_ms;
    t->run_active = run_active;
    t->gyro_rate = gyro_rate_last;
#if PAIR_MODE
    t->pair_route = pair_route;
    for (int i = 0; i < 4; i++) {
        t->pair_occ[i] = pair_occ[i];
        t->pair_free[i] = pair_free[i];
    }
#else
    t->pair_route = -1;
    for (int i = 0; i < 4; i++) {
        t->pair_occ[i] = 0u;
        t->pair_free[i] = 0u;
    }
#endif
}

float RobotCore_GetSpeed(void) { return v_max_rt; }
float RobotCore_GetSpeedCommon(void) { return v_fast_rt; }

static bool speed_settable(void) { return state == ST_IDLE || state == ST_FINISH || state == ST_MANUAL; }
static float speed_clamp(float v) { return (v < V_SET_MIN) ? V_SET_MIN : (v > V_SET_MAX) ? V_SET_MAX : v; }

bool RobotCore_SetSpeed(float v)
{
    if (!speed_settable()) return false;
    v = speed_clamp(v);
    v_fast_rt = speed_clamp(v * (v_fast_rt / v_max_rt));   /* giữ tỉ lệ tuyến chung / ô 4-5 đang dùng */
    v_max_rt  = v;
    return true;
}

bool RobotCore_SetSpeedCommon(float v)
{
    if (!speed_settable()) return false;
    v_fast_rt = speed_clamp(v);
    return true;
}

bool RobotCore_SetSpeedBranch(float v)
{
    if (!speed_settable()) return false;
    v_max_rt = speed_clamp(v);
    return true;
}

/* Cho mô phỏng/log: lấy tuyến đường hiện tại */
uint8_t RobotCore_GetRoute(Point2D_t *dst, uint8_t max)
{
    uint8_t n = (route_len < max) ? route_len : max;
    for (uint8_t i = 0; i < n; i++) dst[i] = route[i];
    return n;
}
