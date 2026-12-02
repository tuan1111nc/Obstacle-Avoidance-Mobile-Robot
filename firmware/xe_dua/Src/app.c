/**
 * @file    app.c
 * @brief   Lớp ghép nối (Port): khởi động ngoại vi, vòng lặp chính đọc I2C,
 *          ngắt TIM5 1 kHz gọi RobotCore, in log.
 *
 * Luồng dữ liệu:
 *   main loop (I2C chậm)  --ghi-->  g_shared (gyro, ToF)  --chép trong ngắt-->  SensorFrame
 *   ngắt TIM5 1 kHz       --đọc encoder/IR/nút + g_shared--> RobotCore_Step_1ms --> PWM, LED
 */
#include "main.h"
#include "app.h"
#include "robot_core.h"
#include "obstacle_avoid.h"
#include "robot_config.h"
#include "motor.h"
#include "mpu6050.h"
#include "tof_array.h"
#include "comm.h"
#include "bringup.h"
#include <stdio.h>
#include <string.h>

extern ADC_HandleTypeDef hadc1;
extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim5;

/* Buffer DMA của ADC (4 kênh IR), DMA ghi liên tục ở chế độ circular */
uint16_t ir_adc_raw[4] __attribute__((aligned(4)));

/* Dữ liệu main loop chia sẻ cho ngắt */
typedef struct {
    float    gyro_z_rad_s;
    float    tof_m[NUM_TOF];
    uint32_t tof_seq[NUM_TOF];
} SharedData_t;
static volatile SharedData_t g_shared;

static volatile bool   g_running;       /* true sau khi bật ngắt TIM5 */
static bool            g_bringup;       /* giữ START khi bật nguồn -> chế độ test phần cứng */
static ActuatorCmd_t   g_cmd;
static int32_t         g_enc_right_32;
static uint16_t        g_prev_tim1;
static volatile uint32_t g_isr_max_us;  /* thời gian ngắt lâu nhất (us, đo bằng bộ đếm chu kỳ DWT, không bị chặn ở 999) */
static volatile uint32_t g_isr_ticks;   /* số lần ngắt 1 kHz đã chạy */
/* Đếm nhịp ngắt bị LỠ: so số lần ngắt với thời gian thật đo bằng DWT->CYCCNT (đếm chu kỳ CPU bằng phần cứng,
 * không phụ thuộc ngắt nào). SysTick có ưu tiên thấp hơn TIM5 nên cũng có thể lỡ nhịp -> không dùng làm mốc. */
static uint64_t        g_cyc_total;
static uint32_t        g_cyc_last;
static uint32_t        g_isr_miss;

static void isr_miss_update(void)
{
    uint32_t c = DWT->CYCCNT;
    g_cyc_total += (uint32_t)(c - g_cyc_last);          /* gọi ít nhất 1 lần/51 s (CYCCNT 32-bit ở 84 MHz) */
    g_cyc_last = c;
    uint32_t expected = (uint32_t)(g_cyc_total / (SystemCoreClock / 1000u));
    uint32_t got = g_isr_ticks;
    g_isr_miss = (expected > got + 1u) ? (expected - got - 1u) : 0u;   /* chừa 1 nhịp lệch pha */
}

#define OA_MAX_OCC_PRINT 96              /* = OA_MAX_OCC trong obstacle_avoid.c */
static uint32_t        gyro_err_cnt;
static volatile uint32_t g_gyro_ok_ms;   /* lần cuối đọc gyro thành công (HAL_GetTick) */
static uint32_t        i2c_recover_cnt;

/* Gỡ bus I2C1 bị treo: thiết bị (MPU/ToF) giữ SDA thấp khi MCU reset/lỗi giữa chừng một lần đọc.
 * Phát tối đa 9 xung SCL cho thiết bị nhả SDA, tạo STOP, rồi khởi động lại khối I2C (SWRST). */
static void i2c_delay(void) { for (volatile int i = 0; i < 60; i++) { } }
static void i2c1_recover(void)
{
    GPIO_InitTypeDef g = {0};
    HAL_I2C_DeInit(&hi2c1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    i2c_delay();
    for (int i = 0; i < 9 && HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_RESET; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET); i2c_delay();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   i2c_delay();
    }
    /* STOP: SDA lên khi SCL đang cao */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET); i2c_delay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET); i2c_delay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   i2c_delay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);   i2c_delay();
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    HAL_I2C_Init(&hi2c1);                       /* gọi lại MspInit: PB8/PB9 về AF I2C */
    i2c_recover_cnt++;
}
static uint8_t         who_am_i;
static uint8_t         tof_mask;

/* ======================= ĐỌC NÚT / CÔNG TẮC ======================= */
static bool pin_low(GPIO_TypeDef *port, uint16_t pin)
{
    return HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET;
}

/* ======================= KHỞI ĐỘNG ======================= */
void App_Init(void)
{
    char buf[128];

    Motor_Init();                                       /* PWM chạy, motor phanh */
    i2c1_recover();                                     /* bus I2C có thể đang treo do reset giữa lúc đọc */
    HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET);

    /* Giữ START khi bật nguồn -> chế độ bring-up.
     * 28/11: phải giữ LIÊN TỤC BRINGUP_HOLD_MS (trước chỉ đọc 1 lần: nhiễu hoặc tay còn chạm START lúc bấm RST
     * là vào chế độ test, không chạy thi). Nhả ra sớm (hoặc nhiễu ngắn) -> chạy bình thường ngay. */
    g_bringup = false;
    if (pin_low(BTN_START_GPIO_Port, BTN_START_Pin)) {
        uint32_t t0 = HAL_GetTick();
        uint32_t high_ms = 0, t_prev = t0;
        g_bringup = true;
        while (HAL_GetTick() - t0 < BRINGUP_HOLD_MS) {
            uint32_t now = HAL_GetTick();
            if (!pin_low(BTN_START_GPIO_Port, BTN_START_Pin)) {
                high_ms += now - t_prev;
                if (high_ms >= 20u) { g_bringup = false; break; }   /* nhả > 20 ms = không phải giữ có chủ đích */
            } else {
                high_ms = 0;
            }
            t_prev = now;
        }
    }

    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)ir_adc_raw, 4);
    /* ADC chạy liên tục -> ngắt DMA sẽ xảy ra hàng chục nghìn lần/giây.
     * Ta chỉ cần buffer luôn mới, nên TẮT ngắt DMA để không tốn CPU. */
    __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_TC | DMA_IT_HT);

    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);

    Comm_Init();
    HAL_Delay(50);
    Comm_PrintWait("\r\n=== XE_DUA KHOI DONG ===\r\n");

    /* Nguyen nhan reset (doc RCC->CSR roi xoa). PIN luon bat kem moi kieu reset.
     * POR = vua cap nguon; BOR (khong POR) = SUT AP nguon; chi PIN = chan NRST bi keo (nut RST / nhieu). */
    {
        uint32_t csr = RCC->CSR;
        snprintf(buf, sizeof(buf), "Reset:%s%s%s%s%s%s%s\r\n",
                 (csr & RCC_CSR_PORRSTF)  ? " POR(cap nguon)" : "",
                 (csr & RCC_CSR_BORRSTF) && !(csr & RCC_CSR_PORRSTF) ? " BOR(SUT AP NGUON!)" : "",
                 (csr & RCC_CSR_PINRSTF) && !(csr & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF | RCC_CSR_SFTRSTF |
                                                     RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF))
                                                     ? " PIN(nut RST hoac NHIEU chan NRST)" : "",
                 (csr & RCC_CSR_SFTRSTF)  ? " SW" : "",
                 (csr & RCC_CSR_IWDGRSTF) ? " IWDG" : "",
                 (csr & RCC_CSR_WWDGRSTF) ? " WWDG" : "",
                 (csr & RCC_CSR_LPWRRSTF) ? " LPWR" : "");
        Comm_PrintWait(buf);
        __HAL_RCC_CLEAR_RESET_FLAGS();
        extern volatile uint8_t g_clk_hsi_fallback;   /* main.c Error_Handler */
        if (g_clk_hsi_fallback) Comm_PrintWait("CLOCK: HSI DU PHONG (thach anh 25 MHz KHONG KHOI DONG!)\r\n");
    }

    bool mpu_ok = MPU6050_Init(&who_am_i);
    snprintf(buf, sizeof(buf), "MPU6050: %s WHO_AM_I=0x%02X\r\n", mpu_ok ? "OK" : "LOI", who_am_i);
    Comm_PrintWait(buf);

    tof_mask = TofArray_InitAll();
    snprintf(buf, sizeof(buf), "ToF mask=0x%02X (0x1F = du 5 cam bien), dang dung 0x%02X\r\n",
             tof_mask, (unsigned)TOF_USE_MASK);
    Comm_PrintWait(buf);
    snprintf(buf, sizeof(buf), "DIP bit1=%s bit2=%s -> %s\r\n",
             pin_low(DIP_BIT1_GPIO_Port, DIP_BIT1_Pin) ? "ON" : "OFF",
             pin_low(DIP_BIT2_GPIO_Port, DIP_BIT2_Pin) ? "ON" : "OFF",
             pin_low(DIP_BIT1_GPIO_Port, DIP_BIT1_Pin) ? "!!! CHE DO TEST, KHONG PHAI CHAY THI !!!"
             : (((Q_SCAN_ENABLE != 0) != pin_low(DIP_BIT2_GPIO_Port, DIP_BIT2_Pin)) ? "THI, co quet o Q" : "THI, KHONG quet o Q"));
    Comm_PrintWait(buf);
    if ((tof_mask & TOF_USE_MASK) != TOF_USE_MASK) {
        Comm_PrintWait("!!! CANH BAO: co ToF dang dung nhung KHONG khoi dong duoc -> kiem tra day/nguon !!!\r\n");
        /* Bao bang den (khong can nhin log): D1 va D6 nhay xen ke nhanh 3 s */
        for (int i = 0; i < 15; i++) {
            HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, (i & 1) ? GPIO_PIN_RESET : GPIO_PIN_SET);
            HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, (i & 1) ? GPIO_PIN_SET : GPIO_PIN_RESET);
            HAL_Delay(200);
        }
        HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);
    }

    if (g_bringup) {
        Comm_PrintWait("CHE DO BRING-UP (chon bai test bang DIP)\r\n");
        Bringup_Init();
        return;                                         /* KHÔNG bật ngắt điều khiển */
    }

    g_prev_tim1 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    g_enc_right_32 = 0;
    RobotCore_Init();
    g_gyro_ok_ms = HAL_GetTick();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;      /* bật bộ đếm chu kỳ DWT */
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    g_isr_ticks = 0;
    g_cyc_total = 0;
    g_cyc_last = DWT->CYCCNT;
    g_running = true;
    HAL_TIM_Base_Start_IT(&htim5);                      /* bật ngắt 1 kHz CUỐI CÙNG */
}

/* ======================= VÒNG LẶP CHÍNH ======================= */
static void print_telemetry(void)
{
    static const char *ST_NAME[] = {"MANUAL", "IDLE", "RUN_C", "OBSERVE", "RUN_B", "LIFTED", "FINISH", "REPLAN", "STUCK", "PAIR_LOOK"};
    RobotTelemetry_t t;
    char buf[200];

    static bool q_printed = false;
    static uint8_t n_sent = 0;

    if (!Comm_TxReady()) return;                        /* UART còn bận dòng trước: chờ lượt sau, không làm mất dòng sự kiện */

    __disable_irq();
    RobotCore_GetTelemetry(&t);
    __enable_irq();

    /* Mỗi lần chỉ gửi 1 dòng (UART bận thì dòng sau bị bỏ). */
    if (t.state == ST_LIFTED && ((HAL_GetTick() / 100u) & 1u)) {
        snprintf(buf, sizeof(buf), ">> DAT XE: x=%ld y=%ld huong=%ld do (mm)\r\n",
                 (long)(t.resume_pose.x * 1000.0f), (long)(t.resume_pose.y * 1000.0f),
                 (long)(t.resume_pose.theta * 57.2958f));
        Comm_Print(buf);
        return;
    }
    /* Test odometry: đã dừng tại Q -> in kết quả mỗi giây (để kịp đọc / chép) */
    if (t.odo_test && t.state == ST_FINISH) {
        if ((HAL_GetTick() % 1000u) >= 100u) return;
        const Point2D_t *q = t.odo_full ? &ROUTE_BRANCH[ODO_FULL_BRANCH][ROUTE_BRANCH_LEN[ODO_FULL_BRANCH] - 1u]
                                        : &ROUTE_COMMON[ROUTE_COMMON_LEN - 1u];
        snprintf(buf, sizeof(buf),
                 ">> TEST ODO XONG%s: xe tin x=%ld y=%ld mm, huong=%ld (do x10) | muc tieu %s=(%ld,%ld) mm | bias=%ld mdeg/s\r\n",
                 t.odo_full ? " (FULL, qua vach dich)" : "",
                 (long)(t.x * 1000.0f), (long)(t.y * 1000.0f), (long)(t.theta * 572.958f),
                 t.odo_full ? "cuoi nhanh" : "Q",
                 (long)(q->x * 1000.0f), (long)(q->y * 1000.0f),
                 (long)(t.gyro_bias * 57295.8f));
        Comm_Print(buf);
        return;
    }
    /* Vua bam START: in 1 dong tom tat che do de biet chac xe dang chay che do nao */
    static MissionState_t prev_state = ST_IDLE;
    bool just_started = (prev_state == ST_IDLE && t.state != ST_IDLE && t.state != ST_MANUAL);
    prev_state = t.state;
    if (just_started) {
        snprintf(buf, sizeof(buf), ">> BAT DAU: %s | quet Q: %s | ToF mask 0x%02X | tay xoay xe %ld (do x10)\r\n",
                 t.odo_full ? "TEST ODO FULL" : (t.odo_test ? "TEST ODO toi Q" : "THI"),
                 t.q_scan ? "CO" : "KHONG", (unsigned)TOF_USE_MASK,
                 (long)(t.press_dth * 572.958f));
        Comm_Print(buf);
        return;
    }
    /* Trả lời lệnh tốc độ từ Bluetooth */
    int8_t ack = Comm_TakeSpeedAck();
    if (ack >= 0) {
        snprintf(buf, sizeof(buf), ">> TOC DO: o4/5 %ld mm/s, tuyen chung %ld mm/s%s\r\n", (long)(t.v_set * 1000.0f + 0.5f),
                 (long)(RobotCore_GetSpeedCommon() * 1000.0f + 0.5f),
                 ack ? "" : " (TU CHOI: xe dang chay, chi doi duoc khi CHO / VE DICH)");
        Comm_Print(buf);
        return;
    }
    /* In luoi vat (o 2 cm) khi vao STUCK hoac doi tuyen: chup lai roi in dan moi lan 1 dong */
    static Point2D_t grid[OA_MAX_OCC_PRINT];
    static uint8_t grid_n = 0, grid_i = 0, grid_k = 0;
    static const char *grid_why = "";
    static MissionState_t prev_st2 = ST_IDLE;
    static int8_t prev_route_g = -1;
    bool to_stuck = (t.state == ST_STUCK && prev_st2 != ST_STUCK);
    bool new_route = (t.route_id != prev_route_g && t.route_id >= 0);
    prev_st2 = t.state;
    prev_route_g = (t.state == ST_IDLE) ? -1 : t.route_id;
    if (to_stuck || new_route) {
        __disable_irq();
        grid_n = OA_GetOccupied(grid, OA_MAX_OCC_PRINT);
        __enable_irq();
        grid_i = 0; grid_k = 0;
        grid_why = to_stuck ? "STUCK" : "TUYEN";
        if (grid_n == 0) {
            snprintf(buf, sizeof(buf), ">> LUOI %s: 0 o\r\n", grid_why);
            Comm_Print(buf);
            return;
        }
    }
    if (grid_i < grid_n) {
        uint8_t parts = (uint8_t)((grid_n + 11u) / 12u);
        int len = snprintf(buf, sizeof(buf), ">> LUOI %s %u/%u (%u o, cm):", grid_why, (unsigned)(grid_k + 1u), (unsigned)parts, (unsigned)grid_n);
        for (uint8_t j = 0; j < 12u && grid_i < grid_n && len < (int)sizeof(buf) - 12; j++, grid_i++)
            len += snprintf(buf + len, sizeof(buf) - (size_t)len, " %ld,%ld",
                            (long)(grid[grid_i].x * 100.0f + 0.5f), (long)(grid[grid_i].y * 100.0f + 0.5f));
        snprintf(buf + len, sizeof(buf) - (size_t)len, "\r\n");
        grid_k++;
        Comm_Print(buf);
        return;
    }
    /* Chot / bo chot vat ngau nhien (OA_SINGLE_LOCK) */
    {
        static bool prev_lk = false;
        float lx = 0.0f, ly = 0.0f;
        __disable_irq();
        bool lk = OA_Locked(&lx, &ly);
        __enable_irq();
        if (lk != prev_lk) {
            prev_lk = lk;
            if (lk) snprintf(buf, sizeof(buf), ">> CHOT VAT: tam %ld,%ld cm, xe x=%ld y=%ld mm\r\n",
                             (long)(lx * 100.0f + 0.5f), (long)(ly * 100.0f + 0.5f), (long)(t.x * 1000.0f), (long)(t.y * 1000.0f));
            else    snprintf(buf, sizeof(buf), ">> BO CHOT VAT (tia trong di qua / STUCK)\r\n");
            Comm_Print(buf);
            return;
        }
    }
    if (t.state == ST_IDLE) q_printed = false;          /* luot moi: in lai ket qua quet o Q */
#if PAIR_MODE
    {
        static int8_t prev_pair = -1;
        static bool pair_fb_printed = false;
        static MissionState_t prev_pair_st = ST_IDLE;
        if (t.state == ST_IDLE) { prev_pair = -1; pair_fb_printed = false; }
        bool pair_timeout = (prev_pair_st == ST_PAIR_LOOK && t.state == ST_REPLAN && t.pair_route < 0 && !pair_fb_printed);
        prev_pair_st = t.state;
        if (t.pair_route >= 0 && t.pair_route != prev_pair) {
            prev_pair = t.pair_route;
            int v4 = (t.pair_route == 0) ? 0 : 1;
            int v1 = (t.pair_route == 3) ? 1 : ((t.pair_route == 4) ? 0 : -1);
            char rc = (t.pair_route == 0) ? 'G' : ((t.pair_route == 3) ? 'Y' : 'X');
            snprintf(buf, sizeof(buf),
                     ">> CAP VAT: v4=%d v1=%d (phieu co/trong v4 %u/%u, v1 %u/%u) -> TUYEN %c\r\n",
                     v4, v1, (unsigned)t.pair_occ[3], (unsigned)t.pair_free[3],
                     (unsigned)t.pair_occ[0], (unsigned)t.pair_free[0], rc);
            Comm_Print(buf);
            return;
        }
        if (pair_timeout) {
            pair_fb_printed = true;
            snprintf(buf, sizeof(buf), ">> CAP VAT: CHUA RO sau 1.5 s -> LAP DUONG\r\n");
            Comm_Print(buf);
            return;
        }
    }
#endif
    /* Moi lan doi duong: in ten tuyen dang di */
    static int8_t prev_route = -1;
    if (t.state == ST_IDLE) prev_route = -1;
    if (t.route_id != prev_route) {
        static const char *const RN[] = { "G (thang x=127)", "B (qua khe T12-T17)", "R (cheo tren T12)", "Y (vong tren T5)", "X (ngang duoi T5, tren T12)", "A* (ca 5 tuyen bi chan)" };   /* chi so = CORRIDOR[] trong map_data.c, ROUTE_ASTAR = A* */
        prev_route = t.route_id;
        if (t.route_id >= 0 && t.route_id <= ROUTE_ASTAR) {
            snprintf(buf, sizeof(buf), ">> TUYEN: %s, tai x=%ld y=%ld mm\r\n", RN[t.route_id], (long)(t.x * 1000.0f), (long)(t.y * 1000.0f));
            Comm_Print(buf);
            return;
        }
    }
    if (t.state == ST_RUN_BRANCH && !q_printed) {
        q_printed = true;
        /* Quét ở Q chỉ để NHÌN (đánh dấu vật vào lưới), không chọn R0–R3. Không quét thì n=0. */
        snprintf(buf, sizeof(buf), ">> Q: nhin n=%u mau, vat=%u o -> %s\r\n", t.scan_n, t.n_occupied,
                 (t.state == ST_REPLAN || t.n_replans > 0u) ? "LAP DUONG A*" : "di duong mac dinh");
        Comm_Print(buf);
        return;
    }

    /* Cứ 3 dòng thì 1 dòng cảm biến SEN (cho biểu đồ dashboard):
     * t = ms lượt chạy, run = đang bấm giờ, v = tốc độ trần mm/s, ir = ADC 4 IR (IR0..IR3),
     * vl/vr = tốc độ bánh mm/s (encoder), gz = gyro độ/s x10 (đã trừ bias),
     * tq = số mẫu mới của từng ToF (tăng dần), ge = số lần đọc gyro lỗi từ lúc bật */
    if (++n_sent >= 3u) {
        n_sent = 0;
        uint32_t tq[NUM_TOF];
        __disable_irq();
        for (int i = 0; i < NUM_TOF; i++) tq[i] = g_shared.tof_seq[i];
        __enable_irq();
        snprintf(buf, sizeof(buf),
                 "SEN t=%lu run=%u v=%ld ir=[%u %u %u %u] vl=%ld vr=%ld gz=%ld tq=[%lu %lu %lu %lu %lu] ge=%lu\r\n",
                 (unsigned long)t.run_ms, t.run_active ? 1u : 0u, (long)(t.v_set * 1000.0f + 0.5f),
                 (unsigned)ir_adc_raw[0], (unsigned)ir_adc_raw[1], (unsigned)ir_adc_raw[2], (unsigned)ir_adc_raw[3],
                 (long)(t.vL * 1000.0f), (long)(t.vR * 1000.0f), (long)(t.gyro_rate * 572.958f),
                 (unsigned long)tq[0], (unsigned long)tq[1], (unsigned long)tq[2], (unsigned long)tq[3], (unsigned long)tq[4],
                 (unsigned long)gyro_err_cnt);
        Comm_Print(buf);
        return;
    }

    /* In số nguyên (mm, độ x10) để không cần printf float */
    snprintf(buf, sizeof(buf),
             "%s%s x=%ld y=%ld th=%ld sd=%ld wp=%u/%u ln=%d br=%d%s vat=%u rp=%u tof=[%ld %ld %ld %ld %ld] acc=%lu rej=%lu isr=%luus lo=%lu\r\n",
             ST_NAME[t.state], t.odo_test ? "[ODO]" : "",
             (long)(t.x * 1000.0f), (long)(t.y * 1000.0f), (long)(t.theta * 572.958f),
             (long)(t.sxx * 1000.0f + t.syy * 1000.0f),
             t.wp_idx, t.route_len, t.last_line, t.branch,
             t.branch_confident ? "" : "?", t.n_occupied, t.n_replans,
             (long)(t.tof_last[0] * 1000.0f), (long)(t.tof_last[1] * 1000.0f), (long)(t.tof_last[2] * 1000.0f),
             (long)(t.tof_last[3] * 1000.0f), (long)(t.tof_last[4] * 1000.0f),
             (unsigned long)t.tof_accepted, (unsigned long)t.tof_rejected,
             (unsigned long)g_isr_max_us, (unsigned long)g_isr_miss);
    Comm_Print(buf);
}

void App_Loop(void)
{
    if (g_bringup) {
        Bringup_Loop();
        return;
    }

    static uint32_t t_gyro = 0, t_log = 0;
    uint32_t now = HAL_GetTick();

    /* Gyro mỗi 2 ms (500 Hz) */
    if (now - t_gyro >= 2u) {
        t_gyro = now;
        float g;
        if (MPU6050_ReadGyroZ(&g)) {
            g_shared.gyro_z_rad_s = g;          /* ghi 32-bit là nguyên tử trên Cortex-M4 */
            g_gyro_ok_ms = now;
        } else {
            gyro_err_cnt++;
            static uint32_t t_rec = 0;
            if (now - g_gyro_ok_ms >= 10u && now - t_rec >= 100u) {    /* lỗi liên tục: gỡ bus, tối đa 10 lần/s */
                t_rec = now;
                i2c1_recover();
                if (Comm_TelemetryEnabled()) Comm_Print(">> LOI GYRO/I2C: da go bus\r\n");
            }
        }
    }

    /* ToF: kiểm tra 1 cảm biến mỗi lượt, không chặn */
    uint8_t idx;
    float d;
    if (TofArray_Poll(&idx, &d)) {
        __disable_irq();                        /* ghi cặp (giá trị, số thứ tự) nhất quán */
        g_shared.tof_m[idx] = d;
        g_shared.tof_seq[idx]++;
        __enable_irq();
    }

    /* Lớp 2: lập lại đường (A*, ~50-150 ms) khi ngắt yêu cầu. Xe đứng yên trong lúc chờ. */
    RobotCore_Background();

    /* Log 10 Hz */
    if (now - t_log >= 100u) {
        t_log = now;
        isr_miss_update();
        if (Comm_TelemetryEnabled()) print_telemetry();
    }
}

/* ======================= NGẮT TIM5 – 1 kHz ======================= */
static void control_tick_1ms(void)
{
    uint32_t t_start = DWT->CYCCNT;
    g_isr_ticks++;
    SensorFrame_t f;

    /* Encoder phải: TIM1 16-bit -> mở rộng 32-bit bằng hiệu số có dấu */
    uint16_t cur = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    g_enc_right_32 += (int16_t)(cur - g_prev_tim1);
    g_prev_tim1 = cur;

    f.enc_left_ticks  = ENC_LEFT_SIGN  * (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
    f.enc_right_ticks = ENC_RIGHT_SIGN * g_enc_right_32;

    /* Ngắt này ưu tiên cao hơn main loop -> đọc g_shared không bị chen ngang */
    f.gyro_z_rad_s = g_shared.gyro_z_rad_s;
    for (int i = 0; i < NUM_TOF; i++) {
        f.tof_m[i]   = g_shared.tof_m[i];
        f.tof_seq[i] = g_shared.tof_seq[i];
    }
    for (int i = 0; i < 4; i++) f.ir_adc[i] = ir_adc_raw[i];

    f.btn_start = pin_low(BTN_START_GPIO_Port, BTN_START_Pin);
    f.auto_mode = pin_low(SW_MODE_GPIO_Port, SW_MODE_Pin);          /* [ĐO] đảo nếu ngược */
    f.dip = (uint8_t)((pin_low(DIP_BIT2_GPIO_Port, DIP_BIT2_Pin) << 1) |
                       pin_low(DIP_BIT1_GPIO_Port, DIP_BIT1_Pin));
    Comm_GetManual(&f.manual_v, &f.manual_w);
    f.gyro_fail = (HAL_GetTick() - g_gyro_ok_ms > GYRO_FAIL_MS) ? 1u : 0u;

    RobotCore_Step_1ms(&f, &g_cmd);
    Motor_Set_PWM(g_cmd.pwm_left, g_cmd.pwm_right);

    HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, (g_cmd.led_mask & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, (g_cmd.led_mask & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, (g_cmd.led_mask & 0x04)  /* LED2 = D4 (dang hong) */ ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, (g_cmd.led_mask & 0x08) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    uint32_t dt = (DWT->CYCCNT - t_start) / (SystemCoreClock / 1000000u);   /* us */
    if (dt > g_isr_max_us) g_isr_max_us = dt;
}

/* Callback HAL – tên cố định. Nếu main.c đã có hàm này (khi chọn TIMx làm
 * Timebase Source) thì XOÁ bản trong main.c hoặc đổi Timebase về SysTick. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM5 && g_running) {
        control_tick_1ms();
    }
}
