/**
 * @file    test_power.c
 * @brief   Test 9: kiem tra SUT AP NGUON khi motor chay cung luc voi toan bo cam bien.
 *
 * Cach do: ADC1 doc kenh noi bo VREFINT (kenh 17) bang polling, tinh VDDA (~ 3V3 tai chan MCU):
 *     VDDA = 3300 mV * VREFINT_CAL / gia_tri_doc      (VREFINT_CAL do ST ghi san luc xuat xuong o 3.3 V)
 * Dong thoi: 5 ToF doc lien tuc (33 ms/lan), gyro doc ~500 Hz, 4 IR, BT/UART.
 * Motor chay lan luot cac pha A..F (xem bang PH). KHONG in gi trong luc chay (in UART chan vong lap),
 * chi in bang ket qua o cuoi.
 *
 * Gioi han (can biet):
 *  - VREFINT co sai so ~ +-1..2 %, nen nhin SU THAY DOI giua cac pha, khong tin so tuyet doi.
 *  - Vong lap lay mau ~ moi 1.5 ms: gai sut ap ngan hon (vai chuc us) khong bat duoc, tu 3V3 con duoc tu loc.
 *    Muon bat gai nhanh thi dung dao dong ky tai chan 3V3 (xem huong dan).
 *  - Khong do duoc dien ap pin 2S va 5.1 V (khong co kenh ADC) -> do bang dong ho.
 */
#include "main.h"
#include "test_app.h"
#include "motor.h"
#include "mpu6050.h"
#include "vl53l0x.h"
#include "robot_config.h"
#include <math.h>
#include <string.h>

extern ADC_HandleTypeDef hadc1;

#define VREFINT_CAL     (*(const volatile uint16_t *)0x1FFF7A2AUL)   /* STM32F401: gia tri ADC cua VREFINT o 3.3 V */
#define ADC_CH_VREFINT  17u
#define NPH             6

typedef struct { const char *name; int16_t l, r; uint32_t ms; uint32_t flip_ms; } Phase_t;
static const Phase_t PH[NPH] = {
    { "A im lang (chi cam bien)",   0,             0,              3000u, 0u   },
    { "B tien 40%",                 1680,          1680,           2000u, 0u   },
    { "C tien 70%",                 PWM_MAX_DUTY,  PWM_MAX_DUTY,   2000u, 0u   },
    { "D dao chieu 70% moi 250ms",  PWM_MAX_DUTY,  PWM_MAX_DUTY,   3000u, 250u },
    { "E xoay tai cho 70%",         PWM_MAX_DUTY,  -PWM_MAX_DUTY,  2000u, 0u   },
    { "F dung (phanh)",             0,             0,              2000u, 0u   },
};

typedef struct {
    uint32_t v_min, v_max, v_sum, v_n;           /* VDDA, mV */
    uint32_t tn[5], tbad[5], ts[5];              /* ToF: so mau tot, so mau hong, tong mm */
    uint64_t tq[5];                              /* tong binh phuong mm */
    uint32_t g_n, g_err;                         /* gyro */
    int64_t  gs, gq;                             /* mdeg/s */
    uint16_t ir_min[4], ir_max[4];
    uint32_t dur_ms;
} Stat_t;
static Stat_t S[NPH];

typedef struct { uint32_t cr1, cr2, sqr1, sqr2, sqr3, smpr1, smpr2; } AdcSaved_t;

static void adc_poll_begin(AdcSaved_t *s)
{
    HAL_ADC_Stop_DMA(&hadc1);
    s->cr1 = ADC1->CR1;   s->cr2 = ADC1->CR2;
    s->sqr1 = ADC1->SQR1; s->sqr2 = ADC1->SQR2; s->sqr3 = ADC1->SQR3;
    s->smpr1 = ADC1->SMPR1; s->smpr2 = ADC1->SMPR2;

    ADC1->CR1 &= ~ADC_CR1_SCAN;
    ADC1->CR2 &= ~(ADC_CR2_CONT | ADC_CR2_DMA | ADC_CR2_DDS);
    ADC1->SQR1 = 0u;                         /* L = 0 -> 1 chuyen doi moi lan */
    ADC1->SMPR2 |= 0x00000FFFu;              /* kenh 0..3: 480 chu ky */
    ADC1->SMPR1 |= (7u << 21);               /* kenh 17 (VREFINT): 480 chu ky, can >= 10 us */
    ADC->CCR |= ADC_CCR_TSVREFE;             /* bat VREFINT */
    ADC1->CR2 |= ADC_CR2_ADON;
    HAL_Delay(2);
}

static void adc_poll_end(const AdcSaved_t *s)
{
    ADC1->CR2 &= ~ADC_CR2_ADON;
    ADC->CCR &= ~ADC_CCR_TSVREFE;
    ADC1->CR1 = s->cr1;
    ADC1->SQR1 = s->sqr1; ADC1->SQR2 = s->sqr2; ADC1->SQR3 = s->sqr3;
    ADC1->SMPR1 = s->smpr1; ADC1->SMPR2 = s->smpr2;
    ADC1->CR2 = s->cr2;
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)t_ir_raw, 4);              /* tra lai cho Test 2 */
    __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_TC | DMA_IT_HT);
}

static uint16_t adc_read(uint32_t ch)
{
    ADC1->SQR3 = ch;
    ADC1->SR = 0u;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    uint32_t n = 100000u;
    while (((ADC1->SR & ADC_SR_EOC) == 0u) && n) n--;
    return (uint16_t)ADC1->DR;
}

static uint32_t isqrt_var(uint64_t q, uint32_t s, uint32_t n)      /* do lech chuan = sqrt(q/n - (s/n)^2) */
{
    if (n < 2u) return 0u;
    int64_t v = ((int64_t)q * (int64_t)n - (int64_t)s * (int64_t)s) / ((int64_t)n * (int64_t)n);
    return (v > 0) ? (uint32_t)lroundf(sqrtf((float)v)) : 0u;
}

void Test_Power(void)
{
    static VL53L0X_t dev[5];
    uint32_t cal = VREFINT_CAL;
    T_Print("\r\n--- TEST 9: SUT AP NGUON khi motor + cam bien chay ---\r\n"
            "VREFINT_CAL = %lu (ST ghi san, ~1500..1700 la hop le)\r\n"
            "CHUAN BI: pin day; NHAC XE LEN (banh khong cham san) hoac dat tren san co >= 1 m trong;\r\n"
            "  huong 5 ToF vao vat dung yen (thung/ban) cach 20..40 cm de so lieu ToF on dinh.\r\n"
            "  Dong ho do: 3V3 (chan MCU), 5.1V, dau pin 2S. Neu co dao dong ky: kep o 3V3, trigger canh xuong.\r\n"
            "Pha: A im lang 3s, B 40%% 2s, C 70%% 2s, D dao chieu 70%% 3s, E xoay 2s, F dung 2s.\r\n"
            "Bam s = BAT DAU (motor se chay!), q = thoat.\r\n", (unsigned long)cal);
    if (cal < 1000u || cal > 2500u) { T_Print("VREFINT_CAL bat thuong, khong do duoc VDDA. Thoat.\r\n"); return; }
    for (;;) {
        int k = T_GetKey();
        if (T_IsQuit(k)) return;
        if (k == 's') break;
    }

    /* ----- khoi tao MPU + 5 ToF giong firmware chay that ----- */
    uint8_t who = 0;
    bool mpu_ok = MPU6050_Init(&who);
    T_XshutAll(false);
    HAL_Delay(20);
    uint8_t ok_mask = 0;
    for (uint8_t i = 0; i < 5; i++) {
        T_Xshut(i, true);
        HAL_Delay(10);
        dev[i].addr8 = 0x29 << 1;
        bool ok = VL53L0X_SetAddress(&dev[i], (uint8_t)(0x30 + i)) && VL53L0X_Init(&dev[i]) &&
                  VL53L0X_SetTimingBudget(&dev[i], 33000) && VL53L0X_StartContinuous(&dev[i]);
        if (ok) ok_mask |= (uint8_t)(1u << i);
    }
    T_Print("MPU: %s (0x%02X)  ToF dung duoc: 0x%02X (11111b = du 5)\r\n", mpu_ok ? "OK" : "LOI", who, ok_mask);
    T_Print("Chay... (khong in gi cho toi khi xong, ~17 s)\r\n");

    memset(S, 0, sizeof(S));
    for (int p = 0; p < NPH; p++) {
        S[p].v_min = 0xFFFFFFFFu;
        for (int i = 0; i < 4; i++) { S[p].ir_min[i] = 0xFFFFu; S[p].ir_max[i] = 0u; }
    }

    AdcSaved_t sv;
    adc_poll_begin(&sv);

    uint32_t g_min_mv = 0xFFFFFFFFu, g_min_t = 0;
    int g_min_ph = 0;
    bool aborted = false;
    uint32_t t_run = HAL_GetTick();

    for (int p = 0; p < NPH && !aborted; p++) {
        const Phase_t *ph = &PH[p];
        Stat_t *st = &S[p];
        uint32_t t0 = HAL_GetTick(), t_ir = 0;
        int16_t last_l = 0x7FFF, last_r = 0x7FFF;
        for (;;) {
            uint32_t now = HAL_GetTick();
            if (now - t0 >= ph->ms) break;
            if (T_IsQuit(T_GetKey())) { aborted = true; break; }

            /* motor (dao chieu neu pha co flip_ms) */
            int16_t l = ph->l, r = ph->r;
            if (ph->flip_ms && (((now - t0) / ph->flip_ms) & 1u)) { l = (int16_t)-l; r = (int16_t)-r; }
            if (l != last_l || r != last_r) { Motor_Set_PWM(l, r); last_l = l; last_r = r; }

            /* VDDA */
            uint16_t raw = adc_read(ADC_CH_VREFINT);
            if (raw > 0u) {
                uint32_t mv = (3300u * cal) / raw;
                if (mv < st->v_min) st->v_min = mv;
                if (mv > st->v_max) st->v_max = mv;
                st->v_sum += mv; st->v_n++;
                if (mv < g_min_mv) { g_min_mv = mv; g_min_ph = p; g_min_t = now - t_run; }
            }
            /* IR moi 20 ms */
            if (now - t_ir >= 20u) {
                t_ir = now;
                for (uint8_t i = 0; i < 4u; i++) {
                    uint16_t v = adc_read(i);
                    if (v < st->ir_min[i]) st->ir_min[i] = v;
                    if (v > st->ir_max[i]) st->ir_max[i] = v;
                }
            }
            /* gyro */
            float g;
            if (mpu_ok && MPU6050_ReadGyroZ(&g)) {
                int32_t m = (int32_t)(g * 57295.8f);
                st->gs += m; st->gq += (int64_t)m * m; st->g_n++;
            } else if (mpu_ok) st->g_err++;
            /* ToF */
            for (uint8_t i = 0; i < 5u; i++) {
                if (!(ok_mask & (1u << i))) continue;
                bool rdy = false;
                if (!VL53L0X_DataReady(&dev[i], &rdy)) { st->tbad[i]++; continue; }
                if (!rdy) continue;
                uint16_t mm = 0;
                if (!VL53L0X_ReadRangeMM(&dev[i], &mm) || mm == 0u || mm >= 8000u) { st->tbad[i]++; continue; }
                st->tn[i]++; st->ts[i] += mm; st->tq[i] += (uint64_t)mm * mm;
            }
        }
        st->dur_ms = HAL_GetTick() - t0;
    }

    Motor_Set_PWM(0, 0);
    adc_poll_end(&sv);
    T_XshutAll(false);
    if (aborted) T_Print("\r\n>> Bi huy giua chung (bam q). Ket qua cac pha da chay:\r\n");

    /* ----- bang ket qua ----- */
    T_Print("\r\n=== KET QUA (VDDA tinh tu VREFINT, mV) ===\r\n");
    for (int p = 0; p < NPH; p++) {
        const Stat_t *st = &S[p];
        if (st->v_n == 0u) continue;
        uint32_t d = st->dur_ms ? st->dur_ms : 1u;
        T_Print("[%s]\r\n  VDDA min/tb/max = %lu/%lu/%lu mV  (%lu mau, %lu/s)\r\n",
                PH[p].name, (unsigned long)st->v_min, (unsigned long)(st->v_sum / st->v_n),
                (unsigned long)st->v_max, (unsigned long)st->v_n, (unsigned long)(st->v_n * 1000u / d));
        long gmean = (st->g_n) ? (long)(st->gs / (int64_t)st->g_n) : 0;
        float gvar = (st->g_n > 1u) ? ((float)st->gq / (float)st->g_n - (float)gmean * (float)gmean) : 0.0f;
        unsigned long gsd = (gvar > 0.0f) ? (unsigned long)lroundf(sqrtf(gvar)) : 0ul;
        T_Print("  gyro: tb=%ld sd=%lu mdo/s  mau=%lu  loi I2C=%lu\r\n", gmean, gsd,
                (unsigned long)st->g_n, (unsigned long)st->g_err);
        T_Print("  ToF tb(mm): %lu %lu %lu %lu %lu | sd: %lu %lu %lu %lu %lu | hong: %lu %lu %lu %lu %lu\r\n",
                (unsigned long)(st->tn[0] ? st->ts[0] / st->tn[0] : 0u), (unsigned long)(st->tn[1] ? st->ts[1] / st->tn[1] : 0u),
                (unsigned long)(st->tn[2] ? st->ts[2] / st->tn[2] : 0u), (unsigned long)(st->tn[3] ? st->ts[3] / st->tn[3] : 0u),
                (unsigned long)(st->tn[4] ? st->ts[4] / st->tn[4] : 0u),
                (unsigned long)isqrt_var(st->tq[0], st->ts[0], st->tn[0]), (unsigned long)isqrt_var(st->tq[1], st->ts[1], st->tn[1]),
                (unsigned long)isqrt_var(st->tq[2], st->ts[2], st->tn[2]), (unsigned long)isqrt_var(st->tq[3], st->ts[3], st->tn[3]),
                (unsigned long)isqrt_var(st->tq[4], st->ts[4], st->tn[4]),
                (unsigned long)st->tbad[0], (unsigned long)st->tbad[1], (unsigned long)st->tbad[2],
                (unsigned long)st->tbad[3], (unsigned long)st->tbad[4]);
        T_Print("  IR dao dong (max-min): %u %u %u %u   (max: %u %u %u %u)\r\n",
                st->ir_max[0] - st->ir_min[0], st->ir_max[1] - st->ir_min[1],
                st->ir_max[2] - st->ir_min[2], st->ir_max[3] - st->ir_min[3],
                st->ir_max[0], st->ir_max[1], st->ir_max[2], st->ir_max[3]);
    }
    if (S[0].v_n > 0u && g_min_mv != 0xFFFFFFFFu) {
        uint32_t idle = S[0].v_sum / S[0].v_n;
        T_Print("\r\n>> VDDA thap nhat = %lu mV (pha %c, t=%lu ms). TB luc im lang = %lu mV => sut toi da %ld mV\r\n",
                (unsigned long)g_min_mv, 'A' + g_min_ph, (unsigned long)g_min_t, (unsigned long)idle,
                (long)idle - (long)g_min_mv);
        T_Print("   Goi y doc: < 2700 mV la ngoai thong so 84 MHz/2 WS; sut > 150 mV khi motor chay la dang ngo;\r\n"
                "   so sanh sd cua ToF/gyro va 'hong' giua pha A voi B..E: tang ro rang = nhieu/sut ap anh huong cam bien.\r\n"
                "   (Day la uoc luong, sai so VREFINT ~ 1..2 %%. Doi chieu voi dong ho / dao dong ky.)\r\n");
    }
    T_Print("Bam phim de ve menu.\r\n");
    while (T_GetKey() < 0) { }
}
