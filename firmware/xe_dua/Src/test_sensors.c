/**
 * @file    test_sensors.c
 * @brief   Test 6 (MPU6050) và Test 7 (5 x VL53L0X).
 */
#include "main.h"
#include "test_app.h"
#include "mpu6050.h"
#include "vl53l0x.h"
#include "robot_config.h"
#include <math.h>

extern I2C_HandleTypeDef hi2c1;

/* ============================== 6. MPU6050 ============================== */
void Test_Mpu6050(void)
{
    uint8_t who = 0;
    T_Print("\r\n--- TEST MPU6050 ---\r\n");
    if (!MPU6050_Init(&who)) {
        T_Print("Khong doc duoc MPU6050 tai 0x68 (WHO_AM_I=0x%02X). Chay test 5 (quet I2C) truoc.\r\n", who);
        T_Print("Neu thay 0x69 thay vi 0x68: chan AD0 cua module dang noi len 3.3V.\r\nBam phim de ve menu.\r\n");
        while (T_GetKey() < 0) { }
        return;
    }
    T_Print("WHO_AM_I=0x%02X OK. De xe DUNG YEN 2 giay de do bias...\r\n", who);

    /* Đo bias và nhiễu trong 2 s (1000 mẫu, 2 ms/mẫu) */
    float sum = 0, sum2 = 0, g;
    int n = 0, err = 0;
    for (int i = 0; i < 1000; i++) {
        if (MPU6050_ReadGyroZ(&g)) { float d = g * 57.2958f; sum += d; sum2 += d * d; n++; } else err++;
        HAL_Delay(2);
    }
    float bias = (n > 0) ? sum / (float)n : 0.0f;
    float sd   = (n > 1) ? sqrtf(fmaxf(sum2 / (float)n - bias * bias, 0.0f)) : 0.0f;
    T_Print("Bias = %ld mdo/s   Nhieu (do lech chuan) = %ld mdo/s   Loi I2C = %d/1000   (1 mdo/s = 0.001 do/s)\r\n",
            (long)(bias * 1000.0f), (long)(sd * 1000.0f), err);
    T_Print("  -> |bias| thuong < 3000 mdo/s, nhieu < 100 mdo/s. Loi I2C phai = 0.\r\n");
    T_Print("Bay gio xoay xe tren san. Xoay 1 vong NGUOC chieu kim dong ho -> goc ~ +360.\r\n"
            "Xoay 10 vong roi tinh GYRO_SCALE = 3600 / goc. z = ve 0, q = thoat\r\n");

    float angle = 0.0f;
    uint32_t last = HAL_GetTick(), t_print = 0;
    for (;;) {
        int k = T_GetKey();
        if (T_IsQuit(k)) return;
        if (k == 'z') angle = 0.0f;
        uint32_t now = HAL_GetTick();
        if (now - last >= 2u) {
            float dt = (float)(now - last) * 0.001f;
            last = now;
            if (MPU6050_ReadGyroZ(&g)) angle += (g * 57.2958f - bias) * dt * (float)GYRO_SIGN;
        }
        if (now - t_print >= 200u) {
            t_print = now;
            T_Print("toc do = %5ld do/s   goc = %6ld do\r\n", (long)(g * 57.2958f - bias), (long)angle);
        }
    }
}

/* ============================== 7. VL53L0X ============================== */
void Test_Tof(void)
{
    static VL53L0X_t dev[5];
    T_Print("\r\n--- TEST 5 ToF VL53L0X ---\r\n");

    /* Bước 1: từng con một ở địa chỉ mặc định */
    T_XshutAll(false);
    HAL_Delay(20);
    T_Print("Buoc 1: bat tung cam bien, kiem tra o dia chi 0x29\r\n");
    for (uint8_t i = 0; i < 5; i++) {
        T_Xshut(i, true);
        HAL_Delay(10);
        VL53L0X_t d = { .addr8 = 0x29 << 1 };
        uint8_t id = 0;
        bool ok = VL53L0X_ReadModelId(&d, &id) && id == 0xEE;
        T_Print("  ToF%u (XSHUT%u, PC%u): %s ModelID=0x%02X\r\n", i + 1, i + 1, 8 + i, ok ? "OK " : "LOI", id);
        T_Xshut(i, false);
        HAL_Delay(5);
    }

    /* Bước 2: đổi địa chỉ, khởi tạo đầy đủ, đo liên tục */
    T_Print("Buoc 2: doi dia chi 0x30..0x34, khoi tao day du, do lien tuc\r\n");
    uint8_t ok_mask = 0;
    for (uint8_t i = 0; i < 5; i++) {
        T_Xshut(i, true);
        HAL_Delay(10);
        dev[i].addr8 = 0x29 << 1;
        uint32_t t0 = HAL_GetTick();
        bool ok = VL53L0X_SetAddress(&dev[i], (uint8_t)(0x30 + i)) &&
                  VL53L0X_Init(&dev[i]) &&
                  VL53L0X_SetTimingBudget(&dev[i], 33000) &&
                  VL53L0X_StartContinuous(&dev[i]);
        if (ok) ok_mask |= (uint8_t)(1u << i);
        T_Print("  ToF%u @0x%02X: %s (%lu ms)\r\n", i + 1, 0x30 + i, ok ? "khoi tao OK" : "khoi tao LOI",
                (unsigned long)(HAL_GetTick() - t0));
    }
    T_Leds(ok_mask & 0x0F);
    if (ok_mask == 0) {
        T_Print("Khong cam bien nao chay. Bam phim de ve menu.\r\n");
        while (T_GetKey() < 0) { }
        T_XshutAll(false);
        return;
    }

    T_Print("Buoc 3: do lien tuc (mm). Dua tay/hop truoc tung cam bien. 8190 = ngoai tam. q = thoat\r\n"
            "        Ghi lai: cam bien nao la ToF1..5 (giua, trai 25, phai 25, hong trai, hong phai)\r\n"
            "DO OFFSET: dat tam bia cach mat ToF dung KC chuan, bam 1..5 = lay TB 50 mau cua ToF do.\r\n"
            "           d = doi KC chuan 200 <-> 400 mm\r\n");
    uint16_t mm[5] = {0};
    uint32_t cnt[5] = {0};
    uint32_t t_print = HAL_GetTick();
    int8_t sel = -1;                    /* ToF dang lay trung binh, -1 = khong */
    uint16_t ref_mm = 200;
    uint32_t a_n = 0, a_bad = 0;
    float a_sum = 0.0f, a_sq = 0.0f;
    for (;;) {
        int key = T_GetKey();
        if (T_IsQuit(key)) break;
        if (key == 'd') { ref_mm = (ref_mm == 200u) ? 400u : 200u; T_Print(">> KC chuan = %u mm\r\n", ref_mm); }
        if (key >= '1' && key <= '5' && (ok_mask & (1u << (key - '1')))) {
            sel = (int8_t)(key - '1'); a_n = a_bad = 0; a_sum = a_sq = 0.0f;
            T_Print(">> Dang lay mau ToF%d, KC chuan %u mm... giu yen tam bia\r\n", sel + 1, ref_mm);
        }
        for (uint8_t i = 0; i < 5; i++) {
            if (!(ok_mask & (1u << i))) continue;
            bool rdy = false;
            if (VL53L0X_DataReady(&dev[i], &rdy) && rdy && VL53L0X_ReadRangeMM(&dev[i], &mm[i])) {
                cnt[i]++;
                if ((int8_t)i != sel) continue;
                if (mm[i] == 0u || mm[i] >= 8000u) a_bad++;
                else { a_sum += (float)mm[i]; a_sq += (float)mm[i] * (float)mm[i]; a_n++; }
                if (a_n >= 50u || a_bad >= 100u) {
                    if (a_n >= 10u) {
                        float m = a_sum / (float)a_n;
                        float sd = sqrtf(fmaxf(a_sq / (float)a_n - m * m, 0.0f));
                        T_Print(">> ToF%d: TB=%ld mm  dao dong=%ld mm  (%lu mau, %lu hong)  => OFFSET = %+ld mm\r\n",
                                sel + 1, (long)lroundf(m), (long)lroundf(sd), (unsigned long)a_n,
                                (unsigned long)a_bad, (long)lroundf(m - (float)ref_mm));
                        if (sd > 10.0f) T_Print("   (dao dong > 10 mm: tam bia nho/nghieng hoac xe rung -> do lai)\r\n");
                    } else {
                        T_Print(">> ToF%d: khong thay tam bia (%lu mau hong). Kiem tra huong / vat che.\r\n",
                                sel + 1, (unsigned long)a_bad);
                    }
                    sel = -1;
                }
            }
        }
        uint32_t now = HAL_GetTick();
        if (sel < 0 && now - t_print >= 500u) {
            uint32_t dt = now - t_print;
            t_print = now;
            T_Print("ToF1=%5u  ToF2=%5u  ToF3=%5u  ToF4=%5u  ToF5=%5u   | Hz: %lu %lu %lu %lu %lu\r\n",
                    mm[0], mm[1], mm[2], mm[3], mm[4],
                    (unsigned long)(cnt[0] * 1000u / dt), (unsigned long)(cnt[1] * 1000u / dt),
                    (unsigned long)(cnt[2] * 1000u / dt), (unsigned long)(cnt[3] * 1000u / dt),
                    (unsigned long)(cnt[4] * 1000u / dt));
            for (int i = 0; i < 5; i++) cnt[i] = 0;
        }
    }
    T_XshutAll(false);                  /* tắt -> lần sau địa chỉ về 0x29 */
}
