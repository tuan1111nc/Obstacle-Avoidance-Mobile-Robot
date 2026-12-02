/**
 * @file    test_motor.c
 * @brief   Test 4: motor + DRV8833 + chiều encoder, tìm vùng chết, đo đường cong PWM -> vận tốc.
 *          LUÔN NHẤC XE LÊN (bánh quay tự do) khi chạy test này.
 */
#include "main.h"
#include "test_app.h"
#include "motor.h"
#include "robot_config.h"
#include "mpu6050.h"
#include <math.h>

static int16_t duty = 1260;            /* 30 % */

static void help(void)
{
    T_Print("\r\n--- TEST MOTOR --- NHAC XE LEN KHOI SAN! ---\r\n"
            " 1/2 = banh TRAI tien/lui 1s     3/4 = banh PHAI tien/lui 1s\r\n"
            " 5   = ca 2 tien 1s              6   = quay trai tai cho 1s\r\n"
            " +/- = tang/giam duty (hien %d/4200 = %d%%)\r\n"
            " d   = tim vung chet (PWM nho nhat lam banh quay)\r\n"
            " k   = do duong cong PWM -> toc do (goi y WHEEL_KFF)\r\n"
            " b   = DAT XE TREN SAN: tu xoay tai cho, do khoang cach 2 banh bang gyro\r\n"
            " h   = in lai huong dan, q = thoat\r\n", duty, duty * 100 / 4200);
}

/* Chạy (l, r) trong ms, trả về số xung 2 bánh đã quay (thô) */
static bool run_for(int16_t l, int16_t r, uint32_t ms, int32_t *dL, int32_t *dR)
{
    int32_t L0, R0, L1, R1;
    T_EncRead(&L0, &R0);
    Motor_Set_PWM(l, r);
    uint32_t t0 = HAL_GetTick();
    bool quit = false;
    while (HAL_GetTick() - t0 < ms) {
        T_EncRead(&L1, &R1);
        if (T_IsQuit(T_GetKey())) { quit = true; break; }
    }
    Motor_Set_PWM(0, 0);
    HAL_Delay(300);                         /* chờ dừng hẳn */
    T_EncRead(&L1, &R1);
    /* Nhân dấu cấu hình: sau khi sửa ENC_x_SIGN đúng thì test này sẽ báo OK */
    *dL = ENC_LEFT_SIGN  * (L1 - L0);
    *dR = ENC_RIGHT_SIGN * (R1 - R0);
    return quit;
}

static void report(const char *what, int expect_l, int expect_r, int32_t dL, int32_t dR)
{
    T_Print("%s: xung Trai=%ld Phai=%ld\r\n", what, (long)dL, (long)dR);
    /* expect: +1 = phải tăng, -1 = phải giảm, 0 = không quan tâm (bánh không chạy) */
    if (expect_l != 0) {
        if (dL == 0) T_Print("   ! Banh TRAI khong co xung: motor khong quay hoac encoder trai loi (PA15/PB3, SWD?)\r\n");
        else if ((dL > 0) != (expect_l > 0)) T_Print("   ! Dau banh TRAI nguoc: xem bang ket luan trong huong dan\r\n");
    }
    if (expect_r != 0) {
        if (dR == 0) T_Print("   ! Banh PHAI khong co xung: motor khong quay hoac encoder phai loi (PA8/PA9)\r\n");
        else if ((dR > 0) != (expect_r > 0)) T_Print("   ! Dau banh PHAI nguoc: xem bang ket luan trong huong dan\r\n");
    }
    if (expect_l == 0 && (dL > 20 || dL < -20)) T_Print("   ! Banh TRAI quay du khong ra lenh -> day motor bi CHEO (trai/phai)\r\n");
    if (expect_r == 0 && (dR > 20 || dR < -20)) T_Print("   ! Banh PHAI quay du khong ra lenh -> day motor bi CHEO (trai/phai)\r\n");
}

/* Tăng PWM dần tới khi encoder nhúc nhích >= 3 xung */
static int16_t find_deadzone(int side, int dir)
{
    int32_t L0, R0, L, R;
    T_EncRead(&L0, &R0);
    for (int16_t p = 0; p <= 2000; p = (int16_t)(p + 20)) {
        int16_t v = (int16_t)(dir * p);
        Motor_Set_PWM(side == 0 ? v : 0, side == 1 ? v : 0);
        for (int i = 0; i < 6; i++) { HAL_Delay(10); T_EncRead(&L, &R); }
        int32_t d = (side == 0) ? (L - L0) : (R - R0);
        if (d >= 3 || d <= -3) { Motor_Set_PWM(0, 0); HAL_Delay(300); return p; }
        if (T_IsQuit(T_GetKey())) break;
    }
    Motor_Set_PWM(0, 0);
    HAL_Delay(300);
    return -1;
}

static void speed_curve(void)
{
    const float k = METERS_PER_TICK * 1000.0f;      /* mm / xung (theo ENCODER_CPR hiện tại) */
    float sx = 0, sy = 0, sxx = 0, sxy = 0; int n = 0;
    T_Print("duty  -> trai mm/s, phai mm/s  (dung ENCODER_CPR=%ld trong robot_config.h)\r\n", (long)ENCODER_CPR);
    for (int16_t p = 600; p <= PWM_MAX_DUTY; p = (int16_t)(p + 400)) {
        int32_t L0, R0, L1, R1, dummyL, dummyR;
        Motor_Set_PWM(p, p);
        for (int i = 0; i < 70; i++) { HAL_Delay(10); T_EncRead(&dummyL, &dummyR); }   /* 0.7 s tăng tốc */
        T_EncRead(&L0, &R0);
        for (int i = 0; i < 50; i++) { HAL_Delay(10); T_EncRead(&L1, &R1); }           /* đo 0.5 s */
        float vl = (float)(L1 - L0) * k * 2.0f * (float)ENC_LEFT_SIGN;
        float vr = (float)(R1 - R0) * k * 2.0f * (float)ENC_RIGHT_SIGN;
        T_Print("%4d  -> %5ld, %5ld\r\n", p, (long)vl, (long)vr);
        float v = 0.5f * (vl + vr) * 0.001f;           /* m/s */
        if (v > 0.02f) { sx += v; sy += (float)p; sxx += v * v; sxy += v * (float)p; n++; }
        if (T_IsQuit(T_GetKey())) break;
    }
    Motor_Set_PWM(0, 0);
    HAL_Delay(300);
    if (n >= 2) {
        float slope = ((float)n * sxy - sx * sy) / ((float)n * sxx - sx * sx);
        float icpt  = (sy - slope * sx) / (float)n;
        T_Print("=> Goi y: WHEEL_KFF ~ %ld (PWM moi m/s), WHEEL_DEADZONE ~ %ld\r\n", (long)slope, (long)icpt);
        T_Print("   (Banh treo tren khong; tren san that can them PWM -> chinh lai khi chay)\r\n");
    } else {
        T_Print("=> Khong du du lieu (banh khong quay?)\r\n");
    }
}

/* Đo khoảng cách 2 bánh bằng motor + gyro: xe ĐẶT TRÊN SÀN, tự xoay tại chỗ ~3 vòng mỗi chiều.
 * B = (quãng bánh phải - quãng bánh trái) / góc gyro. Gyro đã hiệu chỉnh chính xác ~0.05 %. */
static float spin_measure(int dir, float bias)
{
    int32_t L0, R0, L1, R1;
    float ang = 0.0f, g;
    T_EncRead(&L0, &R0);
    uint32_t last = HAL_GetTick(), t0 = last;
    Motor_Set_PWM((int16_t)(-dir * 600), (int16_t)(dir * 600));     /* dir=+1: trai lui, phai tien = quay trai */
    for (;;) {
        uint32_t now = HAL_GetTick();
        if (now - t0 >= 4300u) Motor_Set_PWM(0, 0);
        if (now - t0 >= 4800u) break;                                /* 0.5 s cho dung han, van cong goc */
        if (now - last >= 2u) {
            float dt = (float)(now - last) * 0.001f;
            last = now;
            if (MPU6050_ReadGyroZ(&g)) ang += (g - bias) * dt;
        }
        T_EncRead(&L1, &R1);                                         /* doc thuong xuyen: TIM1 16-bit */
        if (T_IsQuit(T_GetKey())) { Motor_Set_PWM(0, 0); return 0.0f; }
    }
    T_EncRead(&L1, &R1);
    float sL = (float)(ENC_LEFT_SIGN  * (L1 - L0)) * METERS_PER_TICK;
    float sR = (float)(ENC_RIGHT_SIGN * (R1 - R0)) * METERS_PER_TICK;
    float th = ang * (float)GYRO_SIGN * GYRO_SCALE;
    T_Print("   %s: goc gyro=%ld do  banh trai=%ld mm  banh phai=%ld mm",
            dir > 0 ? "Quay TRAI" : "Quay PHAI", (long)(th * 57.2958f), (long)(sL * 1000.0f), (long)(sR * 1000.0f));
    if (fabsf(th) < 1.0f) { T_Print("  -> goc qua nho, xe khong quay?\r\n"); return 0.0f; }
    float B = (sR - sL) / th;
    T_Print("  -> B=%ld.%ld mm\r\n", (long)(B * 1000.0f), (long)(B * 10000.0f) % 10);
    return B;
}

static void measure_base(void)
{
    uint8_t who = 0;
    T_Print("Do khoang cach 2 banh: DAT XE TREN SAN, cho trong ~20 cm quanh xe. Dung yen 1 s do bias...\r\n");
    if (!MPU6050_Init(&who)) { T_Print("Khong doc duoc MPU6050.\r\n"); return; }
    float sum = 0.0f, g; int n = 0;
    for (int i = 0; i < 500; i++) { if (MPU6050_ReadGyroZ(&g)) { sum += g; n++; } HAL_Delay(2); }
    float bias = n ? sum / (float)n : 0.0f;
    float b1 = spin_measure(+1, bias);
    HAL_Delay(500);
    float b2 = spin_measure(-1, bias);
    if (b1 > 0.0f && b2 > 0.0f) {
        float b = 0.5f * (b1 + b2);
        T_Print("=> WHEEL_BASE_M ~ 0.%04ld  (TB 2 chieu = %ld.%ld mm; dang dung %ld.%ld mm)\r\n",
                (long)(b * 10000.0f + 0.5f), (long)(b * 1000.0f), (long)(b * 10000.0f) % 10,
                (long)(WHEEL_BASE_M * 1000.0f), (long)(WHEEL_BASE_M * 10000.0f) % 10);
        T_Print("   Lam 2-3 lan, lay trung binh. 2 chieu lech nhau > 3 mm = banh truot -> lau banh/san.\r\n");
    }
}

void Test_Motor(void)
{
    int32_t dL, dR;
    help();
    for (;;) {
        int k = T_GetKey();
        if (k < 0) continue;
        if (T_IsQuit(k)) { Motor_Set_PWM(0, 0); return; }
        switch (k) {
        case '1': if (run_for(duty, 0, 1000, &dL, &dR)) return; report("Trai TIEN", +1, 0, dL, dR); break;
        case '2': if (run_for((int16_t)-duty, 0, 1000, &dL, &dR)) return; report("Trai LUI ", -1, 0, dL, dR); break;
        case '3': if (run_for(0, duty, 1000, &dL, &dR)) return; report("Phai TIEN", 0, +1, dL, dR); break;
        case '4': if (run_for(0, (int16_t)-duty, 1000, &dL, &dR)) return; report("Phai LUI ", 0, -1, dL, dR); break;
        case '5': if (run_for(duty, duty, 1000, &dL, &dR)) return; report("Ca 2 TIEN", +1, +1, dL, dR); break;
        case '6': if (run_for((int16_t)-duty, duty, 1000, &dL, &dR)) return; report("Quay TRAI", -1, +1, dL, dR); break;
        case '+': if (duty + 100 <= PWM_MAX_DUTY) duty = (int16_t)(duty + 100); T_Print("duty=%d (%d%%)\r\n", duty, duty * 100 / 4200); break;
        case '-': if (duty >= 100) duty = (int16_t)(duty - 100); T_Print("duty=%d (%d%%)\r\n", duty, duty * 100 / 4200); break;
        case 'd':
            T_Print("Tim vung chet (moi lan tang 20)...\r\n");
            T_Print("Trai tien: %d | ", find_deadzone(0, +1));
            T_Print("Trai lui: %d | ", find_deadzone(0, -1));
            T_Print("Phai tien: %d | ", find_deadzone(1, +1));
            T_Print("Phai lui: %d\r\n", find_deadzone(1, -1));
            T_Print("=> WHEEL_DEADZONE nen dat ~ gia tri LON NHAT o tren (-1 = khong quay toi 2000)\r\n");
            break;
        case 'k': speed_curve(); break;
        case 'b': case 'B': measure_base(); break;
        case 'h': help(); break;
        default: break;
        }
    }
}
