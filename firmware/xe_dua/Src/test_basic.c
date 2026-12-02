/**
 * @file    test_basic.c
 * @brief   Test 0 (tự kiểm tra), 1 (GPIO), 2 (IR), 3 (encoder), 5 (quét I2C).
 */
#include "main.h"
#include "test_app.h"
#include "mpu6050.h"
#include "robot_config.h"
#include <stdio.h>

extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim2;

#define TOF_ADDR8   (0x29 << 1)
#define MPU_ADDR8   (0x68 << 1)

static bool i2c_present(uint8_t addr7)
{
    return HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr7 << 1), 2, 5) == HAL_OK;
}

/* ============================== 0. TỰ KIỂM TRA ============================== */
void Test_SelfCheck(void)
{
    uint8_t pass = 0;
    T_Print("\r\n--- TU KIEM TRA ---\r\n");

    /* MPU6050 */
    uint8_t who = 0;
    bool mpu = MPU6050_Init(&who);
    T_Print("MPU6050   : %s (WHO_AM_I=0x%02X, chuan 0x68; 0x70/0x71/0x72 = ban MPU6500/9250 cung dung duoc)\r\n",
            mpu ? "OK " : "LOI", who);
    if (mpu) pass |= 1;

    /* ToF: bật từng con, mỗi con phải trả lời ở 0x29 */
    T_XshutAll(false);
    HAL_Delay(20);
    bool ghost = i2c_present(0x29);
    if (ghost) T_Print("ToF       : CANH BAO - tat het XSHUT ma van thay 0x29 -> co cam bien khong nhan XSHUT\r\n");
    uint8_t tof_ok = 0;
    for (uint8_t i = 0; i < 5; i++) {
        T_Xshut(i, true);
        HAL_Delay(10);
        uint8_t id = 0;
        bool ok = (HAL_I2C_Mem_Read(&hi2c1, TOF_ADDR8, 0xC0, I2C_MEMADD_SIZE_8BIT, &id, 1, 10) == HAL_OK) && id == 0xEE;
        if (ok) tof_ok |= (uint8_t)(1u << i);
        T_Print("ToF %u     : %s (ModelID=0x%02X, chuan 0xEE)\r\n", i + 1, ok ? "OK " : "LOI", id);
        T_Xshut(i, false);
        HAL_Delay(5);
    }
    if (tof_ok == 0x1F && !ghost) pass |= 2;

    /* IR: giá trị không được kẹt 0 hoặc 4095 */
    bool ir = true;
    for (int i = 0; i < 4; i++) {
        uint16_t v = t_ir_raw[i];
        if (v < 5 || v > 4090) ir = false;
    }
    T_Print("IR        : %s [%u %u %u %u] (ket 0 hoac 4095 = loi)\r\n", ir ? "OK " : "NGHI VAN",
            t_ir_raw[0], t_ir_raw[1], t_ir_raw[2], t_ir_raw[3]);
    if (ir) pass |= 4;

    /* Thạch anh / clock */
    uint32_t hclk = HAL_RCC_GetHCLKFreq();
    /* HAL_RCC_GetHCLKFreq() chi TINH lai tu cau hinh thanh ghi, KHONG do tan so that.
     * Neu gia tri HSE nhap trong CubeMX sai so voi thach anh that thi con so nay van in 84 MHz. */
    T_Print("HCLK      : %lu Hz (gia tri TINH tu cau hinh, khong phai do that)%s\r\n", (unsigned long)hclk,
            hclk == 84000000u ? "" : "  <- cau hinh PHAI la 84000000");
    T_Print("            Kiem tra that: LED0 o menu phai nhay dung 10 chu ky / 10 giay (dung dong ho). Lech = sai HSE_VALUE/PLL.\r\n");
    if (hclk == 84000000u && pass == 7) pass |= 8;

    T_Leds(pass);
    T_Print("KET QUA: LED0=MPU LED1=5 ToF LED2=IR LED3=tat ca OK. Bam phim bat ky de ve menu.\r\n");
    while (T_GetKey() < 0) { }
}

/* ============================== 1. GPIO ============================== */
void Test_Gpio(void)
{
    T_Print("\r\n--- TEST GPIO --- 4 LED chay duoi. Bam START, gat cong tac, gat DIP. q = thoat\r\n");
    uint8_t led = 0, last = 0xFF;
    uint32_t t_led = 0, t_print = 0;
    for (;;) {
        if (T_IsQuit(T_GetKey())) return;
        uint32_t now = HAL_GetTick();
        if (now - t_led > 250u) { t_led = now; T_Leds((uint8_t)(1u << led)); led = (uint8_t)((led + 1u) % 4u); }

        bool st = T_PinLow(BTN_START_GPIO_Port, BTN_START_Pin);
        bool sw = T_PinLow(SW_MODE_GPIO_Port, SW_MODE_Pin);
        bool d1 = T_PinLow(DIP_BIT1_GPIO_Port, DIP_BIT1_Pin);
        bool d2 = T_PinLow(DIP_BIT2_GPIO_Port, DIP_BIT2_Pin);
        uint8_t cur = (uint8_t)(st | (sw << 1) | (d1 << 2) | (d2 << 3));
        if (cur != last || now - t_print > 1000u) {
            last = cur; t_print = now;
            T_Print("START=%d  MANUAL/AUTO=%d  DIP bit2 bit1=%d%d\r\n", st, sw, d2, d1);
        }
    }
}

/* ============================== 2. IR ============================== */
static void bar(char *dst, uint16_t v)
{
    int n = v / 205;                 /* 0..20 ký tự */
    for (int i = 0; i < 20; i++) dst[i] = (i < n) ? '#' : '.';
    dst[20] = 0;
}

void Test_Ir(void)
{
    uint16_t mn[4] = {4095, 4095, 4095, 4095}, mx[4] = {0, 0, 0, 0};
    T_Print("\r\n--- TEST IR --- Dat xe tren san trang, roi bang den, roi nhac len. r = xoa min/max, q = thoat\r\n");
    for (;;) {
        int k = T_GetKey();
        if (T_IsQuit(k)) return;
        if (k == 'r') for (int i = 0; i < 4; i++) { mn[i] = 4095; mx[i] = 0; }
        for (int i = 0; i < 4; i++) {
            uint16_t v = t_ir_raw[i];
            if (v < mn[i]) mn[i] = v;
            if (v > mx[i]) mx[i] = v;
        }
        char b[4][21];
        for (int i = 0; i < 4; i++) bar(b[i], t_ir_raw[i]);
        T_Print("IR0 %4u %s | IR1 %4u %s | IR2 %4u %s | IR3 %4u %s\r\n",
                t_ir_raw[0], b[0], t_ir_raw[1], b[1], t_ir_raw[2], b[2], t_ir_raw[3], b[3]);
        T_Print("    min/max: [%u-%u] [%u-%u] [%u-%u] [%u-%u]\r\n",
                mn[0], mx[0], mn[1], mx[1], mn[2], mx[2], mn[3], mx[3]);
        /* Cho 300 ms nhung van doc phim (T_DelayOrQuit nuot phim 'r') va cap nhat min/max lien tuc */
        uint32_t t0 = HAL_GetTick();
        while (HAL_GetTick() - t0 < 300u) {
            int kk = T_GetKey();
            if (T_IsQuit(kk)) return;
            if (kk == 'r') {
                for (int i = 0; i < 4; i++) { mn[i] = 4095; mx[i] = 0; }
                T_Print("-> xoa min/max\r\n");
            }
            for (int i = 0; i < 4; i++) {
                uint16_t v = t_ir_raw[i];
                if (v < mn[i]) mn[i] = v;
                if (v > mx[i]) mx[i] = v;
            }
        }
    }
}

/* ============================== 3. ENCODER ============================== */
void Test_Encoder(void)
{
    T_Print("\r\n--- TEST ENCODER ---\r\n"
            "1) Day xe TIEN bang tay: ca L va R phai TANG. Neu giam -> doi ENC_x_SIGN = -1.\r\n"
            "2) Do CPR: bam r (ve 0), danh dau banh, quay tay DUNG 10 vong -> CPR = so dem / 10.\r\n"
            "r = ve 0, q = thoat\r\n");
    T_EncReset();
    int32_t pL = 0, pR = 0;
    for (;;) {
        int k = T_GetKey();
        if (T_IsQuit(k)) return;
        if (k == 'r') { T_EncReset(); pL = pR = 0; T_Print("-> ve 0\r\n"); }
        int32_t L, R;
        T_EncRead(&L, &R);
        L *= ENC_LEFT_SIGN; R *= ENC_RIGHT_SIGN;   /* hien thi theo dau da cau hinh: tien = duong */
        T_Print("Trai(TIM2)=%7ld  Phai(TIM1)=%7ld   | /10 vong: %ld, %ld   | toc do: %ld, %ld xung/s\r\n",
                (long)L, (long)R, (long)(L / 10), (long)(R / 10), (long)((L - pL) * 4), (long)((R - pR) * 4));
        pL = L; pR = R;
        /* Đọc encoder phải thường xuyên để TIM1 16-bit không bị tràn quá nửa vòng */
        for (int i = 0; i < 25; i++) {
            uint32_t t0 = HAL_GetTick();
            while (HAL_GetTick() - t0 < 10u) {          /* T_DelayOrQuit nuot phim 'r' nen tu doc phim o day */
                int kk = T_GetKey();
                if (T_IsQuit(kk)) return;
                if (kk == 'r') { T_EncReset(); pL = pR = 0; T_Print("-> ve 0\r\n"); }
            }
            T_EncRead(&L, &R);
        }
    }
}

/* ============================== 5. QUÉT I2C ============================== */
static void scan_once(const char *title)
{
    int n = 0;
    T_Print("%s:", title);
    for (uint8_t a = 0x08; a < 0x78; a++) {
        if (i2c_present(a)) { T_Print(" 0x%02X", a); n++; }
    }
    T_Print("  (%d thiet bi)\r\n", n);
}

void Test_I2cScan(void)
{
    T_Print("\r\n--- QUET I2C1 (PB8=SCL, PB9=SDA) ---\r\n");
    if (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY) {
        T_Print("I2C khong READY (state=0x%02X). Kiem tra dien tro keo len 4.7k va day SDA/SCL.\r\n",
                HAL_I2C_GetState(&hi2c1));
    }
    T_XshutAll(false);
    HAL_Delay(20);
    scan_once("XSHUT tat het (chi MPU)   ");
    T_Print("   -> mong doi: 0x68 (MPU6050). Khong co 0x29.\r\n");
    for (uint8_t i = 0; i < 5; i++) {
        T_Xshut(i, true);
        HAL_Delay(10);
        char t[40];
        snprintf(t, sizeof(t), "Chi bat XSHUT%u            ", i + 1);
        scan_once(t);
        T_Xshut(i, false);
        HAL_Delay(5);
    }
    T_Print("   -> moi dong phai co 0x29 + 0x68. Dong nao thieu 0x29 = cam bien do loi day/nguon/XSHUT.\r\n");
    T_Print("Neu quet bi treo hoac khong thay gi: do dien ap SDA/SCL khi ranh (phai ~3.3V).\r\n");
    T_Print("Ma loi I2C cuoi: 0x%08lX. Bam phim bat ky de ve menu.\r\n", (unsigned long)hi2c1.ErrorCode);
    while (T_GetKey() < 0) { }
}
