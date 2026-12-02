/**
 * @file    vl53l0x.c
 * @brief   Driver VL53L0X. Trình tự thanh ghi theo ST API / thư viện Pololu vl53l0x-arduino.
 */
#include "main.h"
#include "vl53l0x.h"

extern I2C_HandleTypeDef hi2c1;

/* ----- Thanh ghi ----- */
#define SYSRANGE_START                              0x00
#define SYSTEM_SEQUENCE_CONFIG                      0x01
#define SYSTEM_INTERRUPT_CONFIG_GPIO                0x0A
#define SYSTEM_INTERRUPT_CLEAR                      0x0B
#define RESULT_INTERRUPT_STATUS                     0x13
#define RESULT_RANGE_STATUS                         0x14
#define FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT 0x44
#define MSRC_CONFIG_TIMEOUT_MACROP                  0x46
#define PRE_RANGE_CONFIG_VCSEL_PERIOD               0x50
#define PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI          0x51
#define MSRC_CONFIG_CONTROL                         0x60
#define FINAL_RANGE_CONFIG_VCSEL_PERIOD             0x70
#define FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI        0x71
#define GPIO_HV_MUX_ACTIVE_HIGH                     0x84
#define VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV           0x89
#define I2C_SLAVE_DEVICE_ADDRESS                    0x8A
#define GLOBAL_CONFIG_SPAD_ENABLES_REF_0            0xB0
#define GLOBAL_CONFIG_REF_EN_START_SELECT           0xB6
#define DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD         0x4E
#define DYNAMIC_SPAD_REF_EN_START_OFFSET            0x4F
#define IDENTIFICATION_MODEL_ID                     0xC0

#define IO_TIMEOUT_MS   50u

/* ----- I2C cơ bản: lỗi I2C được gom vào biến err ----- */
static bool err;

static void w8(VL53L0X_t *d, uint8_t reg, uint8_t v)
{
    if (HAL_I2C_Mem_Write(&hi2c1, d->addr8, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK) err = true;
}
static void w16(VL53L0X_t *d, uint8_t reg, uint16_t v)
{
    uint8_t b[2] = { (uint8_t)(v >> 8), (uint8_t)v };
    if (HAL_I2C_Mem_Write(&hi2c1, d->addr8, reg, I2C_MEMADD_SIZE_8BIT, b, 2, 10) != HAL_OK) err = true;
}
static uint8_t r8(VL53L0X_t *d, uint8_t reg)
{
    uint8_t v = 0;
    if (HAL_I2C_Mem_Read(&hi2c1, d->addr8, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK) err = true;
    return v;
}
static uint16_t r16(VL53L0X_t *d, uint8_t reg)
{
    uint8_t b[2] = {0, 0};
    if (HAL_I2C_Mem_Read(&hi2c1, d->addr8, reg, I2C_MEMADD_SIZE_8BIT, b, 2, 10) != HAL_OK) err = true;
    return (uint16_t)((uint16_t)b[0] << 8 | b[1]);
}
static void wmulti(VL53L0X_t *d, uint8_t reg, uint8_t *src, uint16_t n)
{
    if (HAL_I2C_Mem_Write(&hi2c1, d->addr8, reg, I2C_MEMADD_SIZE_8BIT, src, n, 20) != HAL_OK) err = true;
}
static void rmulti(VL53L0X_t *d, uint8_t reg, uint8_t *dst, uint16_t n)
{
    if (HAL_I2C_Mem_Read(&hi2c1, d->addr8, reg, I2C_MEMADD_SIZE_8BIT, dst, n, 20) != HAL_OK) err = true;
}

/* ----- Tính toán timeout (giống ST API) ----- */
typedef struct { bool tcc, msrc, dss, pre_range, final_range; } SeqEnables_t;
typedef struct {
    uint16_t pre_range_vcsel_pclks, final_range_vcsel_pclks;
    uint16_t msrc_dss_tcc_mclks, pre_range_mclks, final_range_mclks;
    uint32_t msrc_dss_tcc_us, pre_range_us, final_range_us;
} SeqTimeouts_t;

static uint32_t macro_period_ns(uint16_t vcsel_pclks)
{
    return (((uint32_t)2304 * vcsel_pclks * 1655) + 500) / 1000;
}
static uint32_t mclks_to_us(uint16_t mclks, uint16_t vcsel_pclks)
{
    uint32_t mp = macro_period_ns(vcsel_pclks);
    return ((mclks * mp) + 500) / 1000;
}
static uint32_t us_to_mclks(uint32_t us, uint16_t vcsel_pclks)
{
    uint32_t mp = macro_period_ns(vcsel_pclks);
    return (((us * 1000) + (mp / 2)) / mp);
}
static uint16_t decode_timeout(uint16_t reg)
{
    return (uint16_t)((reg & 0x00FF) << ((reg & 0xFF00) >> 8)) + 1;
}
static uint16_t encode_timeout(uint32_t mclks)
{
    if (mclks == 0) return 0;
    uint32_t ls = mclks - 1;
    uint16_t ms = 0;
    while ((ls & 0xFFFFFF00u) > 0) { ls >>= 1; ms++; }
    return (uint16_t)((ms << 8) | (ls & 0xFF));
}

static void get_enables(VL53L0X_t *d, SeqEnables_t *e)
{
    uint8_t c = r8(d, SYSTEM_SEQUENCE_CONFIG);
    e->tcc         = (c >> 4) & 1;
    e->dss         = (c >> 3) & 1;
    e->msrc        = (c >> 2) & 1;
    e->pre_range   = (c >> 6) & 1;
    e->final_range = (c >> 7) & 1;
}

static void get_timeouts(VL53L0X_t *d, const SeqEnables_t *e, SeqTimeouts_t *t)
{
    t->pre_range_vcsel_pclks = (uint16_t)((r8(d, PRE_RANGE_CONFIG_VCSEL_PERIOD) + 1) << 1);
    t->msrc_dss_tcc_mclks    = (uint16_t)(r8(d, MSRC_CONFIG_TIMEOUT_MACROP) + 1);
    t->msrc_dss_tcc_us       = mclks_to_us(t->msrc_dss_tcc_mclks, t->pre_range_vcsel_pclks);
    t->pre_range_mclks       = decode_timeout(r16(d, PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI));
    t->pre_range_us          = mclks_to_us(t->pre_range_mclks, t->pre_range_vcsel_pclks);
    t->final_range_vcsel_pclks = (uint16_t)((r8(d, FINAL_RANGE_CONFIG_VCSEL_PERIOD) + 1) << 1);
    t->final_range_mclks     = decode_timeout(r16(d, FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI));
    if (e->pre_range) t->final_range_mclks -= t->pre_range_mclks;
    t->final_range_us        = mclks_to_us(t->final_range_mclks, t->final_range_vcsel_pclks);
}

static uint32_t get_budget(VL53L0X_t *d)
{
    SeqEnables_t e; SeqTimeouts_t t;
    uint32_t b = 1910 + 960;                    /* StartOverhead + EndOverhead */
    get_enables(d, &e);
    get_timeouts(d, &e, &t);
    if (e.tcc) b += t.msrc_dss_tcc_us + 590;
    if (e.dss) b += 2 * (t.msrc_dss_tcc_us + 690);
    else if (e.msrc) b += t.msrc_dss_tcc_us + 660;
    if (e.pre_range) b += t.pre_range_us + 660;
    if (e.final_range) b += t.final_range_us + 550;
    return b;
}

bool VL53L0X_SetTimingBudget(VL53L0X_t *d, uint32_t budget_us)
{
    SeqEnables_t e; SeqTimeouts_t t;
    uint32_t used = 1910 + 960;
    err = false;
    get_enables(d, &e);
    get_timeouts(d, &e, &t);
    if (e.tcc) used += t.msrc_dss_tcc_us + 590;
    if (e.dss) used += 2 * (t.msrc_dss_tcc_us + 690);
    else if (e.msrc) used += t.msrc_dss_tcc_us + 660;
    if (e.pre_range) used += t.pre_range_us + 660;
    if (e.final_range) {
        used += 550;
        if (used > budget_us) return false;
        uint32_t final_mclks = us_to_mclks(budget_us - used, t.final_range_vcsel_pclks);
        if (e.pre_range) final_mclks += t.pre_range_mclks;
        w16(d, FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, encode_timeout(final_mclks));
        d->budget_us = budget_us;
    }
    return !err;
}

/* ----- Các bước khởi tạo ----- */
static bool wait_reg_nonzero(VL53L0X_t *d, uint8_t reg, uint8_t mask)
{
    uint32_t t0 = HAL_GetTick();
    while ((r8(d, reg) & mask) == 0) {
        if (err || (HAL_GetTick() - t0) > IO_TIMEOUT_MS) return false;
    }
    return true;
}

static bool get_spad_info(VL53L0X_t *d, uint8_t *count, bool *is_aperture)
{
    w8(d, 0x80, 0x01);
    w8(d, 0xFF, 0x01);
    w8(d, 0x00, 0x00);
    w8(d, 0xFF, 0x06);
    w8(d, 0x83, r8(d, 0x83) | 0x04);
    w8(d, 0xFF, 0x07);
    w8(d, 0x81, 0x01);
    w8(d, 0x80, 0x01);
    w8(d, 0x94, 0x6B);
    w8(d, 0x83, 0x00);
    uint32_t t0 = HAL_GetTick();
    while (r8(d, 0x83) == 0x00) {
        if (err || (HAL_GetTick() - t0) > IO_TIMEOUT_MS) return false;
    }
    w8(d, 0x83, 0x01);
    uint8_t tmp = r8(d, 0x92);
    *count = tmp & 0x7F;
    *is_aperture = (tmp >> 7) & 0x01;
    w8(d, 0x81, 0x00);
    w8(d, 0xFF, 0x06);
    w8(d, 0x83, r8(d, 0x83) & ~0x04);
    w8(d, 0xFF, 0x01);
    w8(d, 0x00, 0x01);
    w8(d, 0xFF, 0x00);
    w8(d, 0x80, 0x00);
    return !err;
}

static bool single_ref_calibration(VL53L0X_t *d, uint8_t vhv_init_byte)
{
    w8(d, SYSRANGE_START, 0x01 | vhv_init_byte);
    if (!wait_reg_nonzero(d, RESULT_INTERRUPT_STATUS, 0x07)) return false;
    w8(d, SYSTEM_INTERRUPT_CLEAR, 0x01);
    w8(d, SYSRANGE_START, 0x00);
    return !err;
}

/* Thông số tinh chỉnh mặc định của ST (DefaultTuningSettings). */
static const uint8_t TUNING[][2] = {
    {0xFF,0x01},{0x00,0x00},{0xFF,0x00},{0x09,0x00},{0x10,0x00},{0x11,0x00},{0x24,0x01},
    {0x25,0xFF},{0x75,0x00},{0xFF,0x01},{0x4E,0x2C},{0x48,0x00},{0x30,0x20},{0xFF,0x00},
    {0x30,0x09},{0x54,0x00},{0x31,0x04},{0x32,0x03},{0x40,0x83},{0x46,0x25},{0x60,0x00},
    {0x27,0x00},{0x50,0x06},{0x51,0x00},{0x52,0x96},{0x56,0x08},{0x57,0x30},{0x61,0x00},
    {0x62,0x00},{0x64,0x00},{0x65,0x00},{0x66,0xA0},{0xFF,0x01},{0x22,0x32},{0x47,0x14},
    {0x49,0xFF},{0x4A,0x00},{0xFF,0x00},{0x7A,0x0A},{0x7B,0x00},{0x78,0x21},{0xFF,0x01},
    {0x23,0x34},{0x42,0x00},{0x44,0xFF},{0x45,0x26},{0x46,0x05},{0x40,0x40},{0x0E,0x06},
    {0x20,0x1A},{0x43,0x40},{0xFF,0x00},{0x34,0x03},{0x35,0x44},{0xFF,0x01},{0x31,0x04},
    {0x4B,0x09},{0x4C,0x05},{0x4D,0x04},{0xFF,0x00},{0x44,0x00},{0x45,0x20},{0x47,0x08},
    {0x48,0x28},{0x67,0x00},{0x70,0x04},{0x71,0x01},{0x72,0xFE},{0x76,0x00},{0x77,0x00},
    {0xFF,0x01},{0x0D,0x01},{0xFF,0x00},{0x80,0x01},{0x01,0xF8},{0xFF,0x01},{0x8E,0x01},
    {0x00,0x01},{0xFF,0x00},{0x80,0x00},
};

bool VL53L0X_SetAddress(VL53L0X_t *d, uint8_t new_addr7)
{
    err = false;
    w8(d, I2C_SLAVE_DEVICE_ADDRESS, new_addr7 & 0x7F);
    if (!err) d->addr8 = (uint8_t)(new_addr7 << 1);
    return !err;
}

bool VL53L0X_ReadModelId(VL53L0X_t *d, uint8_t *id)
{
    err = false;
    *id = r8(d, IDENTIFICATION_MODEL_ID);
    return !err;
}

bool VL53L0X_Init(VL53L0X_t *d)
{
    err = false;
    d->ok = false;

    /* --- DataInit --- */
    w8(d, VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV, r8(d, VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV) | 0x01); /* I/O 2.8 V */
    w8(d, 0x88, 0x00);
    w8(d, 0x80, 0x01);
    w8(d, 0xFF, 0x01);
    w8(d, 0x00, 0x00);
    d->stop_variable = r8(d, 0x91);
    w8(d, 0x00, 0x01);
    w8(d, 0xFF, 0x00);
    w8(d, 0x80, 0x00);
    w8(d, MSRC_CONFIG_CONTROL, r8(d, MSRC_CONFIG_CONTROL) | 0x12);  /* tắt giới hạn MSRC/PRE_RANGE */
    w16(d, FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, (uint16_t)(0.25f * (1 << 7)));  /* 0.25 MCPS */
    w8(d, SYSTEM_SEQUENCE_CONFIG, 0xFF);
    if (err) return false;

    /* --- StaticInit: SPAD tham chiếu --- */
    uint8_t spad_count; bool is_aperture;
    if (!get_spad_info(d, &spad_count, &is_aperture)) return false;

    uint8_t map[6];
    rmulti(d, GLOBAL_CONFIG_SPAD_ENABLES_REF_0, map, 6);
    w8(d, 0xFF, 0x01);
    w8(d, DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00);
    w8(d, DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C);
    w8(d, 0xFF, 0x00);
    w8(d, GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4);
    uint8_t first = is_aperture ? 12 : 0, enabled = 0;
    for (uint8_t i = 0; i < 48; i++) {
        if (i < first || enabled == spad_count) {
            map[i / 8] &= (uint8_t)~(1u << (i % 8));
        } else if ((map[i / 8] >> (i % 8)) & 0x1) {
            enabled++;
        }
    }
    wmulti(d, GLOBAL_CONFIG_SPAD_ENABLES_REF_0, map, 6);

    for (uint16_t i = 0; i < sizeof(TUNING) / sizeof(TUNING[0]); i++) {
        w8(d, TUNING[i][0], TUNING[i][1]);
    }

    /* Ngắt "có mẫu mới", GPIO1 active low */
    w8(d, SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04);
    w8(d, GPIO_HV_MUX_ACTIVE_HIGH, r8(d, GPIO_HV_MUX_ACTIVE_HIGH) & ~0x10);
    w8(d, SYSTEM_INTERRUPT_CLEAR, 0x01);
    if (err) return false;

    d->budget_us = get_budget(d);
    w8(d, SYSTEM_SEQUENCE_CONFIG, 0xE8);           /* tắt MSRC, TCC */
    if (!VL53L0X_SetTimingBudget(d, d->budget_us)) return false;

    /* --- Ref calibration --- */
    w8(d, SYSTEM_SEQUENCE_CONFIG, 0x01);
    if (!single_ref_calibration(d, 0x40)) return false;
    w8(d, SYSTEM_SEQUENCE_CONFIG, 0x02);
    if (!single_ref_calibration(d, 0x00)) return false;
    w8(d, SYSTEM_SEQUENCE_CONFIG, 0xE8);

    d->ok = !err;
    return d->ok;
}

bool VL53L0X_StartContinuous(VL53L0X_t *d)
{
    err = false;
    w8(d, 0x80, 0x01);
    w8(d, 0xFF, 0x01);
    w8(d, 0x00, 0x00);
    w8(d, 0x91, d->stop_variable);
    w8(d, 0x00, 0x01);
    w8(d, 0xFF, 0x00);
    w8(d, 0x80, 0x00);
    w8(d, SYSRANGE_START, 0x02);                   /* back-to-back */
    return !err;
}

bool VL53L0X_DataReady(VL53L0X_t *d, bool *ready)
{
    err = false;
    uint8_t s = r8(d, RESULT_INTERRUPT_STATUS);
    *ready = (s & 0x07) != 0;
    return !err;
}

bool VL53L0X_ReadRangeMM(VL53L0X_t *d, uint16_t *mm)
{
    err = false;
    uint8_t st = r8(d, RESULT_RANGE_STATUS);
    *mm = r16(d, RESULT_RANGE_STATUS + 10);
    w8(d, SYSTEM_INTERRUPT_CLEAR, 0x01);
    if (err) return false;
    d->last_status = (uint8_t)((st >> 3) & 0x0Fu);
#if VL53L0X_CHECK_STATUS
    if (*mm < 8000u && d->last_status != VL53L0X_STATUS_VALID) {
        *mm = 0u;                                   /* mẫu không hợp lệ: 0 = lỗi, lõi bỏ qua */
        if (d->n_invalid < 0xFFFFu) d->n_invalid++;
    }
#endif
    return true;
}
