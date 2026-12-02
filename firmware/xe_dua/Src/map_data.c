/**
 * @file    map_data.c
 * @brief   FILE DO tools/plan_routes.py SINH RA - 2026-12-01 09:37
 *          R = (1.50,0.95) (1.65,0.70) (1.30,0.33) (1.60,0.08)
 *          Sua so lieu trong tools/field.json roi chay lai script, KHONG sua tay file nay.
 */
#include "map_data.h"
#include "robot_config.h"

const Box2D_t MAP_STATIC_OBS[] = {
    {0.400f, 1.100f, 0.500f, 1.200f},   /*  1 */
    {1.100f, 1.100f, 1.200f, 1.200f},   /*  2 */
    {0.800f, 0.950f, 0.900f, 1.050f},   /*  3 */
    {0.300f, 0.850f, 0.400f, 0.950f},   /*  4 */
    {1.200f, 0.800f, 1.300f, 0.900f},   /*  5 */
    {0.000f, 0.700f, 0.100f, 0.800f},   /*  6 */
    {0.600f, 0.700f, 0.700f, 0.800f},   /*  7 */
    {0.700f, 0.600f, 0.800f, 0.700f},   /*  8 */
    {0.900f, 0.600f, 1.000f, 0.700f},   /*  9 */
    {0.000f, 0.500f, 0.100f, 0.600f},   /* 10 */
    {0.500f, 0.400f, 0.600f, 0.500f},   /* 11 */
    {1.400f, 0.400f, 1.500f, 0.500f},   /* 12 */
    {0.250f, 0.300f, 0.350f, 0.400f},   /* 13 */
    {0.500f, 0.200f, 0.600f, 0.300f},   /* 14 */
    {1.700f, 0.200f, 1.800f, 0.300f},   /* 15 */
    {0.000f, 0.100f, 0.100f, 0.200f},   /* 16 */
    {1.400f, 0.100f, 1.500f, 0.200f},   /* 17 */
};
const uint8_t MAP_NUM_STATIC = (uint8_t)(sizeof(MAP_STATIC_OBS) / sizeof(MAP_STATIC_OBS[0]));

const Box2D_t MAP_RANDOM_OBS[NUM_RANDOM_POS] = {
    {1.450f, 0.900f, 1.550f, 1.000f},   /* R0 */
    {1.600f, 0.650f, 1.700f, 0.750f},   /* R1 */
    {1.250f, 0.280f, 1.350f, 0.380f},   /* R2 */
    {1.550f, 0.030f, 1.650f, 0.130f},   /* R3 */
};

const Pose2D_t START_POSE = { 0.300f, -0.055f, 1.57080f };

/* Tuyen chung: ne 17 vat tinh + CA 4 vi tri ngau nhien. Diem cuoi = Q. */
const Point2D_t ROUTE_COMMON[] = {
    {0.300f, -0.055f},
    {0.135f, 0.385f},
    {0.605f, 0.915f},
    {1.105f, 0.745f},
    {1.275f, 0.625f}
};
const uint8_t ROUTE_COMMON_LEN = (uint8_t)(sizeof(ROUTE_COMMON) / sizeof(ROUTE_COMMON[0]));

/* Nhanh k: tu Q ve dich, ne 17 vat tinh + vat o R_k. */
const Point2D_t ROUTE_BRANCH[NUM_RANDOM_POS][MAX_BRANCH_LEN] = {
    {{1.275f, 0.625f}, {1.275f, -0.065f}},   /* R0 */
    {{1.275f, 0.625f}, {1.275f, -0.065f}},   /* R1 */
    {{1.275f, 0.625f}, {1.595f, 0.555f}, {1.615f, -0.065f}},   /* R2 */
    {{1.275f, 0.625f}, {1.275f, -0.065f}},   /* R3 */
};
const uint8_t ROUTE_BRANCH_LEN[NUM_RANDOM_POS] = {2, 2, 3, 2};

/* 4 tuyen co dinh (G, B, R, Y): tu diem truoc Q ve dich. Xe chon tuyen ngan nhat con thoang khi lap lai duong. */
const Point2D_t CORRIDOR[NUM_CORRIDORS][MAX_CORRIDOR_LEN] = {
    {{1.105f, 0.745f}, {1.275f, 0.625f}, {1.275f, -0.120f}},   /* G */
    {{1.105f, 0.745f}, {1.275f, 0.625f}, {1.275f, 0.370f}, {1.340f, 0.300f}, {1.530f, 0.300f}, {1.600f, 0.230f}, {1.600f, -0.120f}},   /* B */
    {{1.105f, 0.745f}, {1.330f, 0.690f}, {1.530f, 0.590f}, {1.600f, 0.500f}, {1.600f, -0.120f}},   /* R */
    {{1.105f, 0.745f}, {1.020f, 0.880f}, {1.160f, 0.985f}, {1.380f, 0.990f}, {1.520f, 0.900f}, {1.600f, 0.740f}, {1.600f, -0.120f}},   /* Y */
    {{1.105f, 0.745f}, {1.170f, 0.710f}, {1.520f, 0.710f}, {1.600f, 0.620f}, {1.600f, -0.120f}},   /* X */
};
const uint8_t CORRIDOR_LEN[NUM_CORRIDORS] = {3, 7, 5, 7, 5};

const float Q_SCAN_HEADINGS[] = { DEG2RAD(-35.0f), DEG2RAD(-80.0f) };
const uint8_t Q_NUM_SCANS = (uint8_t)(sizeof(Q_SCAN_HEADINGS) / sizeof(Q_SCAN_HEADINGS[0]));

#define C30 0.8660254f
#define S30 0.5f
const SectionLine_t SECTION_LINES[] = {
    /* O 1 (x 0..0.6, di len +y) */
    {{0.0f, 0.1f}, {0.6f, 0.1f}, 0.0f, 1.0f}, {{0.0f, 0.2f}, {0.6f, 0.2f}, 0.0f, 1.0f},
    {{0.0f, 0.3f}, {0.6f, 0.3f}, 0.0f, 1.0f}, {{0.0f, 0.4f}, {0.6f, 0.4f}, 0.0f, 1.0f},
    {{0.0f, 0.5f}, {0.6f, 0.5f}, 0.0f, 1.0f}, {{0.0f, 0.6f}, {0.6f, 0.6f}, 0.0f, 1.0f},
    /* O 2 (goc tren-trai), toa ra tu (0.6, 0.6) o goc 150, 120, 90 do */
    {{0.6f, 0.6f}, {0.0f, 0.9464f}, S30, C30}, {{0.6f, 0.6f}, {0.2536f, 1.2f}, C30, S30},
    {{0.6f, 0.6f}, {0.6f, 1.2f}, 1.0f, 0.0f},
    /* O 3 (y 0.6..1.2, di sang phai +x) */
    {{0.7f, 0.6f}, {0.7f, 1.2f}, 1.0f, 0.0f}, {{0.8f, 0.6f}, {0.8f, 1.2f}, 1.0f, 0.0f},
    {{0.9f, 0.6f}, {0.9f, 1.2f}, 1.0f, 0.0f}, {{1.0f, 0.6f}, {1.0f, 1.2f}, 1.0f, 0.0f},
    {{1.1f, 0.6f}, {1.1f, 1.2f}, 1.0f, 0.0f}, {{1.2f, 0.6f}, {1.2f, 1.2f}, 1.0f, 0.0f},
    /* O 4 (goc tren-phai), toa ra tu (1.2, 0.6) o goc 60, 30, 0 do */
    {{1.2f, 0.6f}, {1.5464f, 1.2f}, C30, -S30}, {{1.2f, 0.6f}, {1.8f, 0.9464f}, S30, -C30},
    {{1.2f, 0.6f}, {1.8f, 0.6f}, 0.0f, -1.0f},
    /* O 5 (x 1.2..1.8, di xuong -y). Vach y = 0 la vach DICH. */
    {{1.2f, 0.5f}, {1.8f, 0.5f}, 0.0f, -1.0f}, {{1.2f, 0.4f}, {1.8f, 0.4f}, 0.0f, -1.0f},
    {{1.2f, 0.3f}, {1.8f, 0.3f}, 0.0f, -1.0f}, {{1.2f, 0.2f}, {1.8f, 0.2f}, 0.0f, -1.0f},
    {{1.2f, 0.1f}, {1.8f, 0.1f}, 0.0f, -1.0f}, {{1.2f, 0.0f}, {1.8f, 0.0f}, 0.0f, -1.0f},
};
const uint8_t NUM_SECTION_LINES = (uint8_t)(sizeof(SECTION_LINES) / sizeof(SECTION_LINES[0]));

const TofMount_t TOF_MOUNT[NUM_TOF] = {
    {0.0420f, 0.0250f, DEG2RAD(25.0f)},
    {-0.0270f, 0.0400f, DEG2RAD(90.0f)},
    {0.0420f, -0.0250f, DEG2RAD(-25.0f)},
    {0.0500f, 0.0000f, DEG2RAD(0.0f)},
    {-0.0270f, -0.0400f, DEG2RAD(-90.0f)},
};
