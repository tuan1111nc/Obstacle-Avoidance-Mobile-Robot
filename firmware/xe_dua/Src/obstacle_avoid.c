/**
 * @file    obstacle_avoid.c
 * @brief   LỚP 2 – phát hiện vật lạ bằng ToF và lập lại đường (A*) ngay trên xe.
 *          C thuần: chạy được cả trên STM32 lẫn trong mô phỏng PC.
 *
 * Lưới: ô 2 cm, x từ 0.90 tới 1.80 m (45 ô), y từ -0.12 tới 1.20 m (66 ô) = 2970 ô.
 * Bộ nhớ tĩnh ~ 30 KB (STM32F401RC có 64 KB RAM).
 */
#include "obstacle_avoid.h"
#include "robot_config.h"
#include <math.h>
#include <string.h>
#include <stddef.h>

#define OA_X0       0.90f
#define OA_Y0       (-0.12f)
#define OA_RES      0.02f
#define OA_NX       45
#define OA_NY       66
#define OA_N        (OA_NX * OA_NY)
#define OA_MAX_OCC  96
#define OA_HEAP     4000
#define OA_MAX_PATH 400
#define GOAL_Y      (-0.11f)            /* tâm trục tới y <= -11 cm: đuôi xe qua hết băng dính vạch đích (FINISH_MARGIN_M 7 cm + đuôi 4 cm) */
#define FIELD_W     1.80f
#define FIELD_H     1.20f

/* Vùng chữ U (băng dính, không phải vật) – kéo dài xuống dưới để chặn đi vòng dưới */
static const Box2D_t U_ZONE = { 0.60f, -1.00f, 1.20f, 0.60f };

static uint8_t  hit_cnt[OA_N];
static uint16_t occ_list[OA_MAX_OCC];
static uint8_t  occ_n;

/* Bộ nhớ lập đường */
static uint8_t  d_obs[OA_N];            /* khoảng cách tới vật gần nhất (mm, tối đa 255) */
static uint8_t  d_tape[OA_N];           /* khoảng cách tới băng dính (mm, tối đa 255) */
static uint16_t g_cost[OA_N];
static uint8_t  parent_dir[OA_N];       /* hướng đi TỚI ô này (0..7), 255 = chưa có */
static uint8_t  closed[OA_N];
typedef struct { uint16_t f; uint16_t i; } HeapE_t;
static HeapE_t  heap[OA_HEAP];
static uint16_t heap_n;
static uint16_t path[OA_MAX_PATH];

static const int8_t DX[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
static const int8_t DY[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
static const uint8_t STEP_MM[8] = { 20, 28, 20, 28, 20, 28, 20, 28 };

/* ============================== HÌNH HỌC ============================== */
static float dist_point_box(float px, float py, const Box2D_t *b)
{
    float dx = fmaxf(fmaxf(b->x_min - px, 0.0f), px - b->x_max);
    float dy = fmaxf(fmaxf(b->y_min - py, 0.0f), py - b->y_max);
    return sqrtf(dx * dx + dy * dy);
}

static float dist_point_seg(float px, float py, float ax, float ay, float bx, float by)
{
    float vx = bx - ax, vy = by - ay;
    float L2 = vx * vx + vy * vy;
    float t = (L2 > 1e-9f) ? ((px - ax) * vx + (py - ay) * vy) / L2 : 0.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    float qx = ax + t * vx - px, qy = ay + t * vy - py;
    return sqrtf(qx * qx + qy * qy);
}

static int cell_of(float x, float y)
{
    int ix = (int)floorf((x - OA_X0) / OA_RES);
    int iy = (int)floorf((y - OA_Y0) / OA_RES);
    if (ix < 0 || iy < 0 || ix >= OA_NX || iy >= OA_NY) return -1;
    return iy * OA_NX + ix;
}
static float cell_x(int c) { return OA_X0 + ((float)(c % OA_NX) + 0.5f) * OA_RES; }
static float cell_y(int c) { return OA_Y0 + ((float)(c / OA_NX) + 0.5f) * OA_RES; }

bool OA_InRegion(float x, float y) { return cell_of(x, y) >= 0; }
uint8_t OA_NumOccupied(void) { return occ_n; }
#if OA_SINGLE_LOCK
static uint8_t lk_rn_pub(void);
uint8_t OA_PendingEstimates(void) { return lk_rn_pub(); }
#else
uint8_t OA_PendingEstimates(void) { return 0u; }
#endif

/* ============================== PHÁT HIỆN ============================== */
/* ---------------------- CHỐT 1 VẬT (OA_SINGLE_LOCK) ----------------------
 * Chưa chốt: lưới như cũ (ô >= OA_HIT_MIN là vật), đồng thời nhớ các ước lượng tâm gần đây.
 * Ô đầu tiên đủ điểm -> chốt khối 10x10. Đã chốt: occ_list = 25 ô của khối + các ô "xa" thật nhiều điểm. */
#if OA_SINGLE_LOCK
#define LK_RING   32
#define LK_FAR    16
static float    lk_rx[LK_RING], lk_ry[LK_RING], lk_rw[LK_RING];
static uint8_t  lk_rn, lk_rh;
static bool     lk_on;
static float    lk_x, lk_y, lk_sx, lk_sy, lk_sw, lk_score;
static uint16_t lk_far[LK_FAR];
static uint8_t  lk_far_n;
static void     unlock(void);
#endif

/* Dựng lại occ_list từ hit_cnt (chưa chốt) */
static void rebuild_from_grid(void)
{
    occ_n = 0;
    for (int c = 0; c < OA_N; c++)
        if (hit_cnt[c] >= OA_HIT_MIN && occ_n < OA_MAX_OCC) occ_list[occ_n++] = (uint16_t)c;
}

#if OA_SINGLE_LOCK
static bool far_from_lock(int c)
{
    float dx = cell_x(c) - lk_x, dy = cell_y(c) - lk_y;
    return dx * dx + dy * dy > OA_LOCK_MERGE * OA_LOCK_MERGE;
}

/* Đã chốt: occ_list = 25 ô phủ khối 10x10 + ô lưới đủ điểm GẦN khối + ô xa.
 * Giữ ô gần vì tâm ước lượng có thể lệch vài cm về phía xe (chùm rộng chạm góc vật gần trục hơn):
 * mô phỏng vật (130,60): tâm chốt 57.7 cm -> chỉ dùng khối 10x10 thì xe quệt vật 7 mm. */
static void rebuild_locked(void)
{
    occ_n = 0;
    {
        int ix0 = (int)floorf((lk_x - OA_LOCK_MERGE - OA_X0) / OA_RES), ix1 = (int)floorf((lk_x + OA_LOCK_MERGE - OA_X0) / OA_RES);
        int iy0 = (int)floorf((lk_y - OA_LOCK_MERGE - OA_Y0) / OA_RES), iy1 = (int)floorf((lk_y + OA_LOCK_MERGE - OA_Y0) / OA_RES);
        if (ix0 < 0) ix0 = 0;
        if (iy0 < 0) iy0 = 0;
        if (ix1 >= OA_NX) ix1 = OA_NX - 1;
        if (iy1 >= OA_NY) iy1 = OA_NY - 1;
        for (int iy = iy0; iy <= iy1; iy++)
            for (int ix = ix0; ix <= ix1; ix++) {
                int c = iy * OA_NX + ix;
                if (hit_cnt[c] >= OA_HIT_MIN && !far_from_lock(c) && occ_n < OA_MAX_OCC) occ_list[occ_n++] = (uint16_t)c;
            }
    }
    for (int j = -2; j <= 2; j++)
        for (int i = -2; i <= 2; i++) {
            int c = cell_of(lk_x + (float)i * OA_RES, lk_y + (float)j * OA_RES);
            if (c < 0 || occ_n >= OA_MAX_OCC) continue;
            bool dup = false;
            for (uint8_t k = 0; k < occ_n; k++) if (occ_list[k] == c) { dup = true; break; }
            if (!dup) occ_list[occ_n++] = (uint16_t)c;
        }
    for (uint8_t k = 0; k < lk_far_n && occ_n < OA_MAX_OCC; k++) occ_list[occ_n++] = lk_far[k];
}

static void far_scan(void)
{
    lk_far_n = 0;
    for (int c = 0; c < OA_N && lk_far_n < LK_FAR; c++)
        if (hit_cnt[c] >= OA_LOCK_FAR_HITS && far_from_lock(c)) lk_far[lk_far_n++] = (uint16_t)c;
}

static void lock_at(float x, float y, float score)
{
    lk_on = true;
    lk_x = x; lk_y = y;
    lk_sw = 0.0f; lk_sx = lk_sy = 0.0f;
    float w_used = 0.0f;
    for (uint8_t k = 0; k < lk_rn; k++) {             /* gộp mọi ước lượng gần ô vừa đủ điểm */
        float dx = lk_rx[k] - x, dy = lk_ry[k] - y;
        if (dx * dx + dy * dy > OA_LOCK_MERGE * OA_LOCK_MERGE) continue;
        lk_sx += lk_rx[k] * lk_rw[k]; lk_sy += lk_ry[k] * lk_rw[k]; lk_sw += lk_rw[k];
        w_used += 1.0f;
    }
    if (lk_sw > 0.0f) { lk_x = lk_sx / lk_sw; lk_y = lk_sy / lk_sw; }
    else { lk_sx = x; lk_sy = y; lk_sw = 1.0f; }
    lk_score = fminf(fmaxf(score, w_used), OA_LOCK_SCORE_MAX);
    far_scan();
    rebuild_locked();
}

static uint8_t lk_rn_pub(void) { return lk_on ? 0u : lk_rn; }

static void unlock(void)
{
    lk_on = false;
    lk_rn = 0; lk_rh = 0;
    lk_far_n = 0;
    rebuild_from_grid();
}
#endif

bool OA_Locked(float *x, float *y)
{
#if OA_SINGLE_LOCK
    if (lk_on) { if (x) *x = lk_x; if (y) *y = lk_y; return true; }
#else
    (void)x; (void)y;
#endif
    return false;
}

void OA_Reset(void)
{
    memset(hit_cnt, 0, sizeof(hit_cnt));
    occ_n = 0;
#if OA_SINGLE_LOCK
    lk_on = false; lk_rn = 0; lk_rh = 0; lk_far_n = 0;
#endif
}

void OA_Decay(void)
{
    for (int c = 0; c < OA_N; c++) hit_cnt[c] = (uint8_t)(hit_cnt[c] >> 1);
#if OA_SINGLE_LOCK
    if (lk_on) {
        lk_score *= 0.5f;
        if (lk_score < (float)OA_HIT_MIN) { unlock(); return; }
        far_scan();
        rebuild_locked();
        return;
    }
#endif
    rebuild_from_grid();
}

uint8_t OA_GetOccupied(Point2D_t *out, uint8_t max)
{
    uint8_t n = 0;
    for (uint8_t i = 0; i < occ_n && n < max; i++) {
        out[n].x = cell_x(occ_list[i]);
        out[n].y = cell_y(occ_list[i]);
        n++;
    }
    return n;
}

bool OA_Accepts(float x, float y)
{
    if (x < OA_ZONE_X_MIN || x > FIELD_W || y < 0.0f || y > FIELD_H) return false;  /* ngoài ô 4/5: vật ảo, người, ghế... */
    if (dist_point_box(x, y, &U_ZONE) <= 0.0f) return false;                /* trong chữ U */
    for (uint8_t i = 0; i < MAP_NUM_STATIC; i++) {
        if (dist_point_box(x, y, &MAP_STATIC_OBS[i]) < OA_STATIC_IGNORE) return false;
    }
    return cell_of(x, y) >= 0;
}

/* Bỏ ô c khỏi danh sách ô có vật */
static void occ_remove(uint16_t c)
{
    for (uint8_t i = 0; i < occ_n; i++) {
        if (occ_list[i] == c) { occ_list[i] = occ_list[--occ_n]; return; }
    }
}

void OA_ClearRay(float ox, float oy, float ang, float dist)
{
    float dx = cosf(ang), dy = sinf(ang);
    int prev = -1;
#if OA_SINGLE_LOCK
    bool far_changed = false;
#endif
    for (float t = 0.02f; t < dist; t += 0.01f) {
        int c = cell_of(ox + t * dx, oy + t * dy);
        if (c < 0 || c == prev) continue;
        prev = c;
        if (hit_cnt[c] == 0u) continue;
        uint8_t before = hit_cnt[c]--;
#if OA_SINGLE_LOCK
        if (lk_on) {
            if (before >= OA_HIT_MIN && hit_cnt[c] < OA_HIT_MIN && !far_from_lock(c)) far_changed = true;   /* ô gần khối mất điểm */
            if (before >= OA_LOCK_FAR_HITS && hit_cnt[c] < OA_LOCK_FAR_HITS) {
                for (uint8_t k = 0; k < lk_far_n; k++)
                    if (lk_far[k] == c) { lk_far[k] = lk_far[--lk_far_n]; far_changed = true; break; }
            }
            continue;
        }
#endif
        if (before >= OA_HIT_MIN && hit_cnt[c] < OA_HIT_MIN) occ_remove((uint16_t)c);
    }
#if OA_SINGLE_LOCK
    if (lk_on) {
        /* tia trống đi qua sát tâm khối đã chốt -> khối có thể là vật ảo */
        if (dist > 0.0f && dist_point_seg(lk_x, lk_y, ox, oy, ox + dist * dx, oy + dist * dy) < OA_LOCK_CLEAR_R) {
            lk_score -= 1.0f;
            if (lk_score <= 0.0f) { unlock(); return; }
        }
        if (far_changed) rebuild_locked();
    }
#endif
}

/* Cộng điểm 1 ô; trả chỉ số ô nếu nó vừa vượt ngưỡng thr, -1 nếu không */
static int add_cell(float x, float y, uint8_t w, uint8_t thr)
{
    if (!OA_Accepts(x, y)) return -1;
    int c = cell_of(x, y);
    uint8_t before = hit_cnt[c];
    uint16_t v = (uint16_t)(before + w);
    hit_cnt[c] = (uint8_t)((v > 255u) ? 255u : v);
    return (before < thr && hit_cnt[c] >= thr) ? c : -1;
}

bool OA_AddHit(float x, float y, uint8_t w)
{
    int c = add_cell(x, y, w, OA_HIT_MIN);
    if (c >= 0 && occ_n < OA_MAX_OCC) {
        occ_list[occ_n++] = (uint16_t)c;
        return true;
    }
    return false;
}

bool OA_AddFace(float ox, float oy, float ca, float sa, float z, bool confirmed)
{
#if !OA_SINGLE_LOCK
    bool any = false;
    for (int k = 0; k < 3; k++) {                       /* 1, 5, 9 cm sau mặt */
        float d = z + 0.01f + 0.04f * (float)k;
        any |= OA_AddHit(ox + d * ca, oy + d * sa, confirmed ? (uint8_t)OA_HIT_MIN : 1u);
    }
    return any;
#else
    float fx = ox + z * ca, fy = oy + z * sa;           /* mặt chạm */
    float ex = ox + (z + OA_LOCK_DEPTH) * ca, ey = oy + (z + OA_LOCK_DEPTH) * sa;   /* ước lượng tâm khối */
    if (!OA_Accepts(fx, fy) && !OA_Accepts(ex, ey)) return false;
    float we = 0.30f / fmaxf(z, 0.05f);                 /* mẫu gần chính xác hơn (chùm hẹp hơn) */
    if (we > 3.0f) we = 3.0f;
    if (we < 0.5f) we = 0.5f;

    if (lk_on) {
        float dx = ex - lk_x, dy = ey - lk_y;
        if (dx * dx + dy * dy <= OA_LOCK_MERGE * OA_LOCK_MERGE) {
            /* cùng vật: chỉnh tâm */
            lk_sx += ex * we; lk_sy += ey * we; lk_sw += we;
            float nx = lk_sx / lk_sw, ny = lk_sy / lk_sw;
            lk_score = fminf(lk_score + 1.0f, OA_LOCK_SCORE_MAX);
            bool moved = fabsf(nx - lk_x) + fabsf(ny - lk_y) > 0.005f;
            lk_x = nx; lk_y = ny;
            for (int k = 0; k < 3; k++) {                   /* lưới quanh khối vẫn cộng như cũ */
                float d = z + 0.01f + 0.04f * (float)k;
                if (add_cell(ox + d * ca, oy + d * sa, confirmed ? (uint8_t)OA_HIT_MIN : 1u, OA_HIT_MIN) >= 0) moved = true;
            }
            if (moved) rebuild_locked();
            return false;
        }
        /* xa khối đã chốt: chỉ thêm khi 1 ô dồn đủ OA_LOCK_FAR_HITS (dừng gấp xác nhận = đủ luôn) */
        bool added = false;
        uint8_t w = confirmed ? (uint8_t)OA_LOCK_FAR_HITS : 1u;
        for (int k = 0; k < 3; k++) {
            float d = z + 0.01f + 0.04f * (float)k;
            int c = add_cell(ox + d * ca, oy + d * sa, w, OA_LOCK_FAR_HITS);
            if (c >= 0 && far_from_lock(c) && lk_far_n < LK_FAR) { lk_far[lk_far_n++] = (uint16_t)c; added = true; }
        }
        if (added) rebuild_locked();
        return added;
    }

    /* chưa chốt: nhớ ước lượng tâm, lưới như cũ */
    lk_rx[lk_rh] = ex; lk_ry[lk_rh] = ey; lk_rw[lk_rh] = we;
    lk_rh = (uint8_t)((lk_rh + 1u) % LK_RING);
    if (lk_rn < LK_RING) lk_rn++;
    int first = -1;
    for (int k = 0; k < 3; k++) {
        float d = z + 0.01f + 0.04f * (float)k;
        int c = add_cell(ox + d * ca, oy + d * sa, confirmed ? (uint8_t)OA_HIT_MIN : 1u, OA_HIT_MIN);
        if (c >= 0 && first < 0) first = c;
    }
#if OA_FAST_LOCK_N > 0
    /* 29/11: chốt nhanh — N ước lượng tâm gần nhất cùng nằm trong OA_FAST_LOCK_TOL quanh trung bình thì chốt ngay,
     * không đợi 1 ô lưới 2 cm dồn đủ OA_HIT_MIN (nhiễu ToF rải điểm ra nhiều ô; log 29/11: ToF4 thấy vật từ ~35 cm
     * nhưng ~1 s sau mới chốt). */
    if (first < 0 && lk_rn >= OA_FAST_LOCK_N) {
        float mx = 0.0f, my = 0.0f;
        for (uint8_t k = 1; k <= OA_FAST_LOCK_N; k++) {
            uint8_t i = (uint8_t)((lk_rh + LK_RING - k) % LK_RING);
            mx += lk_rx[i]; my += lk_ry[i];
        }
        mx /= (float)OA_FAST_LOCK_N; my /= (float)OA_FAST_LOCK_N;
        bool tight = OA_Accepts(mx, my);
        for (uint8_t k = 1; k <= OA_FAST_LOCK_N && tight; k++) {
            uint8_t i = (uint8_t)((lk_rh + LK_RING - k) % LK_RING);
            float dx = lk_rx[i] - mx, dy = lk_ry[i] - my;
            if (dx * dx + dy * dy > OA_FAST_LOCK_TOL * OA_FAST_LOCK_TOL) tight = false;
        }
        if (tight) { lock_at(mx, my, (float)OA_HIT_MIN); return true; }
    }
#endif
    if (first < 0) return false;
    lock_at(cell_x(first), cell_y(first), (float)hit_cnt[first]);
    return true;
#endif
}

bool OA_HitsNearBox(const Box2D_t *b, float margin)
{
    for (uint8_t i = 0; i < occ_n; i++) {
        if (dist_point_box(cell_x(occ_list[i]), cell_y(occ_list[i]), b) < margin) return true;
    }
    return false;
}

/* Khoảng cách từ điểm tới "khối" của một ô có vật (ô vuông 2 cm) */
static float dist_point_occ(float px, float py, uint16_t c)
{
    Box2D_t b;
    b.x_min = cell_x(c) - 0.5f * OA_RES; b.x_max = b.x_min + OA_RES;
    b.y_min = cell_y(c) - 0.5f * OA_RES; b.y_max = b.y_min + OA_RES;
    return dist_point_box(px, py, &b);
}

float OA_DistOccupied(float x, float y)
{
    float best = 9.0f;
    for (uint8_t i = 0; i < occ_n; i++) {
        float d = dist_point_occ(x, y, occ_list[i]);
        if (d < best) best = d;
    }
    return best;
}

bool OA_PathBlocked(float px, float py, const Point2D_t *pts, uint8_t n, float lookahead)
{
    return OA_PathBlockedMargin(px, py, pts, n, lookahead, 0.0f);
}

bool OA_PathBlockedMargin(float px, float py, const Point2D_t *pts, uint8_t n, float lookahead, float extra)
{
    if (occ_n == 0 || n == 0) return false;
    float ax = px, ay = py, left = lookahead;
    for (uint8_t k = 0; k < n && left > 0.0f; k++) {
        float bx = pts[k].x, by = pts[k].y;
        float L = sqrtf((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
        bool whole = (L <= left);            /* tới hẳn waypoint (không bị cắt bớt) */
        if (L > left) {                      /* cắt bớt đoạn theo tầm nhìn */
            bx = ax + (bx - ax) * left / L;
            by = ay + (by - ay) * left / L;
            L = left;
        }
        for (uint8_t i = 0; i < occ_n; i++) {
            float cx = cell_x(occ_list[i]), cy = cell_y(occ_list[i]);
            float d = dist_point_seg(cx, cy, ax, ay, bx, by) - 0.5f * OA_RES * 1.4142f;
            if (d < OA_DRIVE_CLEAR + extra) return true;
            /* Xe dừng và xoay ở waypoint: mũi nhô 5.5 cm, vòng quay 6.9 cm -> quanh đó phải trống rộng hơn */
            if (whole) {
                float ex = cx - bx, ey = cy - by;
                if (sqrtf(ex * ex + ey * ey) - 0.5f * OA_RES * 1.4142f < OA_WP_CLEAR + extra) return true;
            }
        }
        left -= L;
        ax = bx; ay = by;
    }
    return false;
}

/* ============================== LẬP ĐƯỜNG (A*) ============================== */
static void heap_push(uint16_t f, uint16_t i)
{
    if (heap_n >= OA_HEAP) return;
    uint16_t k = heap_n++;
    while (k > 0) {
        uint16_t p = (uint16_t)((k - 1u) / 2u);
        if (heap[p].f <= f) break;
        heap[k] = heap[p];
        k = p;
    }
    heap[k].f = f; heap[k].i = i;
}

static HeapE_t heap_pop(void)
{
    HeapE_t top = heap[0];
    HeapE_t last = heap[--heap_n];
    uint16_t k = 0;
    for (;;) {
        uint16_t l = (uint16_t)(2u * k + 1u), r = (uint16_t)(l + 1u), m = l;
        if (l >= heap_n) break;
        if (r < heap_n && heap[r].f < heap[l].f) m = r;
        if (heap[m].f >= last.f) break;
        heap[k] = heap[m];
        k = m;
    }
    heap[k] = last;
    return top;
}

static uint8_t to_mm8(float d)
{
    float mm = d * 1000.0f;
    if (mm < 0.0f) mm = 0.0f;
    if (mm > 255.0f) mm = 255.0f;
    return (uint8_t)mm;
}

static void build_distance_maps(const Box2D_t *extra)
{
    for (int c = 0; c < OA_N; c++) {
        float x = cell_x(c), y = cell_y(c);
        /* băng dính: biên trái/phải/trên của sân và chữ U. y < 0 chỉ là vùng sau vạch đích. */
        float dt = fminf(fminf(x, FIELD_W - x), FIELD_H - y);
        dt = fminf(dt, dist_point_box(x, y, &U_ZONE));
        d_tape[c] = to_mm8(dt);

        float dobs = 1.0f;
        for (uint8_t i = 0; i < MAP_NUM_STATIC; i++) {
            float d = dist_point_box(x, y, &MAP_STATIC_OBS[i]);
            if (d < dobs) dobs = d;
        }
        if (extra) {
            float d = dist_point_box(x, y, extra);
            if (d < dobs) dobs = d;
        }
        for (uint8_t i = 0; i < occ_n; i++) {
            float d = dist_point_occ(x, y, occ_list[i]);
            if (d < dobs) dobs = d;
        }
        d_obs[c] = to_mm8(dobs);
    }
}

static bool cell_free(int c, uint8_t thr_obs, uint8_t thr_tape, int start)
{
    return c == start || (d_obs[c] >= thr_obs && d_tape[c] >= thr_tape);
}

/* Đoạn thẳng (ax,ay)-(bx,by) chỉ đi qua ô trống */
static bool line_free(float ax, float ay, float bx, float by, uint8_t to, uint8_t tt, int start)
{
    float L = sqrtf((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
    int n = (int)(L / 0.01f) + 1;
    for (int k = 0; k <= n; k++) {
        float t = (float)k / (float)n;
        int c = cell_of(ax + (bx - ax) * t, ay + (by - ay) * t);
        if (c < 0) return false;
        if (!cell_free(c, to, tt, start)) return false;
    }
    return true;
}

static bool astar(int start, uint8_t thr_obs, uint8_t thr_tape, int *goal_out)
{
    for (int c = 0; c < OA_N; c++) { g_cost[c] = 0xFFFFu; parent_dir[c] = 255u; closed[c] = 0u; }
    heap_n = 0;
    g_cost[start] = 0;
    heap_push(0, (uint16_t)start);

    while (heap_n > 0) {
        HeapE_t e = heap_pop();
        int c = e.i;
        if (closed[c]) continue;
        closed[c] = 1;
        if (cell_y(c) <= GOAL_Y) { *goal_out = c; return true; }

        int cx = c % OA_NX, cy = c / OA_NX;
        for (uint8_t d = 0; d < 8; d++) {
            int nx = cx + DX[d], ny = cy + DY[d];
            if (nx < 0 || ny < 0 || nx >= OA_NX || ny >= OA_NY) continue;
            int n = ny * OA_NX + nx;
            if (closed[n] || !cell_free(n, thr_obs, thr_tape, start)) continue;
            /* phạt đi sát vật / sát băng dính -> đường nằm giữa khe */
            uint16_t pen = 0;
            if (d_obs[n] < 110u)  pen = (uint16_t)(pen + (110u - d_obs[n]) / 2u);
            if (d_tape[n] < 70u)  pen = (uint16_t)(pen + (70u - d_tape[n]) / 2u);
            uint32_t g = (uint32_t)g_cost[c] + STEP_MM[d] + pen;
            if (g >= g_cost[n]) continue;
            g_cost[n] = (uint16_t)g;
            parent_dir[n] = d;
            float hy = (cell_y(n) - GOAL_Y) * 1000.0f;           /* ước lượng còn lại (mm) */
            uint32_t f = g + (uint32_t)((hy > 0.0f) ? hy : 0.0f);
            heap_push((uint16_t)((f > 65535u) ? 65535u : f), (uint16_t)n);
        }
    }
    return false;
}

bool OA_Plan(float sx, float sy, const Box2D_t *extra, Point2D_t *out, uint8_t max_out, uint8_t *n_out)
{
    int start = cell_of(sx, sy);
    if (start < 0 || max_out < 2) return false;
    build_distance_maps(extra);

    /* Bậc A: đủ rộng để xoay tại chỗ ở mọi điểm. Bậc B: chỉ đủ để đi qua. */
    const uint8_t THR_OBS[2]  = { to_mm8(OA_ROT_CLEAR),  to_mm8(OA_DRIVE_CLEAR) };
    const uint8_t THR_TAPE[2] = { to_mm8(OA_TAPE_ROT),   to_mm8(OA_TAPE_DRIVE) };

    for (int tier = 0; tier < 2; tier++) {
        uint8_t to = THR_OBS[tier], tt = THR_TAPE[tier];
        int goal;
        if (!astar(start, to, tt, &goal)) continue;

        /* Lần ngược ô đích -> ô xuất phát */
        int np = 0, c = goal;
        while (c != start && np < OA_MAX_PATH) {
            path[np++] = (uint16_t)c;
            uint8_t d = parent_dir[c];
            c = c - DX[d] - DY[d] * OA_NX;
        }
        if (np >= OA_MAX_PATH) continue;
        path[np++] = (uint16_t)start;
        for (int i = 0; i < np / 2; i++) { uint16_t t = path[i]; path[i] = path[np - 1 - i]; path[np - 1 - i] = t; }

        /* Rút gọn: từ điểm hiện tại nhảy tới điểm xa nhất nhìn thấy được,
         * điểm dừng giữa đường phải đủ rộng để xoay tại chỗ. */
        uint8_t n = 0;
        out[n].x = sx; out[n].y = sy; n++;
        int i = 0;
        float ax = sx, ay = sy;
        bool fail = false;
        while (i < np - 1) {
            int j = np - 1;
            for (; j > i + 1; j--) {
                bool rot_ok = (j == np - 1) ||
                              (d_obs[path[j]] >= THR_OBS[0] && d_tape[path[j]] >= THR_TAPE[0]);
                if (rot_ok && line_free(ax, ay, cell_x(path[j]), cell_y(path[j]), to, tt, start)) break;
            }
            if (n >= max_out) { fail = true; break; }
            ax = cell_x(path[j]); ay = cell_y(path[j]);
            out[n].x = ax; out[n].y = ay; n++;
            i = j;
        }
        if (fail) continue;
        *n_out = n;
        return true;
    }
    return false;
}
