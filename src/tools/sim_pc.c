/**
 * sim_pc.c - Mô phỏng cả lượt chạy trên PC bằng ĐÚNG code robot_core.c / obstacle_avoid.c / map_data.c.
 *
 * Build (trong thư mục src):
 *   gcc -O2 -ICore/Inc tools/sim_pc.c Core/Src/robot_core.c Core/Src/obstacle_avoid.c Core/Src/map_data.c -lm -o sim
 * Chạy:
 *   ./sim                  -> chạy bộ kịch bản mặc định
 *   ./sim X Y              -> 1 lượt với vật ngẫu nhiên THẬT đặt tâm tại (X, Y) mét, in chi tiết
 *   ./sim none             -> 1 lượt không có vật ngẫu nhiên
 *
 * Mô hình: motor quán tính bậc 1, bánh trái/phải sai bán kính +1.5% / -1%, gyro lệch 0.02 rad/s + nhiễu,
 *          ToF nhiễu ~1 cm. KHÔNG có trượt bánh thật.
 *          SIM_PHANTOM=1: thêm lỗi ToF như sân thật (chùm tia rộng, ToF5 thấy sàn, số đo sai ngẫu nhiên).
 *          SIM_SEED=n   : đổi bộ số ngẫu nhiên để chạy nhiều lần.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "robot_core.h"
#include "robot_config.h"
#include "obstacle_avoid.h"

static FILE *trace;                 /* SIM_TRACE=file: ghi quy dao de xem bang sim_view.py */
static int  detect_mode;            /* ./sim grid: dung luot o lan dau ToF danh dau vat, ghi lai xe dang o dau */
static char det_ch;
static double det_x, det_y;

static double rnd(void) { return (rand() + 0.5) / ((double)RAND_MAX + 1); }
static double gauss(void) { return sqrt(-2 * log(rnd())) * cos(2 * M_PI * rnd()); }

static double motor(double v, double pwm)
{
    double vss = 0, a = fabs(pwm);
    /* Duong cong do that (test 4, phim k + d): bat dau quay o PWM 280, v = (PWM - 108) / 3110 m/s */
    if (a > 280) vss = (pwm > 0 ? 1 : -1) * (a - 108) / 3110.0;
    double tau = (pwm == 0) ? 0.015 : 0.03;
    return v + (vss - v) * 0.001 / tau;
}

static double ray_box(double ox, double oy, double dx, double dy, const Box2D_t *b)
{
    double tmin = 0, tmax = RAY_MAX_RANGE;
    double o[2] = {ox, oy}, d[2] = {dx, dy}, lo[2] = {b->x_min, b->y_min}, hi[2] = {b->x_max, b->y_max};
    for (int k = 0; k < 2; k++) {
        if (fabs(d[k]) < 1e-9) { if (o[k] < lo[k] || o[k] > hi[k]) return RAY_MAX_RANGE; }
        else {
            double t1 = (lo[k] - o[k]) / d[k], t2 = (hi[k] - o[k]) / d[k];
            if (t1 > t2) { double t = t1; t1 = t2; t2 = t; }
            if (t1 > tmin) tmin = t1;
            if (t2 < tmax) tmax = t2;
            if (tmin > tmax) return RAY_MAX_RANGE;
        }
    }
    return tmin > 0 ? tmin : RAY_MAX_RANGE;
}

/* Bang dinh den rong 2 cm nam NGOAI mep trong cua bien / khoi giua, va vach xuat phat-dich y in [-2,0] cm */
static int on_tape(double px, double py)
{
    if (px < 0 && px > -0.02) return 1;
    if (px > 1.8 && px < 1.82) return 1;
    if (py > 1.2 && py < 1.22) return 1;
    if (py < 0 && py > -0.02 && (px < 0.6 || px > 1.2)) return 1;
    if (py < 0.6 && ((px > 0.6 && px < 0.62) || (px > 1.18 && px < 1.2))) return 1;
    if (px > 0.6 && px < 1.2 && py < 0.6 && py > 0.58) return 1;
    return 0;
}
static const double IRP[4][2] = {{-0.033, -0.0391}, {0.0217, -0.0391}, {-0.033, 0.0392}, {0.0218, 0.039}};
static double ir_out_max;            /* IR goc di ra ngoai mep trong bao xa (m) */

static double dbox(double px, double py, const Box2D_t *b)
{
    double dx = fmax(fmax(b->x_min - px, 0), px - b->x_max), dy = fmax(fmax(b->y_min - py, 0), py - b->y_max);
    if (dx == 0 && dy == 0) return -fmin(fmin(px - b->x_min, b->x_max - px), fmin(py - b->y_min, b->y_max - py));
    return hypot(dx, dy);
}

/* Khoi tinh THAT tren san. SIM_MAP_ERR=cm: moi khoi that lech ngau nhien toi +-cm so voi ban do firmware
 * (static_boxes_cm chua do tren san that). Firmware van dung ban do goc. */
static Box2D_t TS[64];                 /* >= MAP_NUM_STATIC (bien, khong phai hang) */
static void true_map_init(unsigned seed)
{
    double e = getenv("SIM_MAP_ERR") ? atof(getenv("SIM_MAP_ERR")) / 100.0 : 0.0;
    unsigned s = seed * 2654435761u + 12345u;
    for (int i = 0; i < MAP_NUM_STATIC; i++) {
        double d[2];
        for (int k = 0; k < 2; k++) { s = s * 1103515245u + 12345u; d[k] = e * (((s >> 8) & 0xFFFF) / 32767.5 - 1.0); }
        TS[i] = MAP_STATIC_OBS[i];
        TS[i].x_min += (float)d[0]; TS[i].x_max += (float)d[0];
        TS[i].y_min += (float)d[1]; TS[i].y_max += (float)d[1];
    }
}
static double true_ray1(double ox, double oy, double a)
{
    double d = RAY_MAX_RANGE;
    for (int i = 0; i < MAP_NUM_STATIC; i++) { double t = ray_box(ox, oy, cos(a), sin(a), &TS[i]); if (t < d) d = t; }
    return d;
}
/* Nhu RobotCore_Raycast (3 tia +-TOF_RAY_SPREAD) nhung tren khoi THAT */
static double true_raycast(double x, double y, double th, int s)
{
    const TofMount_t *m = &TOF_MOUNT[s];
    double ox = x + m->lx * cos(th) - m->ly * sin(th), oy = y + m->lx * sin(th) + m->ly * cos(th), a = th + m->alpha;
    return fmin(true_ray1(ox, oy, a), fmin(true_ray1(ox, oy, a - TOF_RAY_SPREAD), true_ray1(ox, oy, a + TOF_RAY_SPREAD)));
}

/* has_obs = 0: không có vật ngẫu nhiên. Trả 1 nếu về đích, không va chạm. */
static int run(int has_obs, double ox, double oy, int verbose, unsigned seed, int lift_at_ms, const char *name)
{
    int phantom = getenv("SIM_PHANTOM") ? atoi(getenv("SIM_PHANTOM")) : 0;
    double tof4_floor = getenv("SIM_TOF4_FLOOR") ? atof(getenv("SIM_TOF4_FLOOR")) : 0.0;
    double press_rot =getenv("SIM_PRESS_ROT") ? atof(getenv("SIM_PRESS_ROT")) * M_PI / 180.0 : 0.0;
    if (getenv("SIM_SEED")) seed += 1000u * (unsigned)atoi(getenv("SIM_SEED"));
    srand(seed);
    true_map_init(seed);
    Box2D_t truebox = { (float)(ox - 0.05), (float)(oy - 0.05), (float)(ox + 0.05), (float)(oy + 0.05) };
    int has_obs2 = 0; Box2D_t truebox2 = {0};
    if (has_obs && getenv("SIM_OBS2")) {
        double o2x = 0, o2y = 0;
        if (sscanf(getenv("SIM_OBS2"), "%lf,%lf", &o2x, &o2y) == 2) {
            has_obs2 = 1;
            truebox2 = (Box2D_t){ (float)(o2x - 0.05), (float)(o2y - 0.05), (float)(o2x + 0.05), (float)(o2y + 0.05) };
        }
    }
    double x = START_POSE.x, y = START_POSE.y, th = START_POSE.theta, vl = 0, vr = 0, dl = 0, dr = 0;
    double scaleL = 1.015, scaleR = 0.99, bias = 0.02;
    if (getenv("SIM_SCALE_L")) scaleL = atof(getenv("SIM_SCALE_L"));
    double gk = getenv("SIM_GYRO_K") ? atof(getenv("SIM_GYRO_K")) : 1.0;
    /* SIM_SLIP=t_ms,dai_ms,ti_le: tu t_ms (tinh tu luc bam START) trong dai_ms, banh van quay va encoder van dem
     *   nhung xe chi di duoc ti_le quang duong (0 = xe dung yen, banh quay tron: nhu xe ti vao vat).
     * SIM_KICK=t_ms,dx_cm,dy_cm: luc t_ms xe that bi xo lech (dx, dy) cm, encoder khong biet (nhu bi day/va vat). */
    int slip_t = -1, slip_len = 0, kick_t = -1; double slip_k = 1.0, kick_dx = 0, kick_dy = 0;
    if (getenv("SIM_SLIP")) { sscanf(getenv("SIM_SLIP"), "%d,%d,%lf", &slip_t, &slip_len, &slip_k); slip_t += 2600; }
    if (getenv("SIM_KICK")) { sscanf(getenv("SIM_KICK"), "%d,%lf,%lf", &kick_t, &kick_dx, &kick_dy); kick_t += 2600; }
    double err_end = 0;
    ir_out_max = 0;
    SensorFrame_t f; memset(&f, 0, sizeof f);
    ActuatorCmd_t o; memset(&o, 0, sizeof o);
    RobotCore_Init();
    if (getenv("SIM_SPEED")) RobotCore_SetSpeed((float)atof(getenv("SIM_SPEED")));   /* m/s, nhu lenh V.. qua Bluetooth */
    if (getenv("SIM_SPEED_C")) RobotCore_SetSpeedCommon((float)atof(getenv("SIM_SPEED_C")));   /* lenh C..: tuyen chung */
    if (getenv("SIM_SPEED_N")) RobotCore_SetSpeedBranch((float)atof(getenv("SIM_SPEED_N")));   /* lenh N..: o 4/5 */
    f.auto_mode = true;
    f.dip = getenv("SIM_DIP") ? (uint8_t)atoi(getenv("SIM_DIP")) : 0;   /* 1 = odo toi Q, 3 = odo full */
    for (int i = 0; i < 4; i++) f.ir_adc[i] = 1000;
    double maxerr = 0, minclear = 1, minclear_tape = 1, minclear_obs = 1, minclear_st = 1; int dung_ms = 0, n_dung = 0, dang_dung = 0; double tv = 0, v_prev = 0, amax = 0;   /* minclear_st: khoi TINH, chi khi x >= 1.0 (nhanh sau Q) */
    int finish_ms = -1, lifted = 0, stuck_ms = 0, n_stuck = 0;
    RobotTelemetry_t t;
    Point2D_t last_route[48]; uint8_t last_n = 0;
    if (trace) {
        fprintf(trace, "N %s\n", name);
        fprintf(trace, "O %d %.4f %.4f\n", has_obs, ox, oy);
    }

    for (int ms = 0; ms < 180000; ms++) {
        vl = motor(vl, o.pwm_left); vr = motor(vr, o.pwm_right);
        if (lifted == 1) vl = vr = 0;
        double vL = vl * scaleL, vR = vr * scaleR, v = (vL + vR) / 2, w = (vR - vL) / WHEEL_BASE_M;
        /* SIM_PRESS_ROT=do: ngon tay an nut lam xe xoay chung ay do (trong 100 ms luc an nut) */
        if (press_rot != 0 && ms >= 2500 && ms < 2600) w += press_rot / 0.1;
        double kb = (slip_t >= 0 && ms >= slip_t && ms < slip_t + slip_len) ? slip_k : 1.0;   /* truot banh */
        x += kb * v * cos(th) * 0.001; y += kb * v * sin(th) * 0.001; th += w * 0.001;
        if (ms == kick_t) { x += kick_dx / 100.0; y += kick_dy / 100.0; }
        dl += vl * 0.001; dr += vr * 0.001;
        f.enc_left_ticks  = (int32_t)floor(dl / METERS_PER_TICK);
        f.enc_right_ticks = (int32_t)floor(dr / METERS_PER_TICK);
        /* SIM_GYRO_DEAD=t_ms: tu t_ms gyro dung so (I2C treo, firmware khong biet). SIM_GYRO_FAIL=t_ms: tu t_ms bao gyro_fail */
        static int gdead = -2, gfail = -2;
        if (gdead == -2) { gdead = getenv("SIM_GYRO_DEAD") ? atoi(getenv("SIM_GYRO_DEAD")) + 2600 : -1; gfail = getenv("SIM_GYRO_FAIL") ? atoi(getenv("SIM_GYRO_FAIL")) + 2600 : -1; }
        f.gyro_fail = (gfail >= 0 && ms >= gfail) ? 1u : 0u;
        if (ms % 2 == 0 && !(gdead >= 0 && ms >= gdead) && !f.gyro_fail) f.gyro_z_rad_s = (float)(gk * w + bias + 0.003 * gauss());
        for (int s = 0; s < NUM_TOF; s++) if ((ms + s * 7) % 33 == 0) {
            const TofMount_t *m = &TOF_MOUNT[s];
            double sx = x + m->lx * cos(th) - m->ly * sin(th), sy = y + m->lx * sin(th) + m->ly * cos(th);
            double a = th + m->alpha;
            double z = true_raycast(x, y, th, s);
            if (has_obs) { double zz = ray_box(sx, sy, cos(a), sin(a), &truebox); if (zz < z) z = zz; }
            if (has_obs2) { double zz = ray_box(sx, sy, cos(a), sin(a), &truebox2); if (zz < z) z = zz; }
            if (phantom) {
                /* Mo phong loi ToF thay tren san that (SIM_PHANTOM=1):
                 *  - chum tia rong +-12 do: 30% mau thay goc vat nam lech truc
                 *  - ToF5 chuc xuong san: 40% mau doc 18-30 cm
                 *  - 2% mau doc sai ngau nhien 8-50 cm */
                if (rnd() < 0.30) {
                    double sgn = rnd() < 0.5 ? -1.0 : 1.0;
                    double zw = true_raycast(x, y, th + sgn * 0.21, s);
                    if (zw < z) z = zw;
                }
                if (s == 4 && rnd() < 0.40) { double zf = 0.18 + 0.12 * rnd(); if (zf < z) z = zf; }
                if (rnd() < 0.02 * phantom) { double zr = 0.08 + 0.42 * rnd(); if (zr < z) z = zr; }
            }
            /* SIM_TOF4_FLOOR=p: ToF4 (giua) chuc xuong thay san, ti le p mau doc 12-26 cm (nhu san that truoc khi tat ToF4) */
            if (s == 3 && tof4_floor > 0 && rnd() < tof4_floor) { double zf = 0.12 + 0.14 * rnd(); if (zf < z) z = zf; }
            if (z < 1.4) z += (0.005 + 0.01 * z) * gauss();
            { static const float off[NUM_TOF] = TOF_OFFSET_INIT; if (z < 1.4) z += off[s]; }   /* cam bien that doc du offset, firmware tru lai */
            if (z < 1.4 && getenv("SIM_TOF_BIAS") && (s == 1 || s == 2 || s == 4)) z += atof(getenv("SIM_TOF_BIAS"));
            if (z > 1.2) z = 8.19;
            f.tof_m[s] = (float)z; f.tof_seq[s]++;
        }
        f.btn_start = (ms >= 2500 && ms < 2600);
        if (lifted == 0) for (int k = 0; k < 4; k++) {
            double ix = x + IRP[k][0] * cos(th) - IRP[k][1] * sin(th), iy = y + IRP[k][0] * sin(th) + IRP[k][1] * cos(th);
            f.ir_adc[k] = on_tape(ix, iy) ? 3700 : 1000;
            if (ms > 2500 && iy > 0.03) {        /* do IR di ra ngoai mep trong (bo vach xuat phat/dich) */
                double o = fmax(fmax(-ix, ix - 1.8), iy - 1.2);
                if (iy < 0.6 && ix > 0.6 && ix < 1.2) o = fmax(o, fmin(fmin(ix - 0.6, 1.2 - ix), 0.6 - iy));
                if (o > ir_out_max) ir_out_max = o;
            }
        }
        if (lift_at_ms > 0 && ms == lift_at_ms) { lifted = 1; for (int i = 0; i < 4; i++) f.ir_adc[i] = 4000; }
        if (lifted == 1 && ms == lift_at_ms + 3000) {
            RobotCore_GetTelemetry(&t);
            /* Chi dat xe sang cho moi khi firmware THUC SU bao bi nhac (gan dich no co y tat phat hien nhac) */
            if (t.state == ST_LIFTED) { x = t.resume_pose.x; y = t.resume_pose.y; th = t.resume_pose.theta; }
            for (int i = 0; i < 4; i++) f.ir_adc[i] = 1000;
            lifted = 2;
            if (verbose) printf("  [nhac xe] dat lai tai (%.3f, %.3f, %.0f do), vach %d\n", x, y, th * 57.3, t.last_line);
        }
        if (lifted == 2 && ms >= lift_at_ms + 3500 && ms < lift_at_ms + 3600) f.btn_start = true;

        RobotCore_Step_1ms(&f, &o);
        RobotCore_Background();                      /* như App_Loop trên STM32 */
        RobotCore_GetTelemetry(&t);

        if (t.state == ST_RUN_COMMON || t.state == ST_RUN_BRANCH || t.state == ST_OBSERVE || t.state == ST_REPLAN) {
            double e = hypot(t.x - x, t.y - y); if (e > maxerr) maxerr = e;
            /* do muot: thoi gian dung yen (|v| < 3 cm/s, ca luc dung xoay tai cho) + so lan dung, tinh tu sau 4 s (bo luc bam START + do gyro) */
            /* do muot toc do: tong bien thien |dv| (loc 20 ms) va gia toc lon nhat */
            if (ms % 20 == 0) { double dv = fabs(v - v_prev); tv += dv; if (dv / 0.02 > amax) amax = dv / 0.02; v_prev = v; }
            if (ms > 4000 && fabs(v) < 0.03) { dung_ms++; if (!dang_dung) { n_dung++; dang_dung = 1; } } else if (fabs(v) > 0.08) dang_dung = 0;
            for (int i = 0; i <= 20; i++) for (int side = 0; side < 4; side++) {
                double u = i / 20.0, bx, by;
                if (side == 0) { bx = AXLE_TO_NOSE_M; by = -0.0415 + 0.083 * u; }
                else if (side == 1) { bx = -AXLE_TO_TAIL_M; by = -0.0415 + 0.083 * u; }
                else if (side == 2) { bx = -AXLE_TO_TAIL_M + 0.099 * u; by = 0.0415; }
                else { bx = -AXLE_TO_TAIL_M + 0.099 * u; by = -0.0415; }
                double px = x + bx * cos(th) - by * sin(th), py = y + bx * sin(th) + by * cos(th);
                for (int k = 0; k < MAP_NUM_STATIC; k++) { double d = dbox(px, py, &TS[k]); if (d < minclear) minclear = d; if (x >= 1.0 && d < minclear_st) minclear_st = d; }
                if (has_obs) { double d = dbox(px, py, &truebox); if (d < minclear) minclear = d; if (d < minclear_obs) minclear_obs = d; }
                if (has_obs2) { double d = dbox(px, py, &truebox2); if (d < minclear) minclear = d; if (d < minclear_obs) minclear_obs = d; }
            }
            /* tâm xe so với băng dính (biên sân + chữ U); y<0 chỉ hợp lệ ở vạch xuất phát/đích */
            Box2D_t U = {0.60f, -1.0f, 1.20f, 0.60f};
            double dt = fmin(fmin(x, 1.8 - x), 1.2 - y); dt = fmin(dt, dbox(x, y, &U));
            if (dt < minclear_tape) minclear_tape = dt;
        }
        if (trace && ms % 20 == 0) {
            fprintf(trace, "P %d %.4f %.4f %.4f %.4f %.4f %d %d %d %u", ms, x, y, th, t.x, t.y, t.state,
                    t.branch, t.branch_confident ? 1 : 0, t.n_replans);
            for (int s = 0; s < NUM_TOF; s++) fprintf(trace, " %.3f", f.tof_m[s]);
            fprintf(trace, "\n");
            Point2D_t r[48]; uint8_t n = RobotCore_GetRoute(r, 48);
            if (n != last_n || memcmp(r, last_route, n * sizeof r[0]) != 0) {
                fprintf(trace, "R %d %u", ms, n);
                for (int i = 0; i < n; i++) fprintf(trace, " %.4f %.4f", r[i].x, r[i].y);
                fprintf(trace, "\n");
                memcpy(last_route, r, n * sizeof r[0]); last_n = n;
            }
        }
        if (verbose) {                 /* chot vat (OA_SINGLE_LOCK): in moi lan tam khoi doi > 1 cm */
            static float plx = -9, ply = -9; float lx, ly;
            if (OA_Locked(&lx, &ly)) {
                if (fabsf(lx - plx) + fabsf(ly - ply) > 0.01f) {
                    printf("  t=%5.2f CHOT VAT tam=(%.3f,%.3f) xe=(%.3f,%.3f)\n", ms / 1000.0, lx, ly, x, y);
                    plx = lx; ply = ly;
                }
            } else if (plx > -9) { printf("  t=%5.2f BO CHOT\n", ms / 1000.0); plx = ply = -9; }
        }
        if (verbose && ms % 2000 == 0)
            printf("  t=%5.1f st=%d that=(%.3f,%.3f,%4.0f) uoc=(%.3f,%.3f) wp=%u/%u ln=%d br=%d%s vat=%u rp=%u\n",
                   ms / 1000.0, t.state, x, y, fmod(th * 57.3 + 540, 360) - 180, t.x, t.y, t.wp_idx, t.route_len,
                   t.last_line, t.branch, t.branch_confident ? "" : "?", t.n_occupied, t.n_replans);
        if (detect_mode && t.n_occupied > 0 && t.state != ST_IDLE) {   /* IDLE: luoi con so cua luot truoc */
            /* 3 = dang di trong o 3 (toi wp3), 4 = doan wp3 -> Q, Q = dang quet o Q, B = da vao nhanh */
            det_ch = (t.state == ST_RUN_COMMON) ? (t.wp_idx <= 3 ? '3' : '4') :
                     (t.state == ST_OBSERVE) ? 'Q' : 'B';
            det_x = x; det_y = y;
            return 1;
        }
        if (t.state == ST_FINISH) { finish_ms = ms; err_end = hypot(t.x - x, t.y - y); break; }
        if (t.state == ST_STUCK) {
            if (stuck_ms == 0) n_stuck++;
            if (++stuck_ms >= 5000) { if (verbose) printf("  STUCK\n"); break; }   /* ket han 5 s = that bai */
        } else stuck_ms = 0;
    }
    int ok = finish_ms > 0 && minclear > 0.0;
    if (trace) fprintf(trace, "E %d %d %.4f %.4f\n", ok, finish_ms, minclear, maxerr);
    if (!detect_mode) printf("%-26s %s stuck=%d ra_bien=%4.1fmm t=%5.1fs nhanh=%d%s vat=%2u lapdg=%u  saiso=%4.1fmm  ho_vat=%5.1fmm  ho_bang=%5.1fmm  sai_cuoi=%4.1fmm  ho_vat_la=%5.1fmm  ho_tinh_nhanh=%5.1fmm dung=%4.2fs n_dung=%d tuyen=%d tv=%.2f amax=%.1f\n",
           name, ok ? "OK  " : "LOI ", n_stuck, ir_out_max * 1000, finish_ms > 0 ? (finish_ms - 2500) / 1000.0 : -1.0, t.branch,
           t.branch_confident ? " " : "?", t.n_occupied, t.n_replans, maxerr * 1000, minclear * 1000, minclear_tape * 1000, err_end * 1000, minclear_obs * 1000, minclear_st * 1000, dung_ms / 1000.0, n_dung, t.route_id, tv, amax);
    if (verbose) {
        Point2D_t r[48]; uint8_t n = RobotCore_GetRoute(r, 48);
        printf("  tuyen cuoi:"); for (int i = 0; i < n; i++) printf(" (%.2f,%.2f)", r[i].x, r[i].y); printf("\n");
    }
    return ok;
}

int main(int argc, char **argv)
{
    const char *tp = getenv("SIM_TRACE");
    if (tp && *tp) trace = fopen(tp, "w");
    if (argc >= 2 && strcmp(argv[1], "none") == 0) { run(0, 0, 0, 1, 1, 0, "khong co vat"); return 0; }
    if (argc >= 2 && strcmp(argv[1], "lift") == 0) {   /* ./sim lift [ms_nhac] [co_vat 0/1] */
        int t_ms = argc >= 3 ? atoi(argv[2]) : 12000, obs = argc >= 4 ? atoi(argv[3]) : 1;
        run(obs, 1.30, 0.42, 1, argc >= 3 ? 50 + t_ms / 1000 : 41, t_ms, "nhac xe");
        return 0;
    }
    if (argc >= 2 && strcmp(argv[1], "liftsweep") == 0) {
        /* Nhac xe o moi thoi diem (moi 1 s) -> chinh xe dat lai co an toan khong */
        int pass = 0, total = 0;
        for (int obs = 0; obs < 2; obs++)
            for (int t_ms = 3000; t_ms <= 27000; t_ms += 1000) {
                char nm[64]; snprintf(nm, sizeof nm, "%s, nhac luc %4.1fs", obs ? "vat (1.30,0.42)" : "khong vat", t_ms / 1000.0);
                pass += run(obs, 1.30, 0.42, 0, 50 + t_ms / 1000, t_ms, nm); total++;
            }
        printf("==> %d/%d lan nhac xe OK\n", pass, total);
        return 0;
    }
    if (argc >= 2 && strcmp(argv[1], "grid") == 0) {
        /* Ban do: vat 10x10 cm dat o moi vi tri trong o 4/5 -> xe phat hien vat luc dang o dau */
        detect_mode = 1;
        printf("y\\x  ");
        for (double cx = 1.25; cx < 1.76; cx += 0.05) printf("%5.2f", cx);
        printf("\n");
        for (double cy = 1.15; cy > 0.04; cy -= 0.05) {
            printf("%4.2f ", cy);
            for (double cx = 1.25; cx < 1.76; cx += 0.05) {
                Box2D_t b = { (float)(cx - 0.05), (float)(cy - 0.05), (float)(cx + 0.05), (float)(cy + 0.05) };
                int overlap = 0;
                for (int k = 0; k < MAP_NUM_STATIC; k++) {
                    const Box2D_t *s = &MAP_STATIC_OBS[k];
                    if (b.x_min < s->x_max && b.x_max > s->x_min && b.y_min < s->y_max && b.y_max > s->y_min) overlap = 1;
                }
                if (overlap) { printf("    #"); continue; }
                det_ch = '.';
                run(1, cx, cy, 0, 1, 0, "");
                printf("    %c", det_ch);
                fflush(stdout);
            }
            printf("\n");
        }
        return 0;
    }
    if (argc >= 3) { run(1, atof(argv[1]), atof(argv[2]), getenv("SIM_QUIET") ? 0 : 1, 1, 0, "vat tai tham so"); return 0; }

    int pass = 0, total = 0;
    char name[64];
    printf("--- A. Vat dung tai 4 vi tri gia dinh R0..R3 (lop 1) ---\n");
    for (int k = 0; k < NUM_RANDOM_POS; k++) {
        const Box2D_t *b = &MAP_RANDOM_OBS[k];
        snprintf(name, sizeof name, "R%d", k);
        pass += run(1, (b->x_min + b->x_max) / 2, (b->y_min + b->y_max) / 2, 0, 1 + k, 0, name); total++;
    }
    printf("--- B. Vat LECH 6-8 cm khoi vi tri gia dinh (lop 1 sai -> lop 2 cuu) ---\n");
    const double off[4][2] = {{-0.07, 0.0}, {0.0, -0.07}, {0.06, 0.04}, {-0.06, 0.06}};
    for (int k = 0; k < NUM_RANDOM_POS; k++) {
        const Box2D_t *b = &MAP_RANDOM_OBS[k];
        double cx = (b->x_min + b->x_max) / 2 + off[k][0], cy = (b->y_min + b->y_max) / 2 + off[k][1];
        snprintf(name, sizeof name, "R%d lech (%.2f,%.2f)", k, cx, cy);
        pass += run(1, cx, cy, 0, 10 + k, 0, name); total++;
    }
    printf("--- C. Vat o vi tri HOAN TOAN KHAC (khong biet truoc) ---\n");
    const double pos[][2] = {{1.30, 0.42}, {1.33, 0.20}, {1.62, 0.36}, {1.48, 0.62}, {1.45, 0.85}, {1.70, 0.95}, {1.30, 0.10}};
    for (unsigned i = 0; i < sizeof pos / sizeof pos[0]; i++) {
        snprintf(name, sizeof name, "vat tai (%.2f,%.2f)", pos[i][0], pos[i][1]);
        pass += run(1, pos[i][0], pos[i][1], 0, 20 + i, 0, name); total++;
    }
    printf("--- D. Khong co vat + nhac xe giua chung ---\n");
    pass += run(0, 0, 0, 0, 40, 0, "khong co vat"); total++;
    pass += run(1, 1.30, 0.42, 0, 41, 12000, "vat (1.30,0.42) + nhac xe"); total++;
    printf("==> %d/%d kich ban OK\n", pass, total);
    return 0;
}
