#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
plan_routes.py  -  LOP 1: tu lap tuyen duong tu so do tren san that.

Dung TAI BUOI THI, sau khi do 4 vi tri danh dau vat ngau nhien:

    cd src/tools
    python plan_routes.py --R "1.50,0.95 1.65,0.70 1.30,0.33 1.60,0.08" --sim

Script se:
  1. Doc field.json (17 vat tinh, vi tri lap ToF, diem xuat phat). --R ghi de 4 vi tri ngau nhien (TAM khoi, met).
  2. Lap TUYEN CHUNG tu xuat phat toi diem Q, ne CA 17 vat tinh LAN 4 vi tri ngau nhien
     (vi chua biet vat nam o dau).
  3. Chon diem Q va 1-3 GOC QUET sao cho ToF phan biet duoc ca 4 gia thuyet
     (kiem tra ca khi xe lech 1.5 cm / 2 do).
  4. Lap 4 TUYEN NHANH tu Q ve dich, nhanh k ne 17 vat tinh + vat o R_k.
  5. Ghi de ../Core/Src/map_data.c (giu ban cu thanh map_data.c.bak), ve plan_result.svg.
  6. (--sim) Bien dich va chay mo phong tools/sim_pc.c de kiem tra lai.

Chi dung thu vien chuan cua Python (khong can numpy/matplotlib).
"""
import argparse, datetime, heapq, json, math, os, shutil, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(HERE)
FW = os.path.join(os.path.dirname(SRC), "firmware", "xe_dua")   # project CubeIDE dang build

# ---------------- Thong so xe / an toan (khop robot_config.h) ----------------
HALF_W = 0.0415
R_ROT = math.hypot(0.060, 0.0415)          # ban kinh quet khi xoay tai cho ~73 mm
DRIVE_CLEAR = 0.067                        # tam xe cach vat khi di thang: nua than 4.15 + 2.5 cm (khoi that to/lech)
ROT_CLEAR = 0.091                          # tam xe cach vat khi xoay tai cho
TAPE_DRIVE = 0.045                         # tam xe cach mep bang dinh: IR goc va banh van trong san
TAPE_ROT = 0.060
GRID_SAFETY = 0.004                        # bu sai so luoi 1 cm
RES = 0.01
X0, X1, Y0, Y1 = 0.0, 1.80, -0.12, 1.20
NX, NY = int(round((X1 - X0) / RES)), int(round((Y1 - Y0) / RES))
U_ZONE = (0.60, -1.0, 1.20, 0.60)
GOAL_Y = -0.06                             # tam truc qua y <= -6 cm: ca xe da qua vach dich
FAR_CUT, RAY_MAX = 1.20, 1.50
SEP_MIN, SEP_ROBUST, SEP_RANGE = 0.08, 0.05, 0.80
MAX_BRANCH_LEN, MAX_ROUTE = 10, 40
MAX_CORRIDOR_LEN = 8
CORRIDOR_NAMES = ["G", "B", "R", "Y", "X"]                  # thu tu uu tien, khop firmware (NUM_CORRIDORS trong map_data.h)

# ---------------- Hinh hoc ----------------
def box_of(c, s=0.10):
    return (c[0] - s / 2, c[1] - s / 2, c[0] + s / 2, c[1] + s / 2)

# Ten vat theo ban do thi dau, dung thu tu static_centers trong field.json
T_NAMES = ["T8", "T13", "T11", "T7", "T14", "T6", "T9", "T10", "T12", "T5",
           "T4", "T15", "T3", "T2", "T17", "T1", "T16"]

def static_boxes(cfg):
    """Khoi tinh: mac dinh 10x10 cm quanh static_centers. Neu field.json co static_boxes_cm
    {"T5": [x_min, y_min, x_max, y_max]} (cm, do tren san that) thi dung so do do."""
    boxes = [box_of(c) for c in cfg["static_centers"]]
    over = {k: v for k, v in cfg.get("static_boxes_cm", {}).items() if not k.startswith("_")}
    for i, n in enumerate(T_NAMES[:len(boxes)]):
        if n in over:
            b = [float(v) / 100.0 for v in over[n]]
            if b[2] <= b[0] or b[3] <= b[1]: sys.exit("LOI: static_boxes_cm %s phai la [x_min, y_min, x_max, y_max]" % n)
            boxes[i] = (b[0], b[1], b[2], b[3])
    unknown = set(over) - set(T_NAMES)
    if unknown: sys.exit("LOI: static_boxes_cm co ten la: %s" % ", ".join(sorted(unknown)))
    return boxes

def d_point_box(x, y, b):
    dx = max(b[0] - x, 0.0, x - b[2]); dy = max(b[1] - y, 0.0, y - b[3])
    return math.hypot(dx, dy)

def d_tape(x, y):
    return min(x - X0, X1 - x, 1.20 - y, d_point_box(x, y, U_ZONE))

def ray_box(ox, oy, dx, dy, b):
    tmin, tmax = 0.0, RAY_MAX
    for o, d, lo, hi in ((ox, dx, b[0], b[2]), (oy, dy, b[1], b[3])):
        if abs(d) < 1e-9:
            if o < lo or o > hi: return RAY_MAX
        else:
            t1, t2 = sorted(((lo - o) / d, (hi - o) / d)); tmin = max(tmin, t1); tmax = min(tmax, t2)
            if tmin > tmax: return RAY_MAX
    return tmin if tmin > 0 else RAY_MAX

def raycast(x, y, th, mount, boxes):
    lx, ly, al = mount
    ox = x + lx * math.cos(th) - ly * math.sin(th); oy = y + lx * math.sin(th) + ly * math.cos(th)
    a = th + al; dx, dy = math.cos(a), math.sin(a)
    d = min([RAY_MAX] + [ray_box(ox, oy, dx, dy, b) for b in boxes])
    return RAY_MAX if d > FAR_CUT else d

# ---------------- Luoi ----------------
def cell(x, y):
    ix, iy = int((x - X0) / RES), int((y - Y0) / RES)
    if 0 <= ix < NX and 0 <= iy < NY: return iy * NX + ix
    return -1

def cxy(c):
    return X0 + (c % NX + 0.5) * RES, Y0 + (c // NX + 0.5) * RES

class Field:
    def __init__(self, static, rnd):
        self.static, self.rnd = static, rnd
        self.dt = [0.0] * (NX * NY); self.ds = [0.0] * (NX * NY); self.dr = [[0.0] * (NX * NY) for _ in rnd]
        for c in range(NX * NY):
            x, y = cxy(c)
            self.dt[c] = d_tape(x, y)
            self.ds[c] = min(d_point_box(x, y, b) for b in static)
            for k, b in enumerate(rnd): self.dr[k][c] = d_point_box(x, y, b)

    def dobs(self, c, ks):
        d = self.ds[c]
        for k in ks: d = min(d, self.dr[k][c])
        return d

    def free(self, c, ks, rot):
        to = (ROT_CLEAR if rot else DRIVE_CLEAR) + GRID_SAFETY
        tt = (TAPE_ROT if rot else TAPE_DRIVE) + GRID_SAFETY
        return self.dobs(c, ks) >= to and self.dt[c] >= tt

    def step_cost(self, c, ks, L):
        do, dt = self.dobs(c, ks) * 1000, self.dt[c] * 1000
        pen = (max(0.0, 110 - do) / 2 + max(0.0, 70 - dt) / 2) * (L / 0.02)
        return L * 1000 + pen

NB = [(1, 0, RES), (-1, 0, RES), (0, 1, RES), (0, -1, RES),
      (1, 1, RES * 1.4142), (1, -1, RES * 1.4142), (-1, 1, RES * 1.4142), (-1, -1, RES * 1.4142)]

def dijkstra(F, sources, ks, rot, exempt=(), goal=None):
    INF = float('inf'); dist = [INF] * (NX * NY); par = [-1] * (NX * NY); pq = []
    for s in sources: dist[s] = 0.0; heapq.heappush(pq, (0.0, s))
    ex = set(exempt)
    while pq:
        d, c = heapq.heappop(pq)
        if d > dist[c]: continue
        if goal is not None and goal(c): return dist, par, c
        ix, iy = c % NX, c // NX
        for dx, dy, L in NB:
            jx, jy = ix + dx, iy + dy
            if not (0 <= jx < NX and 0 <= jy < NY): continue
            n = jy * NX + jx
            if n not in ex and not F.free(n, ks, rot): continue
            nd = d + F.step_cost(n, ks, L)
            if nd < dist[n]: dist[n] = nd; par[n] = c; heapq.heappush(pq, (nd, n))
    return dist, par, None

def goal_cell(c):
    x, y = cxy(c)
    return y <= GOAL_Y and 1.20 < x < 1.80

def seg_free(F, a, b, ks, exempt_pt=None):
    L = math.hypot(b[0] - a[0], b[1] - a[1]); n = max(1, int(L / 0.005))
    for i in range(n + 1):
        t = i / n; x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
        if exempt_pt and math.hypot(x - exempt_pt[0], y - exempt_pt[1]) < 0.02: continue
        c = cell(x, y)
        if c < 0 or not F.free(c, ks, False): return False
    return True

def prune(F, pts, ks, last_needs_rot):
    """Rut gon duong luoi: nhay toi diem xa nhat nhin thay duoc; diem dung giua phai du rong de xoay."""
    out = [pts[0]]; i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1:
            c = cell(*pts[j])
            rot_ok = (j == len(pts) - 1 and not last_needs_rot) or F.free(c, ks, True)
            if rot_ok and seg_free(F, pts[i], pts[j], ks, exempt_pt=pts[0]): break
            j -= 1
        out.append(pts[j]); i = j
    return out

def plan(F, start, goal_fn, ks, last_needs_rot):
    s = cell(*start)
    for rot in (True, False):          # bac A: xoay duoc moi noi; bac B: chi du di qua
        dist, par, g = dijkstra(F, [s], ks, rot, exempt=[s], goal=goal_fn)
        if g is None: continue
        path = []; c = g
        while c != -1: path.append(cxy(c)); c = par[c]
        path.reverse(); path[0] = start
        return prune(F, path, ks, last_needs_rot), rot
    return None, None

# ---------------- Chon Q va goc quet ----------------
def scan_table(Q, mounts, static, rnd, pert=(0, 0, 0)):
    x, y, dth = Q[0] + pert[0], Q[1] + pert[1], pert[2]
    tab = {}
    for hd in range(-180, 180, 5):
        th = math.radians(hd) + dth
        tab[hd] = [[raycast(x, y, th, m, static + [rnd[k]]) for k in range(len(rnd))] for m in mounts]
    return tab

def pairs_covered(vals_by_sensor, thr):
    cov = set()
    for vals in vals_by_sensor:
        for j in range(len(vals)):
            for k in range(j + 1, len(vals)):
                if abs(vals[j] - vals[k]) >= thr and min(vals[j], vals[k]) <= SEP_RANGE: cov.add((j, k))
    return cov

def choose_scans(Q, arrive_deg, mounts, static, rnd):
    allp = {(j, k) for j in range(4) for k in range(j + 1, 4)}
    base = scan_table(Q, mounts, static, rnd)
    perts = [(dx, dy, math.radians(dt)) for dx, dy, dt in
             ((0.015, 0, 0), (-0.015, 0, 0), (0, 0.015, 0), (0, -0.015, 0), (0, 0, 2), (0, 0, -2))]
    pt = [scan_table(Q, mounts, static, rnd, p) for p in perts]
    robust = {}
    for hd in base:
        cov = pairs_covered(base[hd], SEP_MIN)
        for t in pt: cov &= pairs_covered(t[hd], SEP_ROBUST)
        robust[hd] = cov
    chosen, left = [], set(allp)
    while left and len(chosen) < 3:
        def score(hd):
            turn = abs((hd - arrive_deg + 180) % 360 - 180)
            return (len(robust[hd] & left), -turn)
        best = max(robust, key=score)
        if not robust[best] & left: break
        chosen.append(best); left -= robust[best]
    return chosen, left

def order_scans(chosen, arrive_deg):
    out, cur, rest = [], arrive_deg, list(chosen)
    while rest:
        nxt = min(rest, key=lambda h: abs((h - cur + 180) % 360 - 180)); out.append(nxt); rest.remove(nxt); cur = nxt
    return out

# ---------------- Xuat file ----------------
def fmt_pt(p): return "{%.3ff, %.3ff}" % (p[0], p[1])

def write_map_data(path, cfg, static, rnd, start, common, branches, scans, note, corridors):
    sl = """#define C30 0.8660254f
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
};"""
    L = []
    L.append("/**\n * @file    map_data.c\n * @brief   FILE DO tools/plan_routes.py SINH RA - %s\n *          %s\n *          Sua so lieu trong tools/field.json roi chay lai script, KHONG sua tay file nay.\n */" %
             (datetime.datetime.now().strftime("%Y-%m-%d %H:%M"), note))
    L.append('#include "map_data.h"\n#include "robot_config.h"\n')
    L.append("const Box2D_t MAP_STATIC_OBS[] = {")
    for i, b in enumerate(static): L.append("    {%.3ff, %.3ff, %.3ff, %.3ff},   /* %2d */" % (b[0], b[1], b[2], b[3], i + 1))
    L.append("};\nconst uint8_t MAP_NUM_STATIC = (uint8_t)(sizeof(MAP_STATIC_OBS) / sizeof(MAP_STATIC_OBS[0]));\n")
    L.append("const Box2D_t MAP_RANDOM_OBS[NUM_RANDOM_POS] = {")
    for k, b in enumerate(rnd): L.append("    {%.3ff, %.3ff, %.3ff, %.3ff},   /* R%d */" % (b[0], b[1], b[2], b[3], k))
    L.append("};\n")
    L.append("const Pose2D_t START_POSE = { %.3ff, %.3ff, %.5ff };\n" % (start[0], start[1], start[2]))
    L.append("/* Tuyen chung: ne 17 vat tinh + CA 4 vi tri ngau nhien. Diem cuoi = Q. */")
    L.append("const Point2D_t ROUTE_COMMON[] = {\n    " + ",\n    ".join(fmt_pt(p) for p in common) + "\n};")
    L.append("const uint8_t ROUTE_COMMON_LEN = (uint8_t)(sizeof(ROUTE_COMMON) / sizeof(ROUTE_COMMON[0]));\n")
    L.append("/* Nhanh k: tu Q ve dich, ne 17 vat tinh + vat o R_k. */")
    L.append("const Point2D_t ROUTE_BRANCH[NUM_RANDOM_POS][MAX_BRANCH_LEN] = {")
    for k, br in enumerate(branches): L.append("    {" + ", ".join(fmt_pt(p) for p in br) + "},   /* R%d */" % k)
    L.append("};")
    L.append("const uint8_t ROUTE_BRANCH_LEN[NUM_RANDOM_POS] = {%s};\n" % ", ".join(str(len(b)) for b in branches))
    L.append("/* 4 tuyen co dinh (G, B, R, Y): tu diem truoc Q ve dich. Xe chon tuyen ngan nhat con thoang khi lap lai duong. */")
    L.append("const Point2D_t CORRIDOR[NUM_CORRIDORS][MAX_CORRIDOR_LEN] = {")
    for k, c in enumerate(corridors): L.append("    {" + ", ".join(fmt_pt(p) for p in c) + "},   /* %s */" % CORRIDOR_NAMES[k])
    L.append("};")
    L.append("const uint8_t CORRIDOR_LEN[NUM_CORRIDORS] = {%s};\n" % ", ".join(str(len(c)) for c in corridors))
    L.append("const float Q_SCAN_HEADINGS[] = { %s };" % ", ".join("DEG2RAD(%.1ff)" % h for h in scans))
    L.append("const uint8_t Q_NUM_SCANS = (uint8_t)(sizeof(Q_SCAN_HEADINGS) / sizeof(Q_SCAN_HEADINGS[0]));\n")
    L.append(sl + "\nconst uint8_t NUM_SECTION_LINES = (uint8_t)(sizeof(SECTION_LINES) / sizeof(SECTION_LINES[0]));\n")
    L.append("const TofMount_t TOF_MOUNT[NUM_TOF] = {")
    for m in cfg["tof_mount"]: L.append("    {%.4ff, %.4ff, DEG2RAD(%.1ff)}," % (m["lx"], m["ly"], m["alpha_deg"]))
    L.append("};\n")
    with open(path, "w", encoding="utf-8", newline="\n") as f: f.write("\n".join(L))

def write_svg(path, static, rnd, common, branches, Q, scans, mounts, corridors=()):
    S = 450; W, H = int(1.8 * S) + 40, int(1.32 * S) + 40
    X = lambda x: 20 + x * S; Y = lambda y: 20 + (1.2 - y) * S
    o = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="sans-serif" font-size="11">' % (W, H),
         '<rect width="100%" height="100%" fill="#f4f4f0"/>',
         '<rect x="%f" y="%f" width="%f" height="%f" fill="#e6e6e0" stroke="#111" stroke-width="3"/>' % (X(0), Y(1.2), 1.8 * S, 1.2 * S),
         '<rect x="%f" y="%f" width="%f" height="%f" fill="#f3d6d0" stroke="#111" stroke-width="3"/>' % (X(0.6), Y(0.6), 0.6 * S, 0.6 * S)]
    for b in static:
        o.append('<rect x="%f" y="%f" width="%f" height="%f" fill="#999" stroke="#333"/>' % (X(b[0]), Y(b[3]), (b[2] - b[0]) * S, (b[3] - b[1]) * S))
    cols = ["#d62728", "#2ca02c", "#9467bd", "#ff7f0e"]
    for k, b in enumerate(rnd):
        o.append('<rect x="%f" y="%f" width="%f" height="%f" fill="none" stroke="%s" stroke-dasharray="4 3" stroke-width="2"/>' % (X(b[0]), Y(b[3]), (b[2] - b[0]) * S, (b[3] - b[1]) * S, cols[k]))
        o.append('<text x="%f" y="%f" fill="%s">R%d</text>' % (X(b[0]), Y(b[3]) - 3, cols[k], k))
    for k, br in enumerate(branches):
        o.append('<polyline fill="none" stroke="%s" stroke-width="2" points="%s"/>' % (cols[k], " ".join("%f,%f" % (X(p[0]), Y(p[1])) for p in br)))
    ccols = ["#22aa22", "#1f5fd6", "#d62728", "#e0b000", "#16a37a"]
    for k, c in enumerate(corridors):
        o.append('<polyline fill="none" stroke="%s" stroke-width="4" stroke-opacity="0.6" points="%s"/>' % (ccols[k], " ".join("%f,%f" % (X(p[0]), Y(p[1])) for p in c)))
    o.append('<polyline fill="none" stroke="#1f77b4" stroke-width="3" points="%s"/>' % " ".join("%f,%f" % (X(p[0]), Y(p[1])) for p in common))
    for p in common: o.append('<circle cx="%f" cy="%f" r="3" fill="#1f77b4"/>' % (X(p[0]), Y(p[1])))
    for h in scans:
        th = math.radians(h)
        for m in mounts:
            lx, ly, al = m
            ox = Q[0] + lx * math.cos(th) - ly * math.sin(th); oy = Q[1] + lx * math.sin(th) + ly * math.cos(th)
            o.append('<line x1="%f" y1="%f" x2="%f" y2="%f" stroke="#555" stroke-width="0.6" stroke-dasharray="2 2"/>' %
                     (X(ox), Y(oy), X(ox + 0.4 * math.cos(th + al)), Y(oy + 0.4 * math.sin(th + al))))
    o.append('<circle cx="%f" cy="%f" r="6" fill="#000"/><text x="%f" y="%f">Q</text>' % (X(Q[0]), Y(Q[1]), X(Q[0]) + 8, Y(Q[1]) - 8))
    o.append('<text x="20" y="%d">Xanh dam = tuyen chung; mau = nhanh R0..R3 (khung net dut cung mau); net dut xam = tia ToF khi quet tai Q</text>' % (H - 6))
    o.append('</svg>')
    with open(path, "w", encoding="utf-8") as f: f.write("\n".join(o))

# ---------------- Bao cao khoang ho ----------------
def clearance_report(name, pts, boxes):
    worst_d, worst_r = 9, 9
    for a, b in zip(pts, pts[1:]):
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.005))
        for i in range(n + 1):
            t = i / n; x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
            worst_d = min(worst_d, min(d_point_box(x, y, bb) for bb in boxes) - HALF_W)
    for p in pts[1:-1]:
        worst_r = min(worst_r, min(d_point_box(p[0], p[1], bb) for bb in boxes) - R_ROT)
    rot = ("%5.1f cm" % (worst_r * 100)) if len(pts) > 2 else "  (khong xoay giua duong)"
    print("  %-8s %2d diem | ho than xe khi di: %5.1f cm | khi xoay: %s" % (name, len(pts), worst_d * 100, rot))

# ---------------- 4 tuyen co dinh ----------------
def seg_samples(pts, step=0.005):
    for a, b in zip(pts, pts[1:]):
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
        for i in range(n + 1):
            t = i / n; yield (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)

def load_corridors(cfg, S):
    cc = cfg.get("corridors_cm")
    if not cc: sys.exit("LOI: field.json thieu corridors_cm (tuyen %s)" % ", ".join(CORRIDOR_NAMES))
    out = []
    for n in CORRIDOR_NAMES:
        if n not in cc: sys.exit("LOI: corridors_cm thieu tuyen %s" % n)
        pts = [S] + [(round(v[0] / 100.0, 3), round(v[1] / 100.0, 3)) for v in cc[n]]
        if len(pts) > MAX_CORRIDOR_LEN: sys.exit("LOI: tuyen %s qua %d diem" % (n, MAX_CORRIDOR_LEN))
        if pts[-1][1] > GOAL_Y: sys.exit("LOI: tuyen %s phai ket thuc qua vach dich (y <= %.3f)" % (n, GOAL_Y))
        out.append(pts)
    return out

def corridor_report(corridors, static):
    """Kiem tra khoang ho voi khoi tinh / bang dinh, roi thu dat 1 vat 10x10 cm o moi cho trong o 4/5:
    moi cho phai con it nhat 1 tuyen thoang (tam xe cach vat >= OA_DRIVE_CLEAR 6.2 cm)."""
    bad = False
    for k, c in enumerate(corridors):
        body = [p for p in seg_samples(c)]
        d_obs = min(min(d_point_box(x, y, b) for b in static) for x, y in body)
        d_tp = min(d_tape(x, y) for x, y in body if y > 0.0)
        d_rot = min((min(d_point_box(p[0], p[1], b) for b in static) for p in c[1:-1]), default=9)
        d_rtp = min((d_tape(p[0], p[1]) for p in c[1:-1]), default=9)
        ok = d_obs >= DRIVE_CLEAR and d_tp >= TAPE_DRIVE and d_rot >= ROT_CLEAR and d_rtp >= TAPE_ROT
        bad |= not ok
        print("  tuyen %s %d diem | tam xe cach khoi %4.1f cm (can %.1f), cach bang dinh %4.1f cm (can %.1f) | diem re: cach khoi %4.1f (can %.1f), bang dinh %4.1f (can %.1f) %s" %
              (CORRIDOR_NAMES[k], len(c), d_obs * 100, DRIVE_CLEAR * 100, d_tp * 100, TAPE_DRIVE * 100,
               d_rot * 100, ROT_CLEAR * 100, d_rtp * 100, TAPE_ROT * 100, "" if ok else "  <-- CHUA DU"))
    need = 0.062
    samples = [list(seg_samples(c, 0.01)) for c in corridors]
    total = 0; none = []; cnt = [0] * len(corridors)
    for xi in range(120, 181):
        for yi in range(0, 121):
            x, y = xi / 100.0, yi / 100.0
            if x < 1.25 or x > 1.75 or y < 0.05 or y > 1.15: continue
            ob = (x - 0.05, y - 0.05, x + 0.05, y + 0.05)
            if any(not (ob[2] <= b[0] or ob[0] >= b[2] or ob[3] <= b[1] or ob[1] >= b[3]) for b in static): continue
            total += 1; free = False
            for k, sm in enumerate(samples):
                if min(d_point_box(px, py, ob) for px, py in sm) >= need: cnt[k] += 1; free = True
            if not free: none.append((x, y))
    print("  Dat 1 vat 10x10 cm o %d cho trong o 4/5: %s" % (total, ", ".join("%s thoang %.0f%%" % (CORRIDOR_NAMES[k], cnt[k] * 100.0 / total) for k in range(len(cnt)))))
    if none:
        print("  CANH BAO: %d cho dat vat (%.1f%%) khong con tuyen nao thoang, vd %s -> xe se dung A*" %
              (len(none), len(none) * 100.0 / total, " ".join("(%.0f,%.0f)" % (p[0] * 100, p[1] * 100) for p in none[:6])))
    else:
        print("  Moi cho dat vat deu con it nhat 1 tuyen thoang.")
    return not bad

# ---------------- Main ----------------
def main():
    ap = argparse.ArgumentParser(description="Tu lap tuyen duong tu so do san that")
    ap.add_argument("--json", default=os.path.join(HERE, "field.json"))
    ap.add_argument("--R", help='4 tam vat ngau nhien: "x0,y0 x1,y1 x2,y2 x3,y3" (met)')
    ap.add_argument("--out", default=os.path.join(FW, "Src", "map_data.c"))
    ap.add_argument("--svg", default=os.path.join(HERE, "plan_result.svg"))
    ap.add_argument("--sim", action="store_true", help="bien dich va chay mo phong sau khi xuat (can gcc)")
    ap.add_argument("--dry", action="store_true", help="chi tinh, khong ghi map_data.c")
    a = ap.parse_args()

    cfg = json.load(open(a.json, encoding="utf-8"))
    if a.R:
        cs = [tuple(float(v) for v in t.split(",")) for t in a.R.split()]
        if len(cs) != 4: sys.exit("LOI: --R phai co dung 4 cap x,y")
        cfg["random_centers"] = [list(c) for c in cs]
    static = static_boxes(cfg)
    rnd = [box_of(c) for c in cfg["random_centers"]]
    st = cfg["start"]; start = (st["x"], st["y"], math.radians(st["theta_deg"]))
    mounts = [(m["lx"], m["ly"], math.radians(m["alpha_deg"])) for m in cfg["tof_mount"]]
    print("Vat ngau nhien (tam):", " ".join("R%d=(%.2f,%.2f)" % (k, c[0], c[1]) for k, c in enumerate(cfg["random_centers"])))

    print("[1/5] Tinh ban do khoang cach (luoi 1 cm)...")
    F = Field(static, rnd)
    ALL = list(range(4))
    s_cell = cell(start[0], start[1])

    print("[2/5] Tim duong ngan nhat tu xuat phat (ne ca 4 vi tri) va tu dich (tung R_k)...")
    d_start, _, _ = dijkstra(F, [s_cell], ALL, False, exempt=[s_cell])
    goals = [c for c in range(NX * NY) if goal_cell(c)]
    d_fin = [dijkstra(F, [g for g in goals if F.free(g, [k], False)], [k], False)[0] for k in ALL]

    print("[3/5] Chon diem Q + goc quet...")
    cands = []
    for c in range(0, NX * NY):
        x, y = cxy(c)
        if not (0.85 <= x <= 1.62 and 0.45 <= y <= 1.15): continue
        if (int(round(x * 100)) % 2) or (int(round(y * 100)) % 2): continue
        if not F.free(c, ALL, True) or d_start[c] == float('inf'): continue
        if any(d_fin[k][c] == float('inf') for k in ALL): continue
        cands.append((d_start[c] + sum(d_fin[k][c] for k in ALL) / 4, c))
    cands.sort()
    if not cands: sys.exit("LOI: khong co diem Q nao vua ne duoc ca 4 vi tri vua toi duoc dich. Kiem tra lai so do.")

    best = None
    for cost, c in cands[:150]:
        Q = cxy(c)
        common, _ = plan(F, (start[0], start[1]), lambda n, c=c: n == c, ALL, True)
        if not common: continue
        common[-1] = Q
        ax, ay = common[-2]; arrive = math.degrees(math.atan2(Q[1] - ay, Q[0] - ax))
        scans, left = choose_scans(Q, arrive, mounts, static, rnd)
        if left: continue
        best = (Q, common, order_scans(scans, arrive)); break
    if best is None:
        sys.exit("LOI: khong tim duoc Q nao quet phan biet du 4 vi tri. Thu kiem tra TOF_MOUNT / toa do R.\n"
                 "    Xe van chay duoc nho LOP 2 (phat hien vat la), nhung nen bao lai de chinh.")
    Q, common, scans = best
    print("      Q = (%.2f, %.2f), goc quet = %s" % (Q[0], Q[1], ", ".join("%d" % h for h in scans)))

    print("[4/5] Lap 4 nhanh Q -> dich...")
    branches = []
    for k in ALL:
        br, rot = plan(F, Q, goal_cell, [k], False)
        if not br: sys.exit("LOI: khong lap duoc nhanh R%d" % k)
        branches.append(br)
        if not rot: print("      CANH BAO: nhanh R%d chi du rong de DI QUA, co diem khong du rong de xoay an toan" % k)

    common = [(round(x, 3), round(y, 3)) for x, y in common]
    branches = [[(round(x, 3), round(y, 3)) for x, y in b] for b in branches]
    for k, b in enumerate(branches):
        b[0] = common[-1]
        if len(b) > MAX_BRANCH_LEN: sys.exit("LOI: nhanh R%d qua %d diem" % (k, MAX_BRANCH_LEN))
        if len(common) + len(b) > MAX_ROUTE: sys.exit("LOI: tuyen qua dai")

    print("      Kiem tra khoang ho (than xe rong 83 mm, ban kinh xoay 73 mm):")
    clearance_report("chung", common, static + rnd)
    for k, b in enumerate(branches): clearance_report("nhanh%d" % k, b, static + [rnd[k]])
    for k, b in enumerate(branches):
        hits = [j for j in ALL if j != k and not all(
            min(d_point_box(b[i][0] + (b[i + 1][0] - b[i][0]) * t / 20, b[i][1] + (b[i + 1][1] - b[i][1]) * t / 20, rnd[j]) for t in range(21)) > HALF_W
            for i in range(len(b) - 1))]
        if hits: print("      (thong tin) nhanh%d se dam vao R%s neu chon SAI -> lop 2 tren xe se phat hien va lap lai duong" % (k, ",".join(map(str, hits))))

    print("      %d tuyen co dinh (bat dau" % len(CORRIDOR_NAMES) + " o diem truoc Q = (%.3f, %.3f)):" % common[-2])
    corridors = load_corridors(cfg, common[-2])
    if not corridor_report(corridors, static):
        print("      CANH BAO: co tuyen co dinh chua du khoang ho, sua corridors_cm trong field.json")

    print("[5/5] Xuat file...")
    write_svg(a.svg, static, rnd, common, branches, Q, scans, mounts, corridors)
    print("      Hinh ve: %s" % a.svg)
    if a.dry:
        print("      --dry: KHONG ghi map_data.c"); return
    if os.path.exists(a.out): shutil.copyfile(a.out, a.out + ".bak")
    write_map_data(a.out, cfg, static, rnd, start, common, branches, scans,
                   "R = " + " ".join("(%.2f,%.2f)" % tuple(c) for c in cfg["random_centers"]), corridors)
    print("      Da ghi: %s (ban cu: map_data.c.bak)" % a.out)

    if a.sim:
        exe = os.path.join(tempfile.gettempdir(), "xe_dua_sim.exe" if os.name == "nt" else "xe_dua_sim")
        cmd = ["gcc", "-O2", "-I" + os.path.join(FW, "Inc"), os.path.join(HERE, "sim_pc.c"),
               os.path.join(FW, "Src", "robot_core.c"), os.path.join(FW, "Src", "obstacle_avoid.c"),
               a.out, "-lm", "-o", exe]
        print("Mo phong:", " ".join(os.path.basename(x) for x in cmd[:1]), "...")
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0: print(r.stderr); sys.exit("LOI bien dich mo phong")
        r = subprocess.run([exe], capture_output=True, text=True)
        print(r.stdout)
    print("XONG. Build + nap lai firmware trong STM32CubeIDE.")

if __name__ == "__main__":
    main()
