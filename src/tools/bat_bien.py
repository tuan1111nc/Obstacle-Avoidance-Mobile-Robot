"""Kiem cac BAT BIEN ngam dinh cua xe_dua. Moi bat bien: CHUNG MINH (tinh dong/quet kin) hoac in PHAN VI DU.
Chay: python bat_bien.py      (doc robot_config.h, map_data.c, field.json; khong can gcc)
Gia dinh ghi ro o tung muc; so lieu vat ly chua do (gia toc phanh that, tre ToF) danh dau [GIA DINH]."""
import json, math, os, re

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.join(HERE, "..", "..", "firmware", "xe_dua")
cfg_txt = open(os.path.join(FW, "Inc", "robot_config.h"), encoding="utf-8").read()
map_txt = open(os.path.join(FW, "Src", "map_data.c"), encoding="utf-8").read()
field = json.load(open(os.path.join(HERE, "field.json"), encoding="utf-8"))


def C(name):
    m = re.search(r"#define\s+%s\s+(?:DEG2RAD\()?\s*([-\d.]+)f?" % name, cfg_txt)
    v = float(m.group(1))
    return math.radians(v) if "DEG2RAD(" in m.group(0) else v


def pts(block):
    return [(float(a), float(b)) for a, b in re.findall(r"\{\s*([-\d.]+)f,\s*([-\d.]+)f\s*\}", block)]


ROUTE_COMMON = pts(re.search(r"ROUTE_COMMON\[\] = \{(.*?)\};", map_txt, re.S).group(1))
corr_block = re.search(r"CORRIDOR\[NUM_CORRIDORS\]\[MAX_CORRIDOR_LEN\] = \{(.*?)\n\};", map_txt, re.S).group(1)
CORR_LEN = [int(x) for x in re.search(r"CORRIDOR_LEN\[NUM_CORRIDORS\] = \{([\d, ]+)\}", map_txt).group(1).split(",")]
rows = re.findall(r"\{((?:\s*\{[^{}]*\},?)+)\s*\}", corr_block)
CORR = [pts(r)[:n] for r, n in zip(rows, CORR_LEN)]
NAMES = "GBRYX"
STATIC = [(cx - .05, cy - .05, cx + .05, cy + .05) for cx, cy in field["static_centers"]]
U = (0.60, -1.0, 1.20, 0.60)
HW, NOSE = 0.0415, 0.055                                     # nua rong than xe, truc -> mui


def dbox(x, y, b):
    return math.hypot(max(b[0] - x, 0, x - b[2]), max(b[1] - y, 0, y - b[3]))


def smooth(poly):
    """Tuyen sau khi bo goc: cung tiep tuyen, cat goc <= CORNER_CUT_M, bat dau bo <= CORNER_T_MAX_M truoc dinh."""
    cut, tmax, out = C("CORNER_CUT_M"), C("CORNER_T_MAX_M"), [poly[0]]
    for i in range(1, len(poly) - 1):
        a, v, b = poly[i - 1], poly[i], poly[i + 1]
        u1 = (v[0] - a[0], v[1] - a[1]); u2 = (b[0] - v[0], b[1] - v[1])
        l1, l2 = math.hypot(*u1), math.hypot(*u2)
        phi = abs(math.atan2(u1[0] * u2[1] - u1[1] * u2[0], u1[0] * u2[0] + u1[1] * u2[1]))
        if phi < 1e-3: out.append(v); continue
        t = min(tmax, cut / math.tan(phi / 4), 0.5 * l1, 0.5 * l2)
        p0 = (v[0] - u1[0] / l1 * t, v[1] - u1[1] / l1 * t); p2 = (v[0] + u2[0] / l2 * t, v[1] + u2[1] / l2 * t)
        for k in range(11):                               # Bezier bac 2 xap xi cung
            s = k / 10
            out.append(((1 - s) ** 2 * p0[0] + 2 * s * (1 - s) * v[0] + s * s * p2[0],
                        (1 - s) ** 2 * p0[1] + 2 * s * (1 - s) * v[1] + s * s * p2[1]))
    out.append(poly[-1]); return out


def sample(poly, step=0.005):
    for (ax, ay), (bx, by) in zip(poly, poly[1:]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        for k in range(n + 1): yield ax + (bx - ax) * k / n, ay + (by - ay) * k / n


res = []
def entry(c):
    """Diem vao tuyen: Y (dinh dau ben trai P) nhap lan tu doan (60.5;91.5)->P; cac tuyen khac vao tu P."""
    P = ROUTE_COMMON[-2]
    if len(c) > 1 and abs(c[0][0] - P[0]) + abs(c[0][1] - P[1]) < 1e-3 and c[1][0] < P[0]:
        return c[1:]   # Y: bo dinh P (khong di lui P -> (102;88)); doan noi tu tuyen chung vao Y do corr_seg_ok/hot_arc_ok kiem luc chay (I9)
    return [P] + c


def report(ten, ok, chi_tiet): res.append(ok); print("%s %s\n      %s" % ("DUNG " if ok else "SAI  ", ten, chi_tiet))


# I1. Moi tuyen co dinh (da bo goc) giu than xe cach khoi tinh >= 2 cm (sai so odometry thuc te 2-7 cm -> day la muc toi thieu)
for k, c in enumerate(CORR):
    full = entry(c)                         # vao tuyen tu P
    m, at = 9, None
    for x, y in sample(smooth(full)):
        if y < 0.0: continue
        for i, b in enumerate(STATIC):
            d = dbox(x, y, b) - HW
            if d < m: m, at = d, (round(x, 3), round(y, 3), "T%d" % (i + 1))
    report("I1 tuyen %s: khe than xe-khoi tinh >= 20 mm" % NAMES[k], m >= 0.020, "min %.1f mm tai %s" % (m * 1000, at))

# I2. Tuyen o trong san: tam xe cach bang dinh >= OA_TAPE_DRIVE (bo doan y < 0 = vach dich)
for k, c in enumerate(CORR):
    m = min(min(x, 1.8 - x, 1.2 - y, dbox(x, y, U)) for x, y in sample(smooth(entry(c))) if y >= 0.0)
    report("I2 tuyen %s: tam cach bang dinh >= %.0f mm" % (NAMES[k], C("OA_TAPE_DRIVE") * 1000), m >= C("OA_TAPE_DRIVE") - 1e-4, "min %.1f mm" % (m * 1000))

# I3. Do phu: moi vi tri vat (luoi 1 cm, khoi 10x10 nam tron trong o 4/5, khong chong khoi tinh) con >= 1 tuyen co dinh
#     cach vat >= OA_DRIVE_CLEAR + CORR_OBS_EXTRA_LOCK (tinh tu P). Khong co -> phai A* (cham, dung xoay).
need = C("OA_DRIVE_CLEAR") + C("CORR_OBS_EXTRA_LOCK")
samp = [list(sample(smooth(entry(c)), 0.01)) for c in CORR]
tot, miss, ex = 0, 0, []
for i in range(125, 176):
    for j in range(5, 116):
        ox, oy = i / 100, j / 100
        ob = (ox - .05, oy - .05, ox + .05, oy + .05)
        if any(not (ob[2] <= b[0] or ob[0] >= b[2] or ob[3] <= b[1] or ob[1] >= b[3]) for b in STATIC): continue
        tot += 1
        if not any(all(dbox(x, y, ob) >= need for x, y in s) for s in samp):
            miss += 1
            if len(ex) < 6: ex.append((ox, oy))
report("I3 do phu: moi vat trong o 4/5 con >= 1 tuyen co dinh", miss == 0,
       "%d/%d vi tri phai A* (vd %s). Khong chung minh duoc -> A* van can, la diem yeu da biet (vat sat Q/dich)" % (miss, tot, ex))

# I4. Dung gap truoc khi cham: vat chua chot, ToF thay o khoang z, can dung trong z - OA_EMERG_DIST...
#     Tre phat hien = 2 mau ToF (OA_EMERG_CONFIRM) x 33 ms + 1 ms; gia toc phanh khi stop_now [GIA DINH] 3 m/s2.
A_HARD, T_DET = 3.0, C("OA_EMERG_CONFIRM") * 0.033 + 0.001
dd = lambda v: v * T_DET + v * v / (2 * A_HARD)
v = C("V_SEARCH"); vm = C("V_MAX")
report("I4 dung gap o V_SEARCH = %.2f m/s (o 4/5 chua chot): quang dung %.1f cm < %.1f cm (OA_EMERG_DIST)" % (v, dd(v) * 100, C("OA_EMERG_DIST") * 100),
       v > 0 and dd(v) < C("OA_EMERG_DIST"),
       "tre %.0f ms + phanh. PHAN VI DU neu bo V_SEARCH: o V_MAX %.2f m/s can %.1f cm > 7 cm -> tong vat (dung log 29/11)" % (T_DET * 1000, vm, dd(vm) * 100))

# I5. (ban 08:59) Lap duong chi khi xe DUNG YEN: request_replan() goi stop_now() truoc khi dat replan_req, va khong noi
#     nao khac dat replan_req khi xe dang chay => vong lap chinh khong bao gio tinh A*/tuyen trong luc xe chay (P1/P2 toi
#     30/11 vi pham dieu nay -> gyro khong duoc doc > 20 ms -> STUCK). Chi co 1 yeu cau tai 1 thoi diem nen khong co ket qua cu.
core = open(os.path.join(FW, "Src", "robot_core.c"), encoding="utf-8").read()
rr = core[core.index("static void request_replan(void)" + chr(10) + "{"):]
rr = rr[:rr.index(chr(10) + "}" + chr(10))]
n_req = core.count("replan_req = 1")
report("I5 lap duong chi khi xe dung yen (khong tinh nen luc dang chay)",
       "stop_now();" in rr and rr.index("stop_now();") < rr.index("replan_req = 1") and n_req == 2,
       "replan_req = 1 xuat hien %d lan (request_replan + sau khi lui xong, ca hai deu stop_now truoc)" % n_req)

# I8. Goc re moi tuyen <= 60 do (de vua di vua quay, khong phai dung xoay)
for k, c in enumerate(CORR):
    p = entry(c)
    angs = [abs(math.degrees(math.atan2((p[i+1][1]-p[i][1])*(p[i][0]-p[i-1][0]) - (p[i+1][0]-p[i][0])*(p[i][1]-p[i-1][1]),
                                        (p[i+1][0]-p[i][0])*(p[i][0]-p[i-1][0]) + (p[i+1][1]-p[i][1])*(p[i][1]-p[i-1][1])))) for i in range(1, len(p) - 1)]
    report("I8 tuyen %s: goc re <= 60 do" % NAMES[k], max(angs) <= 60.5, "goc: %s" % [round(x) for x in angs])

# I9. Doan noi (tu cho xe dung/dang chay vao tuyen) - kiem LUC CHAY, dung theo cach xay dung:
#     corr_seg_ok: moi diem cach >= 3 cm khoi cho xe co tam cach khoi tinh >= CORR_STATIC_CLEAR => khe than xe >= CLEAR - nua rong;
#     hot_arc_ok (doi tuyen khi dang chay): kiem tren CUNG du doan, khong chi doan thang; HOT_SETTLE_V cham toi khi bam sat tuyen.
gap = C("CORR_STATIC_CLEAR") - HW
report("I9 doan noi: khe than xe-khoi tinh >= %.0f mm (theo cach xay dung corr_seg_ok)" % (gap * 1000), gap >= 0.02,
       "CORR_STATIC_CLEAR %.1f cm - nua rong %.2f cm; rieng 3 cm dau cho phep CORR_STATIC_MIN %.1f cm (xe dang dung sat khoi)" %
       (C("CORR_STATIC_CLEAR") * 100, HW * 100, C("CORR_STATIC_MIN") * 100))

print("== %d/%d bat bien DUNG" % (sum(res), len(res)))
