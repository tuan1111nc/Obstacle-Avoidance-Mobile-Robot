"""Bo kiem tra tu dong: moi loi tung sua -> 1 ca mo phong co dieu kien DAT/TRUOT.
Chay:  python kiem_tra.py          (nhanh, ~1 phut)
       python kiem_tra.py --full   (them quet thuoc tinh tren luoi vi tri vat, vai phut)
Can gcc. Dung code firmware that (robot_core.c, obstacle_avoid.c, map_data.c) qua sim_pc.c.
Toc do mac dinh nhu xe that: tuyen chung 0.8, o 4/5 0.71 (khong gui N30)."""
import concurrent.futures as cf, json, os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.join(HERE, "..", "..", "firmware", "xe_dua")
EXE = os.path.join(tempfile.gettempdir(), "xe_dua_kiemtra.exe" if os.name == "nt" else "xe_dua_kiemtra")
BASE = {"SIM_QUIET": "1", "SIM_SPEED_C": "0.8", "SIM_SPEED_N": "0.71", "SIM_SEED": "1"}
PAT = re.compile(r"(OK  |LOI ) stuck=(\d+) ra_bien=\s*([-\d.]+)mm t=\s*([-\d.]+)s.*lapdg=(\d+).*saiso=\s*([\d.]+)mm"
                 r".*ho_vat=\s*([-\d.]+)mm.*ho_bang=\s*([-\d.]+)mm.*ho_vat_la=\s*([-\d.]+)mm.*ho_tinh_nhanh=\s*([-\d.]+)mm"
                 r" dung=\s*([\d.]+)s n_dung=(\d+) tuyen=(-?\d+)")
KEYS = "ok stuck ra_bien t lapdg saiso ho_vat ho_bang ho_vat_la ho_tinh dung n_dung tuyen".split()
G, B, R, Y, X, ASTAR = 0, 1, 2, 3, 4, 5


def build():
    src = [os.path.join(HERE, "sim_pc.c")] + [os.path.join(FW, "Src", f) for f in ("robot_core.c", "obstacle_avoid.c", "map_data.c")]
    extra = os.environ.get("KT_CFLAGS", "").split()        # vd KT_CFLAGS="-DHOT_REPLAN=0" de xem bo kiem tra bat loi
    r = subprocess.run(["gcc", "-O2"] + extra + ["-I" + os.path.join(FW, "Inc")] + src + ["-lm", "-o", EXE], capture_output=True, text=True)
    if r.returncode: sys.exit("LOI bien dich:\n" + r.stderr)


def sim(args, env=None):
    e = dict(os.environ); e.update(BASE); e.update(env or {})
    out = subprocess.run([EXE] + args, capture_output=True, text=True, env=e, timeout=120).stdout
    m = PAT.search(out)
    if not m: return None
    v = [m.group(1).strip() == "OK"] + [float(x) for x in m.groups()[1:]]
    return dict(zip(KEYS, v))


# (ten, nguon goc loi, args, env, dieu kien)
# r["ok"] = ve dich + khong cham khoi tinh/vat; ho_* tinh bang mm tu than xe; dung = giay dung yen sau START
def ve_dich_sach(r): return r["ok"] and r["ra_bien"] <= 0 and r["ho_vat_la"] > 0 and r["stuck"] == 0
CASES = [
    ("khong_vat_di_G", "co ban: khong vat -> G, khong dung, < 9 s",
     ["none"], {}, lambda r: ve_dich_sach(r) and r["tuyen"] == -1 and r["n_dung"] <= 1 and r["t"] <= 9.0),
    ("vat_ao_khong_doi_tuyen", "22/11: ToF4 doc san tao vat ao -> lap duong som, ket khe T2-T5",
     ["none"], {"SIM_PHANTOM": "1", "SIM_TOF4_FLOOR": "0.4"}, lambda r: ve_dich_sach(r) and r["lapdg"] == 0),
    ("khong_A_sao_canh_T9", "30/11 08:47: chot vat canh T9, han 8.5 cm loai ca 5 tuyen -> A*, dung xoay 3 lan",
     ["1.29", "0.68"], {}, lambda r: ve_dich_sach(r) and r["tuyen"] != ASTAR),
    ("vat_gan_P_khong_STUCK", "30/11 22:04: P1/P2 lap duong khi dang chay -> STUCK lap lai o (95;80). Nay: Y, khong STUCK (con dung ~1 s)",
     ["1.29", "0.68"], {}, lambda r: ve_dich_sach(r) and r["tuyen"] == Y and r["dung"] < 1.5),
    ("vat_gan_P_khong_STUCK_2", "nhu tren, vat (127.5;72.5)",
     ["1.275", "0.725"], {}, lambda r: ve_dich_sach(r) and r["tuyen"] == Y and r["dung"] < 1.5),
    ("khe_T5", "29/11: duong noi cat goc T5 (ho 1.4-4 cm tren xe that) -> khe khoi tinh >= 25 mm",
     ["1.275", "0.725"], {}, lambda r: ve_dich_sach(r) and r["ho_tinh"] >= 25.0),
    ("khe_T5_doi_tuyen_khi_chay", "30/11: vua di vua quay vao Y lech 4 cm -> khe T5 16 mm; nay >= 25 mm",
     ["1.29", "0.68"], {}, lambda r: ve_dich_sach(r) and r["ho_tinh"] >= 25.0),
    ("khe_tinh_vat_127_60", "29/11: CORR_STATIC_CLEAR 5.5 cm cho doan noi sat khoi tinh -> cham khoi (vat (127;60))",
     ["1.27", "0.60"], {}, ve_dich_sach),
    ("V_SEARCH_vat_ao_133_9", "29/11: o 4/5 chua chot vat ma chay 0.71 -> tong vat sat dich (vat (133;9), ToF loi)",
     ["1.33", "0.09"], {"SIM_SEED": "2", "SIM_PHANTOM": "1", "SIM_TOF4_FLOOR": "0.4"}, ve_dich_sach),
    ("V_SEARCH_xo_133_12", "29/11: nhu tren, bi xo 2 cm luc 7 s",
     ["1.33", "0.12"], {"SIM_SEED": "2", "SIM_KICK": "7000,2,0"}, ve_dich_sach),
    ("chot_nhanh_N4_xo", "29/11: chot nhanh N=3 chot nham sau khi xo -> tong vat (vat (124;18))",
     ["1.24", "0.18"], {"SIM_SEED": "2", "SIM_KICK": "7000,2,0"}, ve_dich_sach),
    ("chot_nhanh_N4_127_66", "29/11: N=3 -> STUCK/tong voi vat (127;66)",
     ["1.27", "0.66"], {}, ve_dich_sach),
    ("vat_sat_dich_134_6", "29/11: vat sat dich (134;6) o 0.71 m/s -> tong/STUCK",
     ["1.35", "0.06"], {}, ve_dich_sach),
    ("vat_sat_dich_136_8", "29/11: vat (136;8)",
     ["1.36", "0.08"], {}, ve_dich_sach),
    ("vat_giua_G_gan_dich", "29/11: vat (127;11) giua G, chot muon",
     ["1.27", "0.11"], {}, ve_dich_sach),
    ("vat_140_60", "vat giua o 4/5 (140;60)",
     ["1.40", "0.60"], {}, ve_dich_sach),
    ("vat_sat_Q", "28/11: vat sat Q (127.5;62.5) la diem yeu, it nhat khong tong vat",
     ["1.30", "0.58"], {}, lambda r: r["ho_vat_la"] > 0),
    ("xo_xe_7s", "29/11: chot nhanh N=3 chot nham vat ao sau khi xo -> tong vat that",
     ["1.33", "0.68"], {"SIM_KICK": "7000,2,0", "SIM_SEED": "2"}, lambda r: r["ok"] and r["ho_vat_la"] > 0),
    ("nhac_xe", "LIFTED: nhac xe giua duong, dat lai, bam START -> ve dich",
     ["lift"], {}, lambda r: r["ok"] and r["ra_bien"] <= 0),
    ("gyro_hong_dung_an_toan", "27/11: gyro mat -> khong duoc chay mu (khong ve dich nhung khong cham gi)",
     ["none"], {"SIM_GYRO_FAIL": "3000"}, lambda r: not r["ok"] and r["ra_bien"] <= 0 and r["ho_vat"] > 0),
    ("odometry_sai_so", "odometry khong truot: sai so <= 15 mm",
     ["none"], {}, lambda r: r["saiso"] <= 15.0),
    ("ve_dich_qua_vach", "27/11: duoi xe nam tren bang dich -> phai qua vach (xem sai_cuoi), khong ra bien",
     ["none"], {}, lambda r: r["ok"] and r["ra_bien"] <= 0),
]


def prop_grid():
    """Thuoc tinh: moi vi tri vat (luoi 5 cm o 4/5, bo cho chong khoi tinh), seed 1-2: khong tong vat, khong cham khoi."""
    cfg = json.load(open(os.path.join(HERE, "field.json"), encoding="utf-8"))
    st = [(cx - .05, cy - .05, cx + .05, cy + .05) for cx, cy in cfg["static_centers"]]
    ov = lambda x, y: any(not (x + .05 <= b[0] or x - .05 >= b[2] or y + .05 <= b[1] or y - .05 >= b[3]) for b in st)
    pos = [(round(1.25 + .05 * i, 3), round(0.05 + .05 * j, 3)) for i in range(11) for j in range(22)]
    pos = [p for p in pos if not ov(*p)]
    jobs = [(p, s) for p in pos for s in (1, 2)]
    with cf.ThreadPoolExecutor(16) as ex:
        res = list(ex.map(lambda a: (a, sim(["%.3f" % a[0][0], "%.3f" % a[0][1]], {"SIM_SEED": str(a[1])})), jobs))
    bad = [(a, r) for a, r in res if r is None or not (r["ho_vat_la"] > 0 and r["ho_vat"] > 0)]
    nofin = [(a, r) for a, r in res if r is not None and not r["ok"]]
    print("  thuoc tinh luoi: %d luot, cham vat/khoi: %d, khong ve dich: %d, dung TB %.2f s" %
          (len(res), len(bad), len(nofin), sum(r["dung"] for _, r in res if r) / len(res)))
    for a, r in (bad + nofin)[:10]: print("    vat", a[0], "seed", a[1], r and {k: r[k] for k in ("ok", "stuck", "ho_vat_la", "ho_vat")})
    return not bad


def main():
    build()
    with cf.ThreadPoolExecutor(16) as ex:
        res = list(ex.map(lambda c: sim(c[2], c[3]), CASES))
    n_ok = 0
    for (ten, goc, args, env, cond), r in zip(CASES, res):
        ok = r is not None and bool(cond(r))
        n_ok += ok
        info = "" if r is None else "t=%.1fs tuyen=%d dung=%.2fs khe_tinh=%.0fmm ho_vat_la=%.0fmm" % (r["t"], r["tuyen"], r["dung"], r["ho_tinh"], r["ho_vat_la"])
        print("%s %-26s %s" % ("DAT  " if ok else "TRUOT", ten, info))
        if not ok: print("       (loi goc: %s)" % goc)
    print("== %d/%d ca DAT" % (n_ok, len(CASES)))
    full_ok = prop_grid() if "--full" in sys.argv else True
    sys.exit(0 if n_ok == len(CASES) and full_ok else 1)


if __name__ == "__main__":
    main()
