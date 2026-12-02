#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
sim_view.py - Chay mo phong (dung code firmware that) va tao trang hoat hinh sim_view.html.

    cd src/tools
    python sim_view.py                       # cac kich ban mac dinh
    python sim_view.py --obs "1.48,0.62 1.30,0.10"   # them vi tri vat bat ky (met)

Can gcc (MinGW). Mo sim_view.html bang trinh duyet bat ky.
"""
import argparse, json, os, subprocess, sys, tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import plan_routes

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
FW = os.path.join(ROOT, "firmware", "xe_dua")

# Ten vat theo ban do thi dau, dung thu tu static_centers trong field.json
T_NAMES = ["T8", "T13", "T11", "T7", "T14", "T6", "T9", "T10", "T12", "T5",
           "T4", "T15", "T3", "T2", "T17", "T1", "T16"]


def build():
    exe = os.path.join(tempfile.gettempdir(), "xe_dua_sim_view.exe" if os.name == "nt" else "xe_dua_sim_view")
    cmd = ["gcc", "-O2", "-I" + os.path.join(FW, "Inc"), os.path.join(HERE, "sim_pc.c"),
           os.path.join(FW, "Src", "robot_core.c"), os.path.join(FW, "Src", "obstacle_avoid.c"),
           os.path.join(FW, "Src", "map_data.c"), "-lm", "-o", exe]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        print(r.stderr); sys.exit("LOI bien dich mo phong")
    return exe


def run(exe, args, title):
    tr = os.path.join(tempfile.gettempdir(), "xe_dua_trace.txt")
    env = dict(os.environ, SIM_TRACE=tr)
    out = subprocess.run([exe] + args, capture_output=True, text=True, env=env).stdout
    sc = {"title": title, "obs": None, "P": [], "R": [], "ok": False, "finish_ms": -1, "clear": 0}
    for line in open(tr, encoding="utf-8"):
        p = line.split()
        if not p: continue
        if p[0] == "O" and p[1] == "1":
            sc["obs"] = [float(p[2]), float(p[3])]
        elif p[0] == "P":
            ms = int(p[1])
            if ms % 40: continue                      # 25 khung/giay la du muot
            v = [ms] + [round(float(t), 4) for t in p[2:7]] + [int(t) for t in p[7:11]] + \
                [round(float(t), 3) for t in p[11:16]]
            sc["P"].append(v)
        elif p[0] == "R":
            n = int(p[2]); pts = [[float(p[3 + 2 * i]), float(p[4 + 2 * i])] for i in range(n)]
            sc["R"].append([int(p[1]), pts])
        elif p[0] == "E":
            sc["ok"] = p[1] == "1"; sc["finish_ms"] = int(p[2]); sc["clear"] = float(p[3])
    print("  %-40s %s" % (title, [l for l in out.splitlines() if "OK" in l or "LOI" in l][:1]))
    return sc


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")   # console Windows cp1252
    ap = argparse.ArgumentParser()
    ap.add_argument("--obs", default="", help='them vi tri vat: "x,y x,y" (met)')
    ap.add_argument("--out", default=os.path.join(HERE, "sim_view.html"))
    a = ap.parse_args()

    cfg = json.load(open(os.path.join(HERE, "field.json"), encoding="utf-8"))
    exe = build()
    rc = cfg["random_centers"]
    cases = [(["none"], "Lượt 1: không có vật ngẫu nhiên")]
    for k, c in enumerate(rc):
        cases.append((["%.3f" % c[0], "%.3f" % c[1]], "Vật đúng vị trí giả định R%d (%.0f, %.0f) cm" % (k, c[0] * 100, c[1] * 100)))
    extra = [(1.48, 0.62), (1.30, 0.10), (1.40, 0.30)]
    if a.obs:
        extra = [tuple(float(v) for v in t.split(",")) for t in a.obs.split()] + extra
    for x, y in extra:
        cases.append((["%.3f" % x, "%.3f" % y], "Vật ở chỗ không biết trước (%.0f, %.0f) cm" % (x * 100, y * 100)))

    print("Chay mo phong:")
    data = {
        "static": [list(b) + [T_NAMES[i] if i < len(T_NAMES) else "S%d" % i] for i, b in enumerate(plan_routes.static_boxes(cfg))],
        "random": rc,
        "mounts": [[m["lx"], m["ly"], m["alpha_deg"]] for m in cfg["tof_mount"]],
        "cases": [run(exe, args, title) for args, title in cases],
    }
    html = open(os.path.join(HERE, "sim_view_template.html"), encoding="utf-8").read()
    html = html.replace("/*__DATA__*/null", json.dumps(data, separators=(",", ":"), ensure_ascii=False))
    open(a.out, "w", encoding="utf-8").write(html)
    print("Da ghi:", a.out)


if __name__ == "__main__":
    main()
