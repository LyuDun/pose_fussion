"""Pure-algorithm benchmark suite for pose_fusion v2 (zero external dependencies).

Suite A: All 15 cleaned datasets in data/*.txt (zero manual tuning)
Suite B: Sensor-offline, mis-calibration, and interference ablations
Suite C1: Long RTK blackouts (60s-600s, with-MAG and --no-mag)
Suite C2: Severe RTK ramp drift & multipath oscillation (status=4 kept!)
Suite C3: Full --no-mag cold start across 8 datasets
Suite C4: Dynamic moving cold-start (0s standstill!) + injected gyro bias
"""

import math
import os
import re
import subprocess
import sys
import numpy as np

PROJECT_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(PROJECT_DIR, "data")
BIN_WSL = "/mnt/d/WorkSpace/pose_fussion/output/bin/pose_fusion_cli"
SCRATCH_OUT = r"C:\Users\lyudun\.gemini\antigravity\brain\2f7552e8-1e44-4ee2-b4e9-eb185af639b3\scratch\eval_pure"
os.makedirs(SCRATCH_OUT, exist_ok=True)

ANTENNA_POS = np.array([-0.05, 0.14, 0.0])

SHENZHEN_GNSS = [
    "6-25-2.txt", "6-24-2.txt", "6-21-3.txt", "6-13-1.txt", "6-6-1.txt",
    "6-6-2.txt", "6-6-3.txt", "6-6-4.txt", "5-14.txt", "5-14-2.txt",
]
INDOOR_NO_GNSS = ["6-6-6.txt", "6-6-7.txt", "5-18-1.txt", "5-18-2.txt"]
CROSS_VEHICLE = ["4.txt"]


def win_to_wsl(p):
    return f"/mnt/{p[0].lower()}{p[2:].replace(chr(92), '/')}"


def lla_to_enu(lats, lons, alts=None):
    a = 6378137.0
    f = 1.0 / 298.257223563
    e2 = f * (2.0 - f)
    if alts is None:
        alts = np.zeros_like(lats)
    lr = np.radians(lats)
    lo = np.radians(lons)
    sl, cl = np.sin(lr), np.cos(lr)
    so, co = np.sin(lo), np.cos(lo)
    N = a / np.sqrt(1.0 - e2 * sl * sl)
    x = (N + alts) * cl * co
    y = (N + alts) * cl * so
    z = (N * (1.0 - e2) + alts) * sl
    dx, dy, dz = x - x[0], y - y[0], z - z[0]
    sl0, cl0, so0, co0 = sl[0], cl[0], so[0], co[0]
    e = -so0 * dx + co0 * dy
    n = -sl0 * co0 * dx - sl0 * so0 * dy + cl0 * dz
    return e, n


def rpy_to_R(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def load_output(path):
    rows = []
    with open(path, "r") as f:
        for line in f:
            p = line.strip().split()
            if len(p) >= 8:
                rows.append([float(x) for x in p[:8]])
    return np.array(rows, dtype=np.float64) if rows else np.zeros((0, 8))


def parse_clean(in_path):
    gnss_fix, odom, imu, mag = [], [], [], []
    idx = 0
    with open(in_path, "r") as f:
        for line in f:
            s = line.strip()
            if not s or s[0] == "#":
                continue
            p = s.split()
            k = p[0]
            if k == "GNSS" and len(p) >= 6:
                t, st, lat, lon, alt = float(p[1]), int(p[2]), float(p[3]), float(p[4]), float(p[5])
                if st == 4:
                    gnss_fix.append((idx, t, lat, lon, alt))
            elif k == "ODOM" and len(p) >= 4:
                odom.append((idx, float(p[1]), float(p[2]), float(p[3])))
            elif k == "IMU" and len(p) >= 8:
                imu.append((idx, float(p[1]), float(p[4])))
            elif k == "MAG" and len(p) >= 5:
                mag.append((idx, float(p[1]), float(p[2]), float(p[3]), float(p[4])))
            idx += 1
    return idx, gnss_fix, odom, imu, mag


def run_case(in_path, out_name, extra_args=None, local_out_name=None):
    out_path = os.path.join(SCRATCH_OUT, out_name)
    cmd = [BIN_WSL, win_to_wsl(in_path), win_to_wsl(out_path)]
    local_path = None
    if local_out_name:
        local_path = os.path.join(SCRATCH_OUT, local_out_name)
        cmd += ["--local-out", win_to_wsl(local_path)]
    if extra_args:
        cmd += [str(a) for a in extra_args]
    res = subprocess.run(["wsl", "-e", "bash", "-c", " ".join(cmd)], capture_output=True, text=True)
    if res.returncode != 0:
        print("FAIL:", " ".join(cmd), "\n", res.stdout[-800:], res.stderr[-800:])
        sys.exit(1)
    diag = ""
    for line in res.stdout.splitlines():
        if line.startswith("diag "):
            diag = line
    return out_path, local_path, diag


def find_post_lock_row(in_path, min_disp_m=0.75, after_time=-1e18):
    _, gnss_fix, _, _, _ = parse_clean(in_path)
    if len(gnss_fix) < 5:
        return 0
    gt = np.array([g[1] for g in gnss_fix])
    valid = np.where(gt >= after_time)[0]
    if len(valid) < 5:
        return 0
    lats = np.array([gnss_fix[i][2] for i in valid])
    lons = np.array([gnss_fix[i][3] for i in valid])
    alts = np.array([gnss_fix[i][4] for i in valid])
    e0, n0 = lla_to_enu(lats, lons, alts)
    hit = np.where(np.hypot(e0, n0) >= min_disp_m)[0]
    return int(gnss_fix[int(valid[int(hit[0])])][0]) if len(hit) else int(gnss_fix[int(valid[0])][0])


def eval_gnss_metrics(in_path, out, lever_arm=ANTENNA_POS, skip_rows_before=0):
    in_lines, gnss_fix, odom, imu, mag = parse_clean(in_path)
    if len(gnss_fix) < 10 or len(out) != in_lines:
        return None
    gt = np.array([g[1] for g in gnss_fix])
    e0, n0 = lla_to_enu(
        np.array([g[2] for g in gnss_fix]),
        np.array([g[3] for g in gnss_fix]),
        np.array([g[4] for g in gnss_fix]),
    )
    idxs = np.array([g[0] for g in gnss_fix])

    good = np.ones(len(gt), dtype=bool)
    for i in range(1, len(gt)):
        d_prev = math.hypot(e0[i] - e0[i - 1], n0[i] - n0[i - 1])
        dt_prev = max(0.05, gt[i] - gt[i - 1])
        if d_prev > max(5.0, 40.0 * dt_prev):
            if i + 1 < len(gt) and math.hypot(e0[i + 1] - e0[i - 1], n0[i + 1] - n0[i - 1]) < max(5.0, 40.0 * (gt[i + 1] - gt[i - 1])):
                good[i] = False
            elif i == len(gt) - 1:
                good[i] = False

    sel = np.where(good & (idxs >= skip_rows_before))[0]
    if len(sel) < 10:
        return None
    sel_idxs = idxs[sel]
    e_g, n_g = e0[sel], n0[sel]

    ant = np.array([out[i, :3] + rpy_to_R(out[i, 3], out[i, 4], out[i, 5]) @ lever_arm for i in sel_idxs])
    de = ant[:, 0] - e_g
    dn = ant[:, 1] - n_g
    de -= np.median(de)
    dn -= np.median(dn)
    err = np.hypot(de, dn)
    xy = (float(np.median(err)), float(np.percentile(err, 95)), float(math.sqrt(np.mean(err ** 2))), float(err.max()))

    yaw_res = None
    if len(odom) > 50:
        ot = np.array([o[1] for o in odom])
        ovx = np.array([o[2] for o in odom])
        ovw = np.array([o[3] for o in odom])
        yaw_errs = []
        for k in range(len(sel) - 4):
            s0, s1 = sel[k], sel[k + 4]
            if idxs[s0] < skip_rows_before:
                continue
            dt_s = gt[s1] - gt[s0]
            if not (0.8 < dt_s < 3.0):
                continue
            dist = math.hypot(e0[s1] - e0[s0], n0[s1] - n0[s0])
            if not (0.35 < dist < 3.5):
                continue
            om = (ot >= gt[s0]) & (ot <= gt[s1])
            if om.sum() >= 5 and np.all(ovx[om] > 0.08) and np.all(np.abs(ovw[om]) < 0.06):
                cog = math.atan2(n0[s1] - n0[s0], e0[s1] - e0[s0])
                y_est = out[idxs[sel[k + 2]], 5]
                yaw_errs.append(math.atan2(math.sin(y_est - cog), math.cos(y_est - cog)))
        if len(yaw_errs) >= 5:
            ye = np.array(yaw_errs)
            cstd = math.degrees(math.sqrt(-2.0 * math.log(max(1e-9, abs(np.mean(np.exp(1j * ye)))))))
            cmed = math.degrees(np.median(np.abs(ye)))
            cbias = math.degrees(np.angle(np.mean(np.exp(1j * ye))))
            yaw_res = (cmed, cstd, cbias, len(ye))
    return xy, yaw_res


def eval_indoor_vs_gyro(in_path, out):
    _, _, _, imu, _ = parse_clean(in_path)
    imu_arr = np.array(imu)
    it, gz = imu_arr[:, 1], imu_arr[:, 2]
    idxs = imu_arr[:, 0].astype(int)
    bgz = np.mean(gz[it < 3.0])
    dt = np.clip(np.diff(it), 0, 0.1)
    gyaw = np.concatenate([[0.0], np.cumsum((gz[:-1] - bgz) * dt)])
    after = it >= 3.5
    fyaw = out[idxs[after], 5]
    gyaw_a = gyaw[after]
    diff = np.arctan2(np.sin((fyaw - fyaw[0]) - (gyaw_a - gyaw_a[0])),
                      np.cos((fyaw - fyaw[0]) - (gyaw_a - gyaw_a[0])))
    return (
        float(np.degrees(np.median(np.abs(diff)))),
        float(np.degrees(np.percentile(np.abs(diff), 95))),
        float(np.degrees(np.max(np.abs(diff)))),
    )


def eval_window_error(in_path, out, t0, t1, lever_arm=ANTENNA_POS, rec_window=15.0):
    in_lines, gnss_fix, _, imu, _ = parse_clean(in_path)
    if len(gnss_fix) < 10 or len(out) != in_lines:
        return None
    gt = np.array([g[1] for g in gnss_fix])
    e0, n0 = lla_to_enu(
        np.array([g[2] for g in gnss_fix]),
        np.array([g[3] for g in gnss_fix]),
        np.array([g[4] for g in gnss_fix]),
    )
    idxs = np.array([g[0] for g in gnss_fix])
    ant = np.array([out[i, :3] + rpy_to_R(out[i, 3], out[i, 4], out[i, 5]) @ lever_arm for i in idxs])
    de_all, dn_all = ant[:, 0] - e0, ant[:, 1] - n0
    pre = gt < t0 - 2.0
    off_e = float(np.median(de_all[pre])) if pre.sum() >= 5 else float(np.median(de_all))
    off_n = float(np.median(dn_all[pre])) if pre.sum() >= 5 else float(np.median(dn_all))
    err_all = np.hypot(de_all - off_e, dn_all - off_n)

    win = (gt >= t0) & (gt <= t1)
    if win.sum() == 0:
        return None
    err_w = err_all[win]
    imu_t = np.array([x[1] for x in imu])
    imu_idx = np.array([x[0] for x in imu])
    rec_mask = (imu_t >= t1 - 0.5) & (imu_t <= t1 + rec_window)
    rec_jump = 0.0
    if rec_mask.sum() >= 2:
        i0, i1 = int(imu_idx[rec_mask][0]), int(imu_idx[rec_mask][-1])
        if i1 > i0:
            dxy = np.hypot(np.diff(out[i0:i1 + 1, 0]), np.diff(out[i0:i1 + 1, 1]))
            rec_jump = float(dxy.max()) if len(dxy) else 0.0
    return (float(np.median(err_w)), float(np.percentile(err_w, 95)), float(err_w[-1]), float(err_w.max()), rec_jump)


def eval_max_step_jump(out, row_start=0, row_end=None):
    seg = out[row_start:row_end]
    if len(seg) < 2:
        return 0.0, 0.0
    dxy = np.hypot(np.diff(seg[:, 0]), np.diff(seg[:, 1]))
    dz = np.abs(np.diff(seg[:, 2]))
    return float(dxy.max()), float(dz.max())


def summarize(label, out, local_out=None, gnss_m=None, diag=""):
    fin = int(np.all(np.isfinite(out)))
    s = f"{label:28s} | fin={fin}"
    if gnss_m is not None:
        xy, yr = gnss_m
        s += f" | XY={xy[0]:.3f}/{xy[1]:.3f}/{xy[2]:.3f}/{xy[3]:.3f}m"
        if yr is not None:
            s += f" | Yaw={yr[0]:.1f}/{yr[1]:.1f}/{yr[2]:+.1f}deg"
    if diag:
        s += f" | {diag.replace('diag ', '')}"
    print(s)


def main():
    suite_a_diags = {}
    print("================ SUITE A: ALL 15 CLEAN DATASETS (0s DYNAMIC INIT) ================")
    for ds in SHENZHEN_GNSS:
        ip = os.path.join(DATA_DIR, ds)
        op, lop, diag = run_case(ip, f"A_{ds}", local_out_name=f"A_{ds}.local")
        suite_a_diags[ds] = diag
        summarize(ds, load_output(op), load_output(lop), eval_gnss_metrics(ip, load_output(op)), diag)

    for ds in CROSS_VEHICLE:
        ip = os.path.join(DATA_DIR, ds)
        op, lop, diag = run_case(ip, f"A_{ds}", extra_args=["--lever-arm", "0", "0", "0"], local_out_name=f"A_{ds}.local")
        out = load_output(op)
        summarize(f"{ds} (100Hz car!)", out, load_output(lop), eval_gnss_metrics(ip, out, lever_arm=np.zeros(3)), diag)

    print("\n--- Indoor GNSS-Free Datasets (|fused_yaw - gyro_yaw|) ---")
    for ds in INDOOR_NO_GNSS:
        ip = os.path.join(DATA_DIR, ds)
        op, _, diag = run_case(ip, f"A_{ds}")
        ym, y95, ymx = eval_indoor_vs_gyro(ip, load_output(op))
        print(f"{ds:28s} | p50={ym:.1f}deg p95={y95:.1f}deg max={ymx:.1f}deg | {diag.replace('diag ', '')}")

    print("\n================ SUITE B: SENSOR-OFFLINE & INTERFERENCE ABLATION ================")
    tests = [
        ("6-24-2 no-mag", "6-24-2.txt", ["--no-mag"], 400),
        ("6-25-2 no-mag", "6-25-2.txt", ["--no-mag"], 400),
        ("6-6-2  no-mag (-174deg!)", "6-6-2.txt", ["--no-mag"], 1500),
        ("6-24-2 30s RTK blackout", "6-24-2.txt", ["--gnss-blackout", "900", "930"], 0),
        ("6-6-2  30s RTK blackout", "6-6-2.txt", ["--gnss-blackout", "200", "230"], 0),
        ("6-24-2 no-gnss (DR only)", "6-24-2.txt", ["--no-gnss"], 0),
        ("6-6-2  no-gnss (DR only)", "6-6-2.txt", ["--no-gnss"], 0),
        ("6-24-2 no-odom", "6-24-2.txt", ["--no-odom"], 0),
        ("6-25-2 no-odom", "6-25-2.txt", ["--no-odom"], 0),
        ("6-24-2 IMU+ODOM only", "6-24-2.txt", ["--no-gnss", "--no-mag"], 0),
        ("6-24-2 IMU-ONLY", "6-24-2.txt", ["--no-gnss", "--no-mag", "--no-odom"], 0),
        ("6-24-2 150m spike+60d mag", "6-24-2.txt", ["--inject-gnss-spike", "1000", "0.00135", "--inject-mag-disturb", "900", "960", "60"], 0),
        ("6-6-2  odom*1.25 autoscale", "6-6-2.txt", ["--scale-odom", "1.25"], 0),
    ]
    for label, ds, args, skip_b in tests:
        ip = os.path.join(DATA_DIR, ds)
        safe = "".join(ch if ch.isalnum() else "_" for ch in label)
        op, lop, diag = run_case(ip, f"B_{safe}.txt", extra_args=args, local_out_name=f"B_{safe}.local")
        out = load_output(op)
        gm = eval_gnss_metrics(ip, out, skip_rows_before=skip_b) if ("no-gnss" not in args and "IMU-ONLY" not in label) else None
        summarize(label, out, load_output(lop), gm, diag)

    print("\n================ SUITE C1: LONG RTK BLACKOUTS ================")
    bo_cases = [
        ("6-6-2  60s BO", "6-6-2.txt", 100, 160, []),
        ("6-6-2  60s BO no-mag", "6-6-2.txt", 100, 160, ["--no-mag"]),
        ("6-6-2  120s BO", "6-6-2.txt", 100, 220, []),
        ("6-6-2  120s BO no-mag", "6-6-2.txt", 100, 220, ["--no-mag"]),
        ("6-6-2  240s BO", "6-6-2.txt", 100, 340, []),
        ("6-6-2  240s BO no-mag", "6-6-2.txt", 100, 340, ["--no-mag"]),
        ("6-24-2 120s BO", "6-24-2.txt", 700, 820, []),
        ("6-24-2 120s BO no-mag", "6-24-2.txt", 700, 820, ["--no-mag"]),
        ("6-24-2 300s BO", "6-24-2.txt", 600, 900, []),
        ("6-24-2 300s BO no-mag", "6-24-2.txt", 600, 900, ["--no-mag"]),
        ("6-24-2 600s BO", "6-24-2.txt", 600, 1200, []),
        ("6-24-2 600s BO no-mag", "6-24-2.txt", 600, 1200, ["--no-mag"]),
    ]
    for label, ds, t0, t1, extra in bo_cases:
        ip = os.path.join(DATA_DIR, ds)
        safe = "".join(ch if ch.isalnum() else "_" for ch in label)
        op, lop, diag = run_case(ip, f"C1_{safe}.txt", extra_args=["--gnss-blackout", str(t0), str(t1)] + extra, local_out_name=f"C1_{safe}.local")
        we = eval_window_error(ip, load_output(op), t0, t1)
        if we:
            print(f"{label:28s} | med={we[0]:.3f}m p95={we[1]:.3f}m end={we[2]:.3f}m max={we[3]:.3f}m | rec_jump={we[4]:.3f}m | {diag.replace('diag ', '')}")

    print("\n================ SUITE C2: SEVERE DRIFT & MULTIPATH (status=4 kept!) ================")
    dm_cases = [
        ("6-24-2 3m ramp E", "6-24-2.txt", 700, 720, ["--inject-gnss-drift", "700", "720", "0.15", "0"]),
        ("6-24-2 3m ramp E no-mag", "6-24-2.txt", 700, 720, ["--inject-gnss-drift", "700", "720", "0.15", "0", "--no-mag"]),
        ("6-6-2  3m ramp N", "6-6-2.txt", 150, 170, ["--inject-gnss-drift", "150", "170", "0", "0.15"]),
        ("6-6-2  3m ramp N no-mag", "6-6-2.txt", 150, 170, ["--inject-gnss-drift", "150", "170", "0", "0.15", "--no-mag"]),
        ("6-24-2 ±1.5m multipath", "6-24-2.txt", 700, 740, ["--inject-gnss-multipath", "700", "740", "1.5"]),
        ("6-24-2 ±1.5m mp no-mag", "6-24-2.txt", 700, 740, ["--inject-gnss-multipath", "700", "740", "1.5", "--no-mag"]),
        ("6-24-2 static 2m drift", "6-24-2.txt", 200, 220, ["--inject-gnss-drift", "200", "220", "0.10", "0"]),
        ("6-24-2 static 2m no-mag", "6-24-2.txt", 200, 220, ["--inject-gnss-drift", "200", "220", "0.10", "0", "--no-mag"]),
    ]
    for label, ds, t0, t1, extra in dm_cases:
        ip = os.path.join(DATA_DIR, ds)
        safe = "".join(ch if ch.isalnum() else "_" for ch in label)
        op, _, diag = run_case(ip, f"C2_{safe}.txt", extra_args=extra)
        we = eval_window_error(ip, load_output(op), t0, t1)
        if we:
            print(f"{label:28s} | med={we[0]:.3f}m p95={we[1]:.3f}m end={we[2]:.3f}m max={we[3]:.3f}m | rec_jump={we[4]:.3f}m | {diag.replace('diag ', '')}")

    print("\n================ SUITE C2b: ULTRA-SLOW DRIFT (BOILING-FROG, status=4 kept!) ================")
    us_cases = [
        ("6-24-2 2cm/s 120s E", "6-24-2.txt", 680, 800, ["--inject-gnss-drift", "680", "800", "0.020", "0"]),
        ("6-24-2 2cm/s 120s E nm", "6-24-2.txt", 680, 800, ["--inject-gnss-drift", "680", "800", "0.020", "0", "--no-mag"]),
        ("6-6-2  2cm/s 100s N", "6-6-2.txt", 130, 230, ["--inject-gnss-drift", "130", "230", "0", "0.020"]),
        ("6-6-2  2cm/s 100s N nm", "6-6-2.txt", 130, 230, ["--inject-gnss-drift", "130", "230", "0", "0.020", "--no-mag"]),
        ("6-24-2 static 8mm/s 180s", "6-24-2.txt", 100, 280, ["--inject-gnss-drift", "100", "280", "0.008", "0"]),
        ("6-24-2 static 8mm/s nm", "6-24-2.txt", 100, 280, ["--inject-gnss-drift", "100", "280", "0.008", "0", "--no-mag"]),
        ("6-24-2 no-odom doppler", "6-24-2.txt", 700, 790, ["--no-odom", "--sim-gnss-vel", "--inject-gnss-drift", "700", "790", "0.020", "0"]),
    ]
    for label, ds, t0, t1, extra in us_cases:
        ip = os.path.join(DATA_DIR, ds)
        safe = "".join(ch if ch.isalnum() else "_" for ch in label)
        op, _, diag = run_case(ip, f"C2b_{safe}.txt", extra_args=extra)
        we = eval_window_error(ip, load_output(op), t0, t1)
        if we:
            print(f"{label:28s} | med={we[0]:.3f}m p95={we[1]:.3f}m end={we[2]:.3f}m max={we[3]:.3f}m | rec_jump={we[4]:.3f}m | {diag.replace('diag ', '')}")

    print("\n================ SUITE C3: FULL --no-mag COLD START ================")
    for ds, skip_b in [("6-24-2.txt", 400), ("6-25-2.txt", 400), ("6-6-2.txt", 1500),
                       ("6-13-1.txt", 1500), ("6-6-1.txt", 1500), ("6-6-3.txt", 1500),
                       ("6-6-4.txt", 1500), ("5-14.txt", 1500)]:
        ip = os.path.join(DATA_DIR, ds)
        op, lop, diag = run_case(ip, f"C3_{ds}", extra_args=["--no-mag"], local_out_name=f"C3_{ds}.local")
        eff_skip = max(skip_b, find_post_lock_row(ip, 0.75))
        summarize(f"no-mag {ds}", load_output(op), load_output(lop), eval_gnss_metrics(ip, load_output(op), skip_rows_before=eff_skip), diag)

    print("\n================ SUITE C4: DYNAMIC MOVING COLD START (0s STANDSTILL!) ================")
    dyn_cases = [
        ("6-6-2  skip100s", "6-6-2.txt", 100.0, [], ANTENNA_POS),
        ("6-6-2  skip100s no-mag", "6-6-2.txt", 100.0, ["--no-mag"], ANTENNA_POS),
        ("6-24-2 skip500s", "6-24-2.txt", 500.0, [], ANTENNA_POS),
        ("6-24-2 skip500s no-mag", "6-24-2.txt", 500.0, ["--no-mag"], ANTENNA_POS),
        ("6-6-2  skip100s+bg no-mag", "6-6-2.txt", 100.0, ["--no-mag", "--inject-gyro-bias", "0.005", "-0.005", "0.010"], ANTENNA_POS),
        ("4.txt  skip50s (100Hz car)", "4.txt", 50.0, ["--lever-arm", "0", "0", "0"], np.zeros(3)),
    ]
    for label, ds, skip_s, extra, lever in dyn_cases:
        ip = os.path.join(DATA_DIR, ds)
        safe = "".join(ch if ch.isalnum() else "_" for ch in label)
        op, _, diag = run_case(ip, f"C4_{safe}.txt", extra_args=["--skip-sec", str(skip_s)] + extra)
        _, _, _, imu, _ = parse_clean(ip)
        t_start = imu[0][1] + skip_s
        eff_skip = find_post_lock_row(ip, 1.5, after_time=t_start)
        summarize(label, load_output(op), None, eval_gnss_metrics(ip, load_output(op), lever_arm=lever, skip_rows_before=eff_skip), diag)

    print("\n================ SUITE D: WHEEL SLIP & STALLED SPIN RESILIENCE ================")
    slip_cases = [
        ("6-24-2 stalled spin 20s", "6-24-2.txt", 200, 220, ["--inject-wheel-slip", "200", "220", "0.6", "0"]),
        ("6-6-2  drive slip 15s", "6-6-2.txt", 150, 165, ["--inject-wheel-slip", "150", "165", "0.6", "0"]),
        ("6-6-2  rot slip 10s", "6-6-2.txt", 150, 160, ["--inject-wheel-slip", "150", "160", "0", "0.5"]),
        ("6-24-2 wheel lockup 5s", "6-24-2.txt", 700, 705, ["--inject-wheel-lock", "700", "705"]),
    ]
    for label, ds, t0, t1, extra in slip_cases:
        ip = os.path.join(DATA_DIR, ds)
        safe = "".join(ch if ch.isalnum() else "_" for ch in label)
        op, _, diag = run_case(ip, f"D_{safe}.txt", extra_args=extra)
        we = eval_window_error(ip, load_output(op), t0, t1)
        if we:
            print(f"{label:28s} | med={we[0]:.3f}m p95={we[1]:.3f}m end={we[2]:.3f}m max={we[3]:.3f}m | rec_jump={we[4]:.3f}m | {diag.replace('diag ', '')}")

    print("\n================ SUITE E: ONLINE AUTO-CALIBRATION ================")
    calib_cases = [
        ("6-6-2  lever(0,0)->auto", "6-6-2.txt", ["--lever-arm", "0", "0", "0"]),
        ("6-24-2 lever(+.3,-.25)->auto", "6-24-2.txt", ["--lever-arm", "0.30", "-0.25", "0"]),
        ("6-13-1 lever(0,0)->auto", "6-13-1.txt", ["--lever-arm", "0", "0", "0"]),
        ("6-6-2  odom*1.45 autoscale", "6-6-2.txt", ["--scale-odom", "1.45"]),
        ("6-6-2  odom*0.70 autoscale", "6-6-2.txt", ["--scale-odom", "0.70"]),
    ]
    for label, ds, extra in calib_cases:
        ip = os.path.join(DATA_DIR, ds)
        safe = "".join(ch if ch.isalnum() else "_" for ch in label)
        op, _, diag = run_case(ip, f"E_{safe}.txt", extra_args=extra)
        out = load_output(op)
        summarize(label, out, None, eval_gnss_metrics(ip, out), diag)

    print("\n================ SUITE F: OPEN-SOURCE ENHANCEMENTS (DELAY/DOPPLER/MOUNT/SHOCK/GSF) ================")
    ext_cases = [
        ("4.txt  +150ms GNSS delay", "4.txt", ["--inject-gnss-delay", "0.15", "--gnss-delay", "0.15", "--lever-arm", "0", "0", "0"], np.zeros(3), 0),
        ("6-24-2 +150ms auto-delay", "6-24-2.txt", ["--inject-gnss-delay", "0.15", "--auto-gnss-delay"], ANTENNA_POS, 0),
        ("4.txt  +Doppler vel", "4.txt", ["--sim-gnss-vel", "--lever-arm", "0", "0", "0"], np.zeros(3), 0),
        ("6-24-2 no-odom +Doppler", "6-24-2.txt", ["--no-odom", "--sim-gnss-vel"], ANTENNA_POS, 0),
        ("6-24-2 +12deg IMU mount", "6-24-2.txt", ["--inject-imu-mount-yaw", "12", "--imu-mount-yaw", "12"], ANTENNA_POS, 0),
        ("6-24-2 90m/s2 IMU shock", "6-24-2.txt", ["--inject-imu-shock", "500", "502"], ANTENNA_POS, 0),
        ("6-24-2 no-mag no-odom 500s", "6-24-2.txt", ["--no-mag", "--no-odom", "--skip-sec", "500"], ANTENNA_POS, 500.0),
    ]
    for label, ds, extra, lever, skip_s in ext_cases:
        ip = os.path.join(DATA_DIR, ds)
        safe = "".join(ch if ch.isalnum() else "_" for ch in label)
        op, _, diag = run_case(ip, f"F_{safe}.txt", extra_args=extra)
        out = load_output(op)
        eff_skip = 0
        if skip_s > 0.0:
            _, _, _, imu, _ = parse_clean(ip)
            eff_skip = find_post_lock_row(ip, 1.5, after_time=imu[0][1] + skip_s)
        summarize(label, out, None, eval_gnss_metrics(ip, out, lever_arm=lever, skip_rows_before=eff_skip), diag)

    print("\n================ SUITE G: P0 FIELD REGRESSION GUARDS ================")
    guards_failed = 0

    def check_jump(name, path, max_dxy_lim, max_dz_lim, row_start=0, row_end=None):
        nonlocal guards_failed
        if not os.path.exists(path):
            print(f"[FAIL] {name:34s} | missing file: {path}")
            guards_failed += 1
            return
        dxy, dz = eval_max_step_jump(load_output(path), row_start, row_end)
        ok = (dxy < max_dxy_lim) and (dz < max_dz_lim)
        if not ok:
            guards_failed += 1
        tag = "PASS" if ok else "FAIL"
        print(f"[{tag}] {name:34s} | max_dxy={dxy:.4f}m (<{max_dxy_lim:.2f}) | max_dz={dz:.4f}m (<{max_dz_lim:.2f})")

    check_jump("A_6-25-2.txt.local (5945s DR)", os.path.join(SCRATCH_OUT, "A_6-25-2.txt.local"), 0.05, 0.05)
    check_jump("B_6-24-2 no-gnss (global)", os.path.join(SCRATCH_OUT, "B_6_24_2_no_gnss__DR_only_.txt"), 0.05, 0.05)
    check_jump("B_6-24-2 no-gnss (local)", os.path.join(SCRATCH_OUT, "B_6_24_2_no_gnss__DR_only_.local"), 0.05, 0.05)

    _, _, _, imu_624, _ = parse_clean(os.path.join(DATA_DIR, "6-24-2.txt"))
    imu_t_624 = np.array([x[1] for x in imu_624])
    imu_i_624 = np.array([x[0] for x in imu_624])
    bo_mask = (imu_t_624 >= 605.0) & (imu_t_624 <= 1195.0)
    bo_r0, bo_r1 = int(imu_i_624[bo_mask][0]), int(imu_i_624[bo_mask][-1]) + 1
    check_jump("C1_6-24-2 600s BO interior", os.path.join(SCRATCH_OUT, "C1_6_24_2_600s_BO.txt"), 0.10, 0.10, bo_r0, bo_r1)
    check_jump("A_6-6-6.txt (indoor GNSS-free)", os.path.join(SCRATCH_OUT, "A_6-6-6.txt"), 0.05, 0.05)

    rb_bad = []
    for ds in SHENZHEN_GNSS:
        m = re.search(r"rb=(\d+)", suite_a_diags.get(ds, ""))
        rb = int(m.group(1)) if m else 0
        # 6-21-3.txt 在 t_rel=2604..2652s 静止 (vx=0, vw=0) 期间存在真实 -0.63m RTK 跳移，允许 rb<=1
        lim = 1 if ds == "6-21-3.txt" else 0
        if rb > lim:
            rb_bad.append((ds, rb))
    if not rb_bad:
        print(f"[PASS] {'Suite A clean RTK rollbacks':34s} | rb=0 on 9 clean logs (6-21-3 true-pos <=1)")
    else:
        guards_failed += 1
        print(f"[FAIL] {'Suite A clean RTK rollbacks':34s} | exceeded: {rb_bad}")

    if guards_failed > 0:
        print(f"SUITE G FAILED: {guards_failed} guard(s) violated")
        sys.exit(1)


if __name__ == "__main__":
    main()
