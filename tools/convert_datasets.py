"""Offline data conversion / sanitization layer for pose_fussion.

Converts raw embedded logs in data/*.txt (kept untouched) into clean,
standardized SI / true-WGS84 datasets in data_clean/*.txt:
  - Fixes firmware convert_ddmm_to_lla 5/3x bug and UART parse glitches:
      * Uses exact $GNGGA/$GPGGA WGS84 sentences when available (all June logs).
      * Applies exact inverse ddmm formula on May logs without $GNGGA (5-14*).
      * Preserves true WGS84 5-column GNSS in 4.txt as standard 6-column format.
  - Unwraps signed int32 microsecond clock overflow (4294.967296 s) into
    monotonic non-negative seconds starting at 0.0; drops backward glitches.
  - Strips debug/RTOS text lines, garbled lines, and zero-norm MAG frames.
  - Preserves real physical challenges: RTK dropouts/float fixes, real indoor
    magnetic distortions (6-6-6, 6-6-7, 5-18-1, 5-18-2), and the real ODOM
    stuck-zero dropout in 6-25-2.txt.
"""

import math
import os
import re
import sys

ROOT_DIR = r"D:\WorkSpace\pose_fussion"
RAW_DIR = os.path.join(ROOT_DIR, "data")
CLEAN_DIR = os.path.join(ROOT_DIR, "data_clean")
WRAP_PERIOD = 4294.967296

GGA_RE = re.compile(
    r"\$G[NP]GGA,[^,]*,([0-9.]+),([NS]),([0-9.]+),([EW]),(\d+),[^,]*,[^,]*,([+-]?[0-9.]+),"
)

DATASETS = [
    "6-25-2.txt",
    "6-24-2.txt",
    "6-21-3.txt",
    "6-13-1.txt",
    "6-6-1.txt",
    "6-6-2.txt",
    "6-6-3.txt",
    "6-6-4.txt",
    "5-14.txt",
    "5-14-2.txt",
    "6-6-6.txt",
    "6-6-7.txt",
    "5-18-1.txt",
    "5-18-2.txt",
    "4.txt",
]


def parse_gga(line):
    m = GGA_RE.search(line)
    if not m:
        return None
    try:
        lat_dm = float(m.group(1))
        lat_ns = m.group(2)
        lon_dm = float(m.group(3))
        lon_ew = m.group(4)
        status = int(m.group(5))
        alt = float(m.group(6))
    except ValueError:
        return None
    lat_d = int(lat_dm // 100)
    lon_d = int(lon_dm // 100)
    lat = lat_d + (lat_dm - lat_d * 100.0) / 60.0
    lon = lon_d + (lon_dm - lon_d * 100.0) / 60.0
    if lat_ns == "S":
        lat = -lat
    if lon_ew == "W":
        lon = -lon
    if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt)):
        return None
    return (status, lat, lon, alt)


def invert_legacy_ddmm_bug(val, expected_min):
    """Exact inverse of firmware bug: D + M/60 + (frac_min * 100) / 3600."""
    deg = math.floor(val)
    minute = float(expected_min)
    frac_min = (val - (deg + minute / 60.0)) * 36.0
    if not (0.0 <= frac_min < 1.0):
        # Fallback if crossing a minute boundary
        minute = math.floor((val - deg) * 60.0)
        frac_min = (val - (deg + minute / 60.0)) * 36.0
    return deg + (minute + frac_min) / 60.0


def local_span_m(lats, lons):
    if len(lats) < 2:
        return 0.0, 0.0
    lat0 = math.radians(lats[0])
    lon0 = math.radians(lons[0])
    a = 6378137.0
    e2 = 0.0066943799901413165
    s = math.sin(lat0)
    N = a / math.sqrt(1.0 - e2 * s * s)
    M = a * (1.0 - e2) / ((1.0 - e2 * s * s) ** 1.5)
    es = [(math.radians(lo) - lon0) * N * math.cos(lat0) for lo in lons]
    ns = [(math.radians(la) - lat0) * M for la in lats]
    return max(es) - min(es), max(ns) - min(ns)


def all_finite(vals):
    return all(math.isfinite(v) for v in vals)


def convert_file(fname):
    in_path = os.path.join(RAW_DIR, fname)
    out_path = os.path.join(CLEAN_DIR, fname)
    if not os.path.exists(in_path):
        print(f"SKIP missing: {fname}")
        return

    time_ref = None
    wrap_offset = 0.0
    t0 = None

    last_gga = None
    lines_since_gga = 999

    counts = {"IMU": 0, "MAG": 0, "ODOM": 0, "GNSS": 0, "GNSS_GGA": 0, "GNSS_INV": 0, "GNSS_RAW5": 0}
    dropped = {"time_glitch": 0, "zero_mag": 0, "bad_odom": 0, "bad_parse": 0, "debug": 0}
    gnss_fix_lats, gnss_fix_lons = [], []
    last_t_out = 0.0

    def unwrap_t(raw_t):
        nonlocal time_ref, wrap_offset, t0
        if not math.isfinite(raw_t):
            return None
        if time_ref is None:
            time_ref = raw_t
            wrap_offset = 0.0
            t0 = raw_t
            return 0.0
        cand = raw_t + wrap_offset
        while cand - time_ref < -2000.0:
            cand += WRAP_PERIOD
        while cand - time_ref > 2000.0:
            cand -= WRAP_PERIOD
        if cand < time_ref - 0.5:
            return None  # backward timestamp glitch
        if cand > time_ref and (cand - time_ref) < 120.0:
            time_ref = cand
            wrap_offset = round((cand - raw_t) / WRAP_PERIOD) * WRAP_PERIOD
        t_clean = cand - t0
        if t_clean < 0.0:
            t_clean = 0.0
        return t_clean

    with open(in_path, "r", errors="ignore") as fin, open(out_path, "w", newline="\n") as fout:
        fout.write("# clean_pose_fusion_dataset v1 (WGS84_deg, monotonic_sec, SI)\n")
        for line in fin:
            lines_since_gga += 1
            gga = parse_gga(line)
            if gga is not None:
                last_gga = gga
                lines_since_gga = 0

            s = line.strip()
            if not s or s[0] == "#":
                continue
            p = s.split()
            tag = p[0]

            if tag == "IMU" and len(p) >= 8:
                try:
                    vals = [float(p[i]) for i in range(1, 8)]
                except ValueError:
                    dropped["bad_parse"] += 1
                    continue
                if not all_finite(vals):
                    dropped["bad_parse"] += 1
                    continue
                tc = unwrap_t(vals[0])
                if tc is None:
                    dropped["time_glitch"] += 1
                    continue
                last_t_out = max(last_t_out, tc)
                fout.write(
                    f"IMU {tc:.6f} {vals[1]:.9f} {vals[2]:.9f} {vals[3]:.9f} "
                    f"{vals[4]:.9f} {vals[5]:.9f} {vals[6]:.9f}\n"
                )
                counts["IMU"] += 1

            elif tag == "MAG" and len(p) >= 5:
                try:
                    vals = [float(p[i]) for i in range(1, 5)]
                except ValueError:
                    dropped["bad_parse"] += 1
                    continue
                if not all_finite(vals):
                    dropped["bad_parse"] += 1
                    continue
                norm = math.sqrt(vals[1] * vals[1] + vals[2] * vals[2] + vals[3] * vals[3])
                if norm < 1e-3:
                    dropped["zero_mag"] += 1
                    continue
                tc = unwrap_t(vals[0])
                if tc is None:
                    dropped["time_glitch"] += 1
                    continue
                last_t_out = max(last_t_out, tc)
                fout.write(f"MAG {tc:.6f} {vals[1]:.6f} {vals[2]:.6f} {vals[3]:.6f}\n")
                counts["MAG"] += 1

            elif tag in ("ODOM", "Odom") and len(p) >= 4:
                try:
                    vals = [float(p[i]) for i in range(1, 4)]
                except ValueError:
                    dropped["bad_parse"] += 1
                    continue
                if not all_finite(vals):
                    dropped["bad_parse"] += 1
                    continue
                if abs(vals[1]) > 5.0 or abs(vals[2]) > 5.0:
                    dropped["bad_odom"] += 1
                    continue
                tc = unwrap_t(vals[0])
                if tc is None:
                    dropped["time_glitch"] += 1
                    continue
                last_t_out = max(last_t_out, tc)
                fout.write(f"ODOM {tc:.6f} {vals[1]:.6f} {vals[2]:.6f}\n")
                counts["ODOM"] += 1

            elif tag == "GNSS" and len(p) >= 5:
                # 5-column format (4.txt): GNSS t lat lon alt (already true WGS84)
                # 6-column format (May/June logs): GNSS t status lat lon alt (firmware ddmm bug)
                if len(p) == 5:
                    try:
                        raw_t, lat, lon, alt = float(p[1]), float(p[2]), float(p[3]), float(p[4])
                        st = 4
                    except ValueError:
                        dropped["bad_parse"] += 1
                        continue
                    if not all_finite([raw_t, lat, lon, alt]):
                        dropped["bad_parse"] += 1
                        continue
                    tc = unwrap_t(raw_t)
                    if tc is None:
                        dropped["time_glitch"] += 1
                        continue
                    counts["GNSS_RAW5"] += 1
                else:
                    try:
                        raw_t = float(p[1])
                        st = int(p[2])
                        lat = float(p[3])
                        lon = float(p[4])
                        alt = float(p[5])
                    except ValueError:
                        dropped["bad_parse"] += 1
                        continue
                    if not all_finite([raw_t, lat, lon, alt]):
                        dropped["bad_parse"] += 1
                        continue
                    tc = unwrap_t(raw_t)
                    if tc is None:
                        dropped["time_glitch"] += 1
                        continue
                    if last_gga is not None and lines_since_gga <= 15:
                        st, lat, lon, alt = last_gga
                        last_gga = None
                        counts["GNSS_GGA"] += 1
                    else:
                        lat = invert_legacy_ddmm_bug(lat, 33)
                        lon = invert_legacy_ddmm_bug(lon, 56)
                        counts["GNSS_INV"] += 1

                last_t_out = max(last_t_out, tc)
                fout.write(f"GNSS {tc:.6f} {st} {lat:.10f} {lon:.10f} {alt:.4f}\n")
                counts["GNSS"] += 1
                if st == 4:
                    gnss_fix_lats.append(lat)
                    gnss_fix_lons.append(lon)
            else:
                dropped["debug"] += 1

    sx, sy = local_span_m(gnss_fix_lats, gnss_fix_lons)
    src = (
        f"gga={counts['GNSS_GGA']},inv={counts['GNSS_INV']},wgs={counts['GNSS_RAW5']}"
        if counts["GNSS"] > 0
        else "none"
    )
    print(
        f"{fname:11s} dur={last_t_out:6.1f}s IMU={counts['IMU']:6d} MAG={counts['MAG']:6d} "
        f"ODOM={counts['ODOM']:6d} GNSS={counts['GNSS']:5d}({src}) span=({sx:6.2f}x{sy:6.2f}m) "
        f"drop(t={dropped['time_glitch']},m0={dropped['zero_mag']},o={dropped['bad_odom']},p={dropped['bad_parse']})"
    )


def main():
    os.makedirs(CLEAN_DIR, exist_ok=True)
    targets = sys.argv[1:] if len(sys.argv) > 1 else DATASETS
    for ds in targets:
        convert_file(ds)


if __name__ == "__main__":
    main()
