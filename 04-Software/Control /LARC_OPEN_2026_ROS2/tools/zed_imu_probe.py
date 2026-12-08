#!/usr/bin/env python3
"""Read the ZED 2 / 2i IMU straight from its sensor MCU over USB HID, without the ZED SDK, and measure it.

The camera's video needs USB 3 and the SDK, but the IMU/magnetometer/barometer MCU is a separate USB HID
device (2b03:f781 ZED 2, 2b03:f786 ZED 2i) that works on any USB link. Protocol from Stereolabs'
open-source zed-open-capture (include/sensorcapture_def.hpp, src/sensorcapture.cpp): feature report
0x32 [1] starts the stream, input report 0x01 carries one 62-byte RawData sample (~400 Hz), and a
0x21 [0xF2] ping about once a second keeps the stream alive.

    pip install hidapi numpy
    python tools/zed_imu_probe.py                    # 60 s still on a table: rate, noise, bias, drift
    python tools/zed_imu_probe.py --seconds 30 --rotate   # 5 s still, then turn it one full turn and back
    python tools/zed_imu_probe.py --csv imu.csv      # also save every sample

Raw axes are the IMU chip's, not the SDK's imu_link frame. Yaw is measured about the gravity vector, so
it does not depend on how the camera is mounted.
"""
import argparse
import math
import struct
import sys
import time

import numpy as np

try:
    import hid
except ImportError:
    sys.exit("needs hidapi: pip install hidapi")

VENDOR = 0x2B03
PIDS = {0xF781: "ZED 2", 0xF786: "ZED 2i"}
REP_SENSOR_DATA, REP_REQUEST_SET, REP_STREAM_STATUS, RQ_PING = 0x01, 0x21, 0x32, 0xF2
GRAVITY = 9.8189
ACC_SCALE = GRAVITY * 8.0 / 32768.0      # m/s^2 per LSB (+-4 g)
GYRO_SCALE = 1000.0 / 32768.0            # deg/s per LSB (+-1000 deg/s)
TS_SCALE_NS = 39062.5                    # ns per MCU tick
# struct RawData, #pragma pack(1): id, imu_not_valid, ts, gX..aZ, frame_sync, sync_cap, frame_sync_count,
# imu_temp, mag_valid, mX..mZ, moving, moving_count, falling, falling_count, env_valid, temp, press, humid,
# temp_cam_left, temp_cam_right
RAW = struct.Struct("<BBQ6hBBIhB3hBIBIBhIIhh")
assert RAW.size == 62


def open_device():
    for d in hid.enumerate(VENDOR):
        if d["product_id"] in PIDS:
            dev = hid.device()
            dev.open_path(d["path"])
            return dev, PIDS[d["product_id"]], d.get("serial_number")
    sys.exit("no ZED 2 / 2i sensor device (2b03:f781/f786) found")


def capture(dev, seconds, csv=None):
    dev.send_feature_report([REP_STREAM_STATUS, 1])
    rows, invalid, t_end, n = [], 0, time.monotonic() + seconds, 0
    out = open(csv, "w") if csv else None
    if out:
        out.write("t_s,gx_dps,gy_dps,gz_dps,ax,ay,az,imu_temp_c\n")
    t0_wall = time.monotonic()
    try:
        while time.monotonic() < t_end:
            n += 1
            if n % 400 == 0:
                dev.send_feature_report([REP_REQUEST_SET, RQ_PING])
            buf = dev.read(64, 2000)
            if len(buf) < RAW.size or buf[0] != REP_SENSOR_DATA:
                continue
            f = RAW.unpack(bytes(buf[:RAW.size]))
            if f[1] == 1:          # imu_not_valid: repeated old sample
                invalid += 1
                continue
            row = (f[2] * TS_SCALE_NS * 1e-9, *(v * GYRO_SCALE for v in f[3:6]),
                   *(v * ACC_SCALE for v in f[6:9]), f[12] * 0.01)
            rows.append(row)
            if out:
                out.write(",".join(f"{v:.6f}" for v in row) + "\n")
    finally:
        dev.send_feature_report([REP_STREAM_STATUS, 0])
        if out:
            out.close()
    a = np.array(rows)
    a[:, 0] -= a[0, 0]
    return a, invalid, time.monotonic() - t0_wall


def adev(x, fs, tau):
    m = int(round(tau * fs))
    if m < 1 or len(x) < 3 * m:
        return float("nan")
    k = len(x) // m
    means = x[:k * m].reshape(k, m).mean(axis=1)
    return math.sqrt(0.5 * np.mean(np.diff(means) ** 2))


def report_still(a, invalid, wall):
    t, g, acc = a[:, 0], a[:, 1:4], a[:, 4:7]
    dt = np.diff(t)
    fs = 1.0 / np.median(dt)
    gaps = int(np.sum(dt > 1.5 * np.median(dt)))
    nyq = math.sqrt(fs / 2)
    gmean = acc.mean(axis=0)
    up = gmean / np.linalg.norm(gmean)
    wv = g @ up                                       # rotation rate about gravity = yaw rate
    tilt = np.degrees(np.arccos(np.clip((acc @ up) / np.linalg.norm(acc, axis=1), -1, 1)))
    n10 = np.searchsorted(t, 10.0)                    # bias from the first 10 s, like a startup calibration
    drift = float(np.sum((wv[n10:] - wv[:n10].mean()) * dt[n10 - 1:])) if n10 < len(t) - 1 else float("nan")
    mins = (t[-1] - t[n10]) / 60 if n10 < len(t) - 1 else float("nan")
    print(f"\nsamples {len(a)} over {t[-1]:.1f} s (MCU clock; wall {wall:.1f} s)  rate {fs:.1f} Hz  "
          f"gaps {gaps}  repeated/invalid {invalid}  max dt {dt.max() * 1e3:.1f} ms")
    print(f"IMU temperature {a[:, 7].mean():.1f} C")
    print(f"accel mean [{gmean[0]:+.3f} {gmean[1]:+.3f} {gmean[2]:+.3f}] m/s^2   |a| {np.linalg.norm(acc, axis=1).mean():.3f}"
          f" (expect ~9.79-9.81)")
    print(f"accel noise std  [{' '.join(f'{v * 1e3:.1f}' for v in acc.std(axis=0))}] mm/s^2   density "
          f"[{' '.join(f'{v / nyq / 9.80665 * 1e6:.0f}' for v in acc.std(axis=0))}] ug/sqrtHz")
    print(f"tilt noise (accel only) std {tilt.std():.3f} deg")
    print(f"gyro bias        [{' '.join(f'{v:+.3f}' for v in g.mean(axis=0))}] deg/s")
    print(f"gyro noise std   [{' '.join(f'{v:.3f}' for v in g.std(axis=0))}] deg/s   density "
          f"[{' '.join(f'{v / nyq:.4f}' for v in g.std(axis=0))}] deg/s/sqrtHz")
    print(f"yaw-rate (about gravity) bias {wv.mean():+.3f} deg/s  std {wv.std():.3f} deg/s   ADEV "
          + "  ".join(f"{tau:g}s:{adev(wv, fs, tau):.4f}" for tau in (0.1, 1, 10)) + " deg/s")
    print(f"yaw drift after 10 s bias calibration: {drift:+.2f} deg over {mins:.2f} min "
          f"= {drift / mins:+.2f} deg/min")
    return up


def report_rotate(a, still_s=5.0):
    t, g, acc = a[:, 0], a[:, 1:4], a[:, 4:7]
    n = np.searchsorted(t, still_s)
    up = acc[:n].mean(axis=0)
    up /= np.linalg.norm(up)
    wv = g @ up
    ang = np.concatenate([[0], np.cumsum((wv[1:] - wv[:n].mean()) * np.diff(t))])
    sat = int(np.sum(np.abs(g) >= 32767 * GYRO_SCALE * 0.999))
    print(f"\nrotation about gravity: net {ang[-1]:+.1f} deg, max |angle| {np.abs(ang).max():.1f} deg, "
          f"peak rate {np.abs(wv).max():.0f} deg/s, saturated samples {sat}")
    print("one full turn ending where it started: net should be ~+-360 (or ~0 if you turned back).")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--rotate", action="store_true", help="first 5 s still, then rotate: report the turn angle")
    ap.add_argument("--csv")
    args = ap.parse_args()
    dev, model, serial = open_device()
    print(f"{model} sensors, serial {serial}: capturing {args.seconds:.0f} s"
          + (" (keep still 5 s, then turn it)" if args.rotate else " (keep it still)"), flush=True)
    a, invalid, wall = capture(dev, args.seconds, args.csv)
    dev.close()
    if len(a) < 100:
        sys.exit(f"only {len(a)} samples: stream did not start")
    if args.rotate:
        report_rotate(a)
    else:
        report_still(a, invalid, wall)


if __name__ == "__main__":
    main()
