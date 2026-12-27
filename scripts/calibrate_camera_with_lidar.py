#!/usr/bin/env python3
"""Live LiDAR-coupled camera rotation, focal scaling, and lever-arm calibration.

Connects to both the drone's ArduCopter FC (MAVLink) and XIAO ESP32-S3 (USB serial),
measures gyro-vs-optical-flow residuals in two hand-held stages:
  Stage 1: Tilt Roll & Pitch (8 s) -> fits 2x2 scale (focal_px) & yaw mounting angle (yaw_deg)
  Stage 2: Yaw CW & CCW at varying LiDAR heights (10 s) -> fits lever arm (lx_m, ly_m) using live yawspeed/range_m

Example:
  python scripts/calibrate_camera_with_lidar.py --fc COM19 --s3 COM14 --apply
"""

import argparse
import json
import math
import time
import serial
from pymavlink import mavutil


def read_cam_cal(s3_port: str, timeout: float = 2.0) -> dict:
    with serial.Serial(s3_port, 115200, timeout=0.1) as ser:
        time.sleep(0.25)
        ser.reset_input_buffer()
        ser.write(b"GET_CAM_CAL\n")
        ser.flush()
        end = time.time() + timeout
        while time.time() < end:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if '"type":"cam_cal"' in line:
                return json.loads(line[line.find("{"):])
    raise RuntimeError(f"No GET_CAM_CAL reply on {s3_port}")


def set_cam_cal(s3_port: str, focal: float, yaw_deg: float, lx_m: float, ly_m: float) -> dict:
    cmd = f"SET_CAM_CAL {focal:.2f} {yaw_deg:.2f} {lx_m:.4f} {ly_m:.4f}\n".encode("ascii")
    with serial.Serial(s3_port, 115200, timeout=0.1) as ser:
        time.sleep(0.25)
        ser.reset_input_buffer()
        ser.write(cmd)
        ser.flush()
        end = time.time() + 2.0
        while time.time() < end:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if '"type":"cam_cal"' in line:
                return json.loads(line[line.find("{"):])
    raise RuntimeError(f"No SET_CAM_CAL reply on {s3_port}")


def set_msg_interval(m, msgid: int, hz: float):
    interval_us = int(1_000_000.0 / hz)
    m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
        0, msgid, interval_us, 0, 0, 0, 0, 0
    )


def collect_samples(m, duration_s: float, label: str):
    print(f"\n>>> {label} ({duration_s:.0f}s) ...")
    att = None
    rng_m = None
    rng_t = 0.0
    rows = []
    t0 = time.time()
    while time.time() - t0 < duration_s:
        msg = m.recv_match(
            type=["ATTITUDE", "OPTICAL_FLOW", "RANGEFINDER"],
            blocking=True, timeout=0.1
        )
        if not msg:
            continue
        now = time.time()
        mt = msg.get_type()
        if mt == "ATTITUDE":
            att = (now, msg.rollspeed, msg.pitchspeed, msg.yawspeed)
        elif mt == "RANGEFINDER":
            if 0.12 <= msg.distance <= 4.0:
                rng_m = msg.distance
                rng_t = now
        elif mt == "OPTICAL_FLOW" and att is not None:
            if now - att[0] <= 0.10:
                r_val = rng_m if (rng_m is not None and now - rng_t <= 0.60) else None
                rows.append({
                    "t": now - t0,
                    "gx": att[1],  # rollspeed (rad/s)
                    "gy": att[2],  # pitchspeed (rad/s)
                    "gz": att[3],  # yawspeed (rad/s)
                    "fx": msg.flow_rate_x,
                    "fy": msg.flow_rate_y,
                    "q": msg.quality,
                    "rng": r_val,
                })
    print(f"    Collected {len(rows)} time-matched OPTICAL_FLOW samples.")
    return rows


def solve_2x2(a00, a01, a10, a11, b0, b1):
    det = a00 * a11 - a01 * a10
    if abs(det) < 1e-9:
        return None
    return ((a11 * b0 - a01 * b1) / det, (-a10 * b0 + a00 * b1) / det)


def fit_stage1_rotation_scale(rows, cur_focal: float, cur_yaw_deg: float):
    # Filter pure roll/pitch tilt motion (low yaw rate, good quality)
    pts = [
        r for r in rows
        if r["q"] >= 80 and (abs(r["gx"]) + abs(r["gy"])) >= 0.15 and abs(r["gz"]) <= 0.40
    ]
    print(f"\n[Stage 1] Filtered tilt samples: {len(pts)}")
    if len(pts) < 20:
        print("  WARNING: Too few Stage 1 tilt samples (<20); keeping current focal & yaw_deg.")
        return cur_focal, cur_yaw_deg, False

    # Least-squares fit: flow_xy = M @ gyro_rp (2x2 matrix)
    sxx = sum(p["gx"] * p["gx"] for p in pts)
    sxy = sum(p["gx"] * p["gy"] for p in pts)
    syy = sum(p["gy"] * p["gy"] for p in pts)

    r0 = solve_2x2(
        sxx, sxy, sxy, syy,
        sum(p["fx"] * p["gx"] for p in pts),
        sum(p["fx"] * p["gy"] for p in pts),
    )
    r1 = solve_2x2(
        sxx, sxy, sxy, syy,
        sum(p["fy"] * p["gx"] for p in pts),
        sum(p["fy"] * p["gy"] for p in pts),
    )
    if r0 is None or r1 is None:
        print("  WARNING: Singular matrix in Stage 1; move BOTH Roll and Pitch.")
        return cur_focal, cur_yaw_deg, False

    m00, m01 = r0
    m10, m11 = r1
    # Compute R^2
    fx_mean = sum(p["fx"] for p in pts) / len(pts)
    fy_mean = sum(p["fy"] for p in pts) / len(pts)
    ss_tot = sum((p["fx"] - fx_mean) ** 2 + (p["fy"] - fy_mean) ** 2 for p in pts)
    ss_res = sum(
        (p["fx"] - (m00 * p["gx"] + m01 * p["gy"])) ** 2
        + (p["fy"] - (m10 * p["gx"] + m11 * p["gy"])) ** 2
        for p in pts
    )
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 1e-9 else 0.0

    # ArduPilot optical flow sign: flow_x tracks +rollspeed, flow_y tracks +pitchspeed
    # Scale magnitude = mean column norm of M
    sx = math.hypot(m00, m10)
    sy = math.hypot(m01, m11)
    scale = 0.5 * (sx + sy)
    d_yaw_rad = math.atan2(m01 - m10, m00 + m11)
    d_yaw_deg = math.degrees(d_yaw_rad)

    new_focal = max(40.0, min(300.0, cur_focal * scale))
    new_yaw_deg = max(-45.0, min(45.0, cur_yaw_deg + d_yaw_deg))
    print(f"  M = [[{m00:+.3f}, {m01:+.3f}], [{m10:+.3f}, {m11:+.3f}]]  R^2={r2:.3f}")
    print(f"  Scale ratio={scale:.3f} (sx={sx:.3f}, sy={sy:.3f}) -> focal: {cur_focal:.2f} -> {new_focal:.2f} px")
    print(f"  Residual yaw={d_yaw_deg:+.2f} deg -> yaw_deg: {cur_yaw_deg:+.2f} -> {new_yaw_deg:+.2f} deg")
    return new_focal, new_yaw_deg, (r2 >= 0.40 and 0.6 <= scale <= 1.6)


def fit_stage2_lever_arm(rows, cur_lx: float, cur_ly: float, scale_factor: float = 1.0):
    pts = [
        r for r in rows
        if r["q"] >= 80 and r["rng"] is not None and r["rng"] >= 0.18
        and abs(r["gz"]) >= 0.35 and abs(r["gx"]) <= 0.25 and abs(r["gy"]) <= 0.25
    ]
    print(f"\n[Stage 2] Filtered yaw+LiDAR samples: {len(pts)}")
    if len(pts) < 15:
        print("  WARNING: Too few Stage 2 yaw samples (<15); keeping current lever arm.")
        return cur_lx, cur_ly, False

    rngs = [p["rng"] for p in pts]
    us = [p["gz"] / p["rng"] for p in pts]
    uu = sum(u * u for u in us)
    if uu < 1e-6:
        print("  WARNING: Insufficient yaw/LiDAR excitation.")
        return cur_lx, cur_ly, False

    # Compensate flow_rate by scale_factor so lever-arm reflects true physical meters
    inv_s = 1.0 / max(0.5, min(2.0, scale_factor))
    kx = sum((p["fx"] * inv_s) * u for p, u in zip(pts, us)) / uu
    ky = sum((p["fy"] * inv_s) * u for p, u in zip(pts, us)) / uu

    new_lx = max(-0.20, min(0.20, cur_lx - kx))
    new_ly = max(-0.20, min(0.20, cur_ly - ky))
    print(f"  LiDAR height range: {min(rngs):.2f}..{max(rngs):.2f} m")
    print(f"  Residual slope (flow/(gz/h)): kx={kx:+.4f} m, ky={ky:+.4f} m")
    print(f"  Lever arm: lx {cur_lx:+.4f} -> {new_lx:+.4f} m | ly {cur_ly:+.4f} -> {new_ly:+.4f} m")
    return new_lx, new_ly, True


def main():
    ap = argparse.ArgumentParser(description="Live LiDAR-coupled optical flow calibration")
    ap.add_argument("--fc", default="COM19", help="ArduCopter FC COM port")
    ap.add_argument("--s3", default="COM14", help="ESP32-S3 COM port")
    ap.add_argument("--stage1-sec", type=float, default=8.0, help="Roll/Pitch tilt stage duration (s)")
    ap.add_argument("--stage2-sec", type=float, default=10.0, help="Yaw + LiDAR height stage duration (s)")
    ap.add_argument("--apply", action="store_true", help="Write calibrated values to S3 NVS")
    args = ap.parse_args()

    cur = read_cam_cal(args.s3)
    print(f"Current S3 ({args.s3}) cam_cal: {json.dumps(cur)}")
    cur_focal = float(cur["focal"])
    cur_yaw = float(cur["yaw_deg"])
    cur_lx = float(cur["lx_m"])
    cur_ly = float(cur["ly_m"])

    m = mavutil.mavlink_connection(args.fc, baud=115200)
    try:
        hb = m.wait_heartbeat(timeout=6)
        if not hb:
            raise RuntimeError(f"No heartbeat on {args.fc}")
        armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        if armed:
            raise RuntimeError("SAFETY ABORT: Flight controller is ARMED!")
        set_msg_interval(m, mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 50.0)
        set_msg_interval(m, mavutil.mavlink.MAVLINK_MSG_ID_OPTICAL_FLOW, 50.0)
        set_msg_interval(m, mavutil.mavlink.MAVLINK_MSG_ID_RANGEFINDER, 30.0)

        s1_rows = collect_samples(m, args.stage1_sec, "STAGE 1: Gently tilt Roll (L/R) and Pitch (F/B) over textured floor")
        s2_rows = collect_samples(m, args.stage2_sec, "STAGE 2: Rotate Yaw (CW & CCW) while slowly varying height 0.3..0.8 m")
    finally:
        m.close()

    new_focal, new_yaw, ok1 = fit_stage1_rotation_scale(s1_rows, cur_focal, cur_yaw)
    scale_ratio = (new_focal / cur_focal) if ok1 else 1.0
    new_lx, new_ly, ok2 = fit_stage2_lever_arm(s2_rows, cur_lx, cur_ly, scale_ratio)

    print(f"\nRecommended command:")
    print(f"  SET_CAM_CAL {new_focal:.2f} {new_yaw:.2f} {new_lx:.4f} {new_ly:.4f}")

    if args.apply and (ok1 or ok2):
        rb = set_cam_cal(args.s3, new_focal, new_yaw, new_lx, new_ly)
        print(f"APPLIED & SAVED TO NVS ({args.s3}): {json.dumps(rb)}")
    elif args.apply:
        print("NOT APPLIED: Neither stage produced enough reliable samples.")


if __name__ == "__main__":
    main()
