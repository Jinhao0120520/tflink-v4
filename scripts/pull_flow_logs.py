#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Pull flight optical-flow CSV logs from XIAO ESP32-S3 (LittleFS) over USB CDC.
Supports auto-detecting MAC 10:B4:1D:E9:11:B8 or explicit --port COMxx.
"""

import argparse
import os
import sys
import time

import serial
import serial.tools.list_ports

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(SCRIPT_DIR)
DEFAULT_OUT_DIR = os.path.join(PROJECT_ROOT, "flow_logs")
DEFAULT_MAC = "10:B4:1D:E9:11:B8"


def find_port(explicit_port: str, target_mac: str) -> str:
    if explicit_port:
        return explicit_port
    mac_norm = target_mac.upper().replace("-", ":")
    candidates = []
    for p in serial.tools.list_ports.comports():
        hwid = (p.hwid or "").upper()
        if "BTHENUM" in hwid:
            continue
        ser_num = (p.serial_number or "").upper()
        if mac_norm and mac_norm in (ser_num or hwid):
            return p.device
        if "303A:1001" in hwid:
            candidates.append(p.device)
    if len(candidates) == 1:
        return candidates[0]
    if candidates:
        print("偵測到多個 ESP32-S3 USB 埠，請用 --port 指定：", ", ".join(candidates))
    return ""


def open_passive(port: str) -> serial.Serial:
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.4
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def send_and_collect(ser: serial.Serial, cmd: str, begin_marker: str, end_marker: str, timeout_s: float = 12.0):
    ser.reset_input_buffer()
    ser.write((cmd + "\n").encode("ascii"))
    ser.flush()
    lines = []
    in_block = False
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
        if line.startswith(begin_marker):
            in_block = True
            lines.clear()
            continue
        if line.startswith(end_marker):
            return lines
        if in_block:
            lines.append(line)
    return lines if in_block else None


def summarize_csv(csv_path: str):
    rows = 0
    sent_ok = 0
    armed_rows = 0
    qual_sum = 0.0
    t_first = None
    t_last = None
    with open(csv_path, "r", encoding="utf-8", errors="replace") as f:
        header = f.readline()
        for line in f:
            parts = line.strip().split(",")
            if len(parts) < 9:
                continue
            try:
                t_ms = int(parts[0])
                armed = int(parts[1])
                qual = float(parts[5])
                sent = int(parts[8])
            except ValueError:
                continue
            rows += 1
            if t_first is None:
                t_first = t_ms
            t_last = t_ms
            qual_sum += qual
            sent_ok += 1 if sent else 0
            armed_rows += 1 if armed else 0
    dur_s = ((t_last - t_first) / 1000.0) if (t_first is not None and t_last is not None and t_last >= t_first) else 0.0
    mean_q = (qual_sum / rows) if rows > 0 else 0.0
    return rows, dur_s, mean_q, sent_ok, armed_rows


def main():
    ap = argparse.ArgumentParser(description="Pull LittleFS Optical Flow CSV logs from ESP32-S3")
    ap.add_argument("--port", default="", help="COM port (default: auto-detect MAC 10:B4:1D:E9:11:B8)")
    ap.add_argument("--out-dir", default=DEFAULT_OUT_DIR, help="Output folder for downloaded CSV files")
    ap.add_argument("--clear", action="store_true", help="Clear all logs on ESP32-S3 after downloading")
    args = ap.parse_args()

    port = find_port(args.port.strip(), DEFAULT_MAC)
    if not port:
        print("❌ 找不到 ESP32-S3 光流板，請插上 USB 或用 --port COMxx 指定。")
        sys.exit(1)

    os.makedirs(args.out_dir, exist_ok=True)
    print(f"📡 連線 {port} 讀取 LittleFS Log 清單...")

    with open_passive(port) as ser:
        time.sleep(0.3)
        listing = send_and_collect(ser, "LOGS", "---LOGS_BEGIN---", "---LOGS_END---", timeout_s=6.0)
        if listing is None:
            print("❌ 未收到 LOGS 回應（請確認已燒錄 flow_flight_logger 韌體且未被其他程式佔用）。")
            sys.exit(2)

        files = []
        for item in listing:
            if "," not in item:
                continue
            name, size_s = item.split(",", 1)
            name = name.strip()
            try:
                size_b = int(size_s.strip())
            except ValueError:
                size_b = 0
            if name.startswith("/flow_"):
                files.append((name, size_b))

        if not files:
            print("ℹ️ 板子上目前沒有 /flow_*.csv 紀錄檔。")
            return

        print(f"找到 {len(files)} 個紀錄檔，開始下載到: {args.out_dir}")
        for remote_name, size_b in files:
            local_name = remote_name.lstrip("/")
            local_path = os.path.join(args.out_dir, local_name)
            timeout_s = max(10.0, size_b / 4000.0 + 5.0)
            content_lines = send_and_collect(
                ser,
                f"DUMP {remote_name}",
                f"---DUMP_BEGIN {remote_name}---",
                f"---DUMP_END {remote_name}---",
                timeout_s=timeout_s,
            )
            if content_lines is None:
                print(f"  ⚠️ 下載逾時: {remote_name}")
                continue
            with open(local_path, "w", encoding="utf-8", newline="\n") as out_f:
                for ln in content_lines:
                    if ln:
                        out_f.write(ln + "\n")

            rows, dur_s, mean_q, sent_ok, armed_rows = summarize_csv(local_path)
            print(f"  ✅ {local_name} ({size_b} B) -> {rows} 筆 | 時長 {dur_s:.1f}s | 平均品質 {mean_q:.1f} | 送至FC {sent_ok} 筆 | 解鎖筆數 {armed_rows}")

        if args.clear:
            ser.write(b"CLEAR\n")
            ser.flush()
            time.sleep(0.5)
            print("🧹 已清除 ESP32-S3 上的舊 Log。")


if __name__ == "__main__":
    main()
