#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
UWB 燒錄工具 (ESP32-C3 / ESP32-S3 + BU01 DW1000)
- 列出所有 USB 序列埠，由使用者選擇（只有一個就直接用）
- 不會自動略過任何埠位
- 埠位被佔用時，顯示是哪個程式佔用並詢問是否關閉
- 自動判斷晶片是 C3 或 S3，選對應韌體
"""

import argparse
import os
import subprocess
import sys
import time

import serial
import serial.tools.list_ports

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(SCRIPT_DIR)
UWB_PIO_DIR = os.path.join(PROJECT_ROOT, "uwb_esp32c3")
HOME = os.path.expanduser("~")
PIO_EXE = os.path.join(HOME, ".platformio", "penv", "Scripts", "pio.exe")
PIO_PYTHON = os.path.join(HOME, ".platformio", "penv", "Scripts", "python.exe")


def find_esptool_py() -> str:
    pkg_root = os.path.join(HOME, ".platformio", "packages")
    if os.path.isdir(pkg_root):
        for entry in sorted(os.listdir(pkg_root), reverse=True):
            if entry.startswith("tool-esptoolpy"):
                cand = os.path.join(pkg_root, entry, "esptool.py")
                if os.path.isfile(cand):
                    return cand
    return ""


def usb_ports():
    return [p for p in serial.tools.list_ports.comports()
            if "BTHENUM" not in (p.hwid or "").upper()]


def port_is_free(dev: str) -> bool:
    try:
        s = serial.Serial(dev, 115200, timeout=0.2)
        s.close()
        return True
    except Exception:
        return False


def python_holders():
    """回傳可能佔用序列埠的 python 程式 (pid, cmdline)，排除自己。"""
    try:
        out = subprocess.run(
            ["powershell", "-NoProfile", "-Command",
             "Get-CimInstance Win32_Process | Where-Object { $_.Name -match 'python|arduino|putty|serial' } | "
             "ForEach-Object { \"$($_.ProcessId)|$($_.CommandLine)\" }"],
            capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=10,
        ).stdout
    except Exception:
        return []
    me = os.getpid()
    res = []
    for line in out.splitlines():
        if "|" not in line:
            continue
        pid_s, cmd = line.split("|", 1)
        try:
            pid = int(pid_s.strip())
        except ValueError:
            continue
        if pid == me or "uwb_flash_c3.py" in cmd:
            continue
        res.append((pid, cmd.strip()))
    return res


def free_port_interactive(dev: str) -> bool:
    if port_is_free(dev):
        return True
    print(f"\n  ⚠️ {dev} 目前被其他程式佔用，無法燒錄。")
    holders = python_holders()
    if holders:
        print("  可能佔用的程式：")
        for i, (pid, cmd) in enumerate(holders, 1):
            print(f"    [{i}] PID {pid}: {cmd[:110]}")
        ans = input("  要關閉哪一個？輸入編號 (a=全部關閉 / Enter=不關閉): ").strip().lower()
        targets = []
        if ans == "a":
            targets = [pid for pid, _ in holders]
        elif ans.isdigit() and 1 <= int(ans) <= len(holders):
            targets = [holders[int(ans) - 1][0]]
        for pid in targets:
            subprocess.run(["taskkill", "/PID", str(pid), "/F"], capture_output=True)
            print(f"    已關閉 PID {pid}")
        time.sleep(1.0)
    else:
        input("  請先關閉 Arduino 序列埠監控視窗等佔用程式，然後按 Enter 重試...")
    return port_is_free(dev)


def detect_chip(dev: str) -> str:
    esptool_py = find_esptool_py()
    if not esptool_py:
        return ""
    try:
        r = subprocess.run([PIO_PYTHON, esptool_py, "--port", dev, "chip_id"],
                           capture_output=True, text=True, encoding="utf-8",
                           errors="replace", timeout=15)
        out = (r.stdout or "") + (r.stderr or "")
    except subprocess.TimeoutExpired:
        return ""
    for chip in ("ESP32-C3", "ESP32-S3"):
        if chip in out:
            return chip
    return ""


def choose_port(explicit: str) -> str:
    if explicit:
        return explicit
    while True:
        ports = usb_ports()
        if not ports:
            print("  ⏳ 沒看到任何 USB 序列埠，請把板子插上電腦... (每 1.5 秒重新偵測)")
            time.sleep(1.5)
            continue
        if len(ports) == 1:
            p = ports[0]
            print(f"  🎯 使用 {p.device} ({p.description})")
            return p.device
        print("\n  偵測到以下 USB 序列埠：")
        for i, p in enumerate(ports, 1):
            busy = "" if port_is_free(p.device) else "  (目前被佔用)"
            print(f"    [{i}] {p.device}  {p.description}  SN={p.serial_number}{busy}")
        ans = input("  請輸入要燒錄的編號 (Enter=重新掃描): ").strip()
        if ans.isdigit() and 1 <= int(ans) <= len(ports):
            return ports[int(ans) - 1].device


def verify_boot(dev: str, wait_sec: float = 5.0):
    print(f"\n[自檢] 讀取 {dev} 開機訊息，檢查 BU01 (DW1000)...")
    deadline = time.time() + wait_sec
    got_any, ok = False, False
    while time.time() < deadline and not ok:
        try:
            with serial.Serial(dev, 115200, timeout=0.4) as ser:
                while time.time() < deadline:
                    line = ser.readline().decode("utf-8", errors="replace").strip()
                    if not line:
                        continue
                    got_any = True
                    print("  收到:", line)
                    if '"chip_ok":true' in line or "DECA" in line:
                        ok = True
                        break
        except Exception:
            time.sleep(0.4)
    print("-" * 60)
    if ok:
        print("  ✅ 讀到 BU01 (DECA DW1000)，焊接與 SPI 正常！")
    elif got_any:
        print("  ⚠️ 程式有在跑，但沒讀到 DECA。請檢查 3V3(5/6/7)、GND、RST=GPIO3、CLK=4、MISO=5、MOSI=6、CS=7。")
    else:
        print("  ℹ️ 沒收到開機訊息（重開機後埠號可能改變），可直接開上位機確認。")
    print("-" * 60)


def main():
    ap = argparse.ArgumentParser(description="UWB Flasher (ESP32-C3 / S3)")
    ap.add_argument("--role", choices=["anchor", "tag"], required=True)
    ap.add_argument("--port", default="")
    args = ap.parse_args()

    role_tw = "主機 Anchor (插電腦)" if args.role == "anchor" else "從機 Tag (插行動電源)"
    print("=" * 60)
    print(f"  UWB 燒錄工具 — 目標：{role_tw}")
    print("=" * 60)

    dev = choose_port(args.port.strip())
    if not free_port_interactive(dev):
        print(f"\n❌ {dev} 仍被佔用，請關閉佔用程式後再執行一次。")
        sys.exit(2)

    chip = detect_chip(dev)
    if not chip:
        print("\n  沒偵測到晶片型號（可能沒進燒錄模式）。請按住 BOOT 不放、點一下 RST 再放開，然後按 Enter 重試。")
        input()
        chip = detect_chip(dev)
    if chip == "ESP32-S3":
        env = "uwb_anchor_s3" if args.role == "anchor" else "uwb_tag_s3"
    else:
        env = "uwb_anchor" if args.role == "anchor" else "uwb_tag"
    print(f"\n  晶片：{chip or '未知(以 C3 處理)'}  → 韌體環境：{env}")

    print(f"\n[燒錄中] {env} → {dev}，請勿拔線...\n")
    r = subprocess.run([PIO_EXE, "run", "-d", UWB_PIO_DIR, "-e", env,
                        "-t", "upload", "--upload-port", dev])
    if r.returncode != 0:
        print("\n❌ 燒錄失敗。請按住 BOOT 不放、點一下 RST 放開後再執行一次。")
        sys.exit(r.returncode)

    print(f"\n🎉 {role_tw} 燒錄成功！")
    time.sleep(1.5)
    verify_boot(dev)
    if args.role == "tag":
        print("\n👉 下一步：拔下這顆改插行動電源，再插另一顆執行 2_燒錄UWB主機_Anchor.bat")
    else:
        print("\n👉 下一步：保持插在電腦上，執行 3_啟動UWB_3D空間上位機.bat")


if __name__ == "__main__":
    main()
