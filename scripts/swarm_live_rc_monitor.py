#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
三機 (A/B/C) 飛控 + S3 即時遙控與飛行模式監控看板
- 100% 唯讀：絕不解鎖馬達、絕不改寫參數、絕不重啟飛控、絕不重置 ESP32-S3 (dtr=False, rts=False)
- 嚴格依硬體序號 (HWID) 綁定：
    A 機 (右後, NODE 5): FC COM16 (310054001151333139383538) + S3 COM10 (10:B4:1D:E9:11:B8)
    B 機 (左後, NODE 6): FC COM17 (380052001551333139383538) + S3 COM22 (10:B4:1D:E9:11:90)
    C 機 (正前, NODE 7): FC COM19 (3B0027000351333530363639) + S3 COM14 (10:B4:1D:E9:10:AC)
- 支援 WebSocket 10 Hz 即時更新與自動重連
"""

import argparse
import asyncio
import json
import math
import socket
import threading
import time
from typing import Dict, List, Optional, Set

import serial
import serial.tools.list_ports
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, JSONResponse
from pymavlink import mavutil

MODE_NAMES = {
    0: "STABILIZE",
    2: "ALT_HOLD",
    3: "AUTO",
    4: "GUIDED",
    5: "LOITER",
    6: "RTL",
    9: "LAND",
    16: "POSHOLD",
    21: "FLOWHOLD",
}

DRONES = {
    "A": {
        "label": "A 機（右後 / NODE 5 / RC 接收）",
        "fc_hwid": "310054001151333139383538",
        "s3_hwid": "10:B4:1D:E9:11:B8",
        "fallback_fc": "COM16",
        "fallback_s3": "COM10",
    },
    "B": {
        "label": "B 機（左後 / NODE 6 / 跟隨）",
        "fc_hwid": "380052001551333139383538",
        "s3_hwid": "10:B4:1D:E9:11:90",
        "fallback_fc": "COM17",
        "fallback_s3": "COM22",
    },
    "C": {
        "label": "C 機（正前 / NODE 7 / 燈號）",
        "fc_hwid": "3B0027000351333530363639",
        "s3_hwid": "10:B4:1D:E9:10:AC",
        "fallback_fc": "COM19",
        "fallback_s3": "COM14",
    },
}

CH_LABELS = [
    ("CH1", "橫滾 Roll", 1510),
    ("CH2", "俯仰 Pitch", 1505),
    ("CH3", "油門 Thr", 1515),
    ("CH4", "偏航 Yaw", 1515),
    ("CH5", "模式 LAND/ALT/LOIT", 1515),
    ("CH6", "SWC 自轉/停/公轉", 1515),
    ("CH7", "馬達急停 E-Stop", 965),
    ("CH8", "VR 三角縮放", 1515),
]


def detect_lan_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


def find_port_by_hwid(substr: str) -> Optional[str]:
    for p in serial.tools.list_ports.comports():
        if p.hwid and substr.upper() in p.hwid.upper():
            return p.device
    return None


def ch6_zone_text(pwm: int) -> str:
    if pwm <= 0:
        return "無訊號"
    if pwm > 1700:
        return "第 3 段：固定機頭公轉 (+0.20 rad/s)"
    if pwm >= 1300:
        return "第 2 段：停轉 / 原地"
    return "第 1 段：自轉 (允許 CH4)"


def ch8_to_length(pwm: int) -> Optional[float]:
    if pwm < 800 or pwm > 2200:
        return None
    u = max(0.0, min(1.0, (float(pwm) - 965.0) / 1100.0))
    return round(0.95 + u * 0.85, 2)


class LiveMonitorState:
    def __init__(self):
        self.lock = threading.Lock()
        self.drones: Dict[str, dict] = {}
        for role, meta in DRONES.items():
            self.drones[role] = {
                "role": role,
                "label": meta["label"],
                "fc": {
                    "online": False,
                    "port": meta["fallback_fc"],
                    "last_ts": 0.0,
                    "sysid": None,
                    "mode_id": None,
                    "mode": "離線",
                    "armed": False,
                    "batt_v": None,
                    "prearm_bit": False,
                    "ekf": None,
                    "att_r": None,
                    "att_p": None,
                    "att_y": None,
                    "ahrs2_r": None,
                    "ahrs2_p": None,
                    "rng_m": None,
                    "rc8": [0] * 8,
                    "chancount": 0,
                    "err": None,
                    "texts": [],
                },
                "s3": {
                    "online": False,
                    "port": meta["fallback_s3"],
                    "last_ts": 0.0,
                    "cam": "離線",
                    "cam_pid": None,
                    "qual": 0,
                    "focal": None,
                    "temp_c": None,
                    "uwb_ok": False,
                    "ant_delay": None,
                    "uwb_sck": None,
                    "uwb_trim": None,
                    "vrb_en": None,
                    "L_t": None,
                    "omega": None,
                    "arm_mask": None,
                    "prearm": False,
                    "rc_ovr_tx": 0,
                    "rc_cnt": 0,
                    "s3_rc8": [0] * 8,
                    "ab": None,
                    "ac": None,
                    "bc": None,
                    "tri_ok": False,
                    "err": None,
                },
            }

    def snapshot(self) -> dict:
        now = time.time()
        with self.lock:
            out_drones = {}
            modes = []
            ch6_vals = []
            ch7_vals = []
            ch8_vals = []
            tri = {"ab": None, "ac": None, "bc": None, "tri_ok": False}
            for role in ("A", "B", "C"):
                d = json.loads(json.dumps(self.drones[role]))
                d["fc"]["online"] = (now - d["fc"]["last_ts"]) <= 2.5
                d["s3"]["online"] = (now - d["s3"]["last_ts"]) <= 3.0
                if not d["fc"]["online"]:
                    d["fc"]["mode"] = "離線"
                else:
                    modes.append(d["fc"]["mode"])
                    rc8 = d["fc"]["rc8"]
                    if len(rc8) == 8 and rc8[5] > 0:
                        ch6_vals.append(rc8[5])
                    if len(rc8) == 8 and rc8[6] > 0:
                        ch7_vals.append(rc8[6])
                    if len(rc8) == 8 and rc8[7] > 0:
                        ch8_vals.append(rc8[7])
                s3 = d["s3"]
                if s3["online"]:
                    if s3["ab"] is not None and tri["ab"] is None:
                        tri["ab"] = s3["ab"]
                    if s3["ac"] is not None and tri["ac"] is None:
                        tri["ac"] = s3["ac"]
                    if s3["bc"] is not None and tri["bc"] is None:
                        tri["bc"] = s3["bc"]
                    if s3["tri_ok"]:
                        tri["tri_ok"] = True
                out_drones[role] = d

            # Delta highlight vs A
            a_rc = out_drones["A"]["fc"]["rc8"]
            for role in ("A", "B", "C"):
                rc = out_drones[role]["fc"]["rc8"]
                deltas = []
                for i in range(8):
                    if a_rc[i] > 0 and rc[i] > 0:
                        deltas.append(rc[i] - a_rc[i])
                    else:
                        deltas.append(None)
                out_drones[role]["fc"]["rc_delta_vs_a"] = deltas

            mode_sync = len(modes) == 3 and len(set(modes)) == 1
            ref_ch6 = out_drones["A"]["fc"]["rc8"][5] if out_drones["A"]["fc"]["online"] else (ch6_vals[0] if ch6_vals else 0)
            ref_ch7 = out_drones["A"]["fc"]["rc8"][6] if out_drones["A"]["fc"]["online"] else (ch7_vals[0] if ch7_vals else 0)
            ref_ch8 = out_drones["A"]["fc"]["rc8"][7] if out_drones["A"]["fc"]["online"] else (ch8_vals[0] if ch8_vals else 0)

            return {
                "ts": round(now, 2),
                "summary": {
                    "fc_online": sum(1 for r in ("A", "B", "C") if out_drones[r]["fc"]["online"]),
                    "s3_online": sum(1 for r in ("A", "B", "C") if out_drones[r]["s3"]["online"]),
                    "mode_sync": mode_sync,
                    "common_mode": modes[0] if mode_sync else None,
                    "modes": {r: out_drones[r]["fc"]["mode"] for r in ("A", "B", "C")},
                    "ch6_pwm": ref_ch6,
                    "ch6_text": ch6_zone_text(ref_ch6),
                    "ch6_sync": len(ch6_vals) == 3 and (max(ch6_vals) - min(ch6_vals) <= 30),
                    "ch7_pwm": ref_ch7,
                    "estop_active": ref_ch7 >= 1700,
                    "ch7_sync": len(ch7_vals) == 3 and (max(ch7_vals) - min(ch7_vals) <= 30),
                    "ch8_pwm": ref_ch8,
                    "ch8_target_L": ch8_to_length(ref_ch8),
                    "ch8_sync": len(ch8_vals) == 3 and (max(ch8_vals) - min(ch8_vals) <= 30),
                    "vrb_en_a": out_drones["A"]["s3"]["vrb_en"],
                    "uwb_trim_any": any(bool(out_drones[r]["s3"]["uwb_trim"]) for r in ("A", "B", "C") if out_drones[r]["s3"]["online"]),
                    "tri": tri,
                },
                "drones": out_drones,
            }


STATE = LiveMonitorState()
STOP_EVENT = threading.Event()


def fc_worker(role: str, meta: dict):
    m = None
    last_req_ts = 0.0
    while not STOP_EVENT.is_set():
        port = find_port_by_hwid(meta["fc_hwid"])
        if not port:
            with STATE.lock:
                STATE.drones[role]["fc"]["err"] = "未偵測到飛控 USB"
            time.sleep(1.0)
            continue
        try:
            m = mavutil.mavlink_connection(port, baud=115200)
            with STATE.lock:
                STATE.drones[role]["fc"]["port"] = port
                STATE.drones[role]["fc"]["err"] = None
            sysid = None
            last_req_ts = 0.0
            while not STOP_EVENT.is_set():
                msg = m.recv_match(blocking=True, timeout=0.25)
                now = time.time()
                if msg is None:
                    if sysid and (now - last_req_ts > 5.0):
                        last_req_ts = now
                        for mid in (1, 30, 65, 132, 178, 193):
                            m.mav.command_long_send(sysid, 1, 511, 0, mid, 100000, 0, 0, 0, 0, 0)
                    continue
                tp = msg.get_type()
                if tp == "STATUSTEXT":
                    txt = str(msg.text).strip()
                    with STATE.lock:
                        arr = STATE.drones[role]["fc"]["texts"]
                        arr.append(f"{time.strftime('%H:%M:%S')} {txt}")
                        if len(arr) > 5:
                            del arr[:-5]
                    continue
                if msg.get_srcComponent() != 1:
                    continue
                with STATE.lock:
                    fc = STATE.drones[role]["fc"]
                    fc["last_ts"] = now
                    fc["err"] = None
                    if tp == "HEARTBEAT":
                        sysid = msg.get_srcSystem()
                        fc["sysid"] = sysid
                        fc["mode_id"] = int(msg.custom_mode)
                        fc["mode"] = MODE_NAMES.get(int(msg.custom_mode), f"MODE_{msg.custom_mode}")
                        fc["armed"] = bool(msg.base_mode & 0x80)
                    elif tp == "SYS_STATUS":
                        fc["batt_v"] = round(msg.voltage_battery / 1000.0, 3)
                        fc["prearm_bit"] = bool(msg.onboard_control_sensors_health & 0x10000000)
                    elif tp == "EKF_STATUS_REPORT":
                        fc["ekf"] = int(msg.flags)
                    elif tp == "ATTITUDE":
                        fc["att_r"] = round(math.degrees(msg.roll), 1)
                        fc["att_p"] = round(math.degrees(msg.pitch), 1)
                        fc["att_y"] = round(math.degrees(msg.yaw), 1)
                    elif tp == "AHRS2":
                        fc["ahrs2_r"] = round(math.degrees(msg.roll), 1)
                        fc["ahrs2_p"] = round(math.degrees(msg.pitch), 1)
                    elif tp == "DISTANCE_SENSOR":
                        fc["rng_m"] = round(msg.current_distance / 100.0, 3)
                    elif tp == "RC_CHANNELS":
                        fc["rc8"] = [
                            int(msg.chan1_raw), int(msg.chan2_raw),
                            int(msg.chan3_raw), int(msg.chan4_raw),
                            int(msg.chan5_raw), int(msg.chan6_raw),
                            int(msg.chan7_raw), int(msg.chan8_raw),
                        ]
                        fc["chancount"] = int(msg.chancount)
                if sysid and (now - last_req_ts > 5.0):
                    last_req_ts = now
                    for mid in (1, 30, 65, 132, 178, 193):
                        m.mav.command_long_send(sysid, 1, 511, 0, mid, 100000, 0, 0, 0, 0, 0)
        except Exception as e:
            with STATE.lock:
                STATE.drones[role]["fc"]["err"] = str(e)
            time.sleep(1.0)
        finally:
            if m is not None:
                try:
                    m.close()
                except Exception:
                    pass
                m = None


def s3_worker(role: str, meta: dict):
    cmds = (b"STATUS\n", b"VRB_STATUS\n", b"UWB_TRI\n")
    while not STOP_EVENT.is_set():
        port = find_port_by_hwid(meta["s3_hwid"])
        if not port:
            with STATE.lock:
                STATE.drones[role]["s3"]["err"] = "未偵測到 S3 USB"
            time.sleep(1.0)
            continue
        ser = None
        try:
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = 115200
            ser.timeout = 0.15
            ser.dtr = False
            ser.rts = False
            ser.open()
            with STATE.lock:
                STATE.drones[role]["s3"]["port"] = port
                STATE.drones[role]["s3"]["err"] = None
            buf = bytearray()
            last_poll = 0.0
            step = 0
            while not STOP_EVENT.is_set():
                now = time.time()
                if now - last_poll >= 0.35:
                    last_poll = now
                    try:
                        ser.write(cmds[step % len(cmds)])
                    except Exception:
                        break
                    step += 1
                chunk = ser.read(1024)
                if not chunk:
                    continue
                buf.extend(chunk)
                if len(buf) > 16384:
                    del buf[:-4096]
                while b"\n" in buf:
                    raw, _, rest = buf.partition(b"\n")
                    buf = bytearray(rest)
                    line = raw.decode("utf-8", "ignore").strip()
                    idx = line.find("{")
                    if idx < 0:
                        continue
                    try:
                        obj = json.loads(line[idx:])
                    except Exception:
                        continue
                    tp = obj.get("type")
                    with STATE.lock:
                        s3 = STATE.drones[role]["s3"]
                        s3["last_ts"] = time.time()
                        s3["err"] = None
                        if tp == "dual_swarm":
                            s3["cam"] = obj.get("cam")
                            s3["qual"] = obj.get("qual", 0)
                            s3["temp_c"] = obj.get("temp_c")
                            s3["uwb_ok"] = bool(obj.get("uwb_ok"))
                            s3["ant_delay"] = obj.get("ant_delay")
                            s3["uwb_sck"] = obj.get("uwb_sck")
                            s3["rc_ovr_tx"] = obj.get("rc_ovr_tx", 0)
                            s3["rc_cnt"] = obj.get("rc_cnt", 0)
                            if isinstance(obj.get("rc8"), list) and len(obj["rc8"]) == 8:
                                s3["s3_rc8"] = obj["rc8"]
                        elif tp == "vrb_status":
                            s3["vrb_en"] = bool(obj.get("vrb_en"))
                            s3["uwb_trim"] = bool(obj.get("uwb_trim"))
                            s3["cam_pid"] = obj.get("cam_pid")
                            s3["focal"] = obj.get("focal")
                            s3["L_t"] = obj.get("L_t")
                            s3["omega"] = obj.get("omega")
                            s3["arm_mask"] = obj.get("arm_mask")
                            s3["prearm"] = bool(obj.get("prearm"))
                            if obj.get("tri_ok"):
                                s3["tri_ok"] = True
                        elif tp == "uwb_tri":
                            s3["ab"] = obj.get("ab_filt")
                            s3["ac"] = obj.get("ac_filt")
                            s3["bc"] = obj.get("bc_filt")
                            s3["tri_ok"] = bool(obj.get("tri_ok"))
        except Exception as e:
            with STATE.lock:
                STATE.drones[role]["s3"]["err"] = str(e)
            time.sleep(1.0)
        finally:
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>三機 (A/B/C) 即時遙控與模式監控看板</title>
<style>
  :root {
    --bg: #0c1017; --card: #151b26; --border: #263042;
    --text: #e6edf7; --muted: #8b9bb4;
    --green: #16c47f; --red: #ef4444; --amber: #f59e0b; --blue: #38bdf8; --purple: #a78bfa;
  }
  * { box-sizing: border-box; }
  body { margin: 0; font-family: "Microsoft JhengHei", system-ui, sans-serif; background: var(--bg); color: var(--text); padding: 14px; }
  h1 { font-size: 18px; margin: 0 0 10px 0; display: flex; align-items: center; justify-content: space-between; flex-wrap: wrap; gap: 8px; }
  .badge { display: inline-block; padding: 3px 10px; border-radius: 999px; font-size: 12px; font-weight: 700; }
  .ok { background: rgba(22,196,127,.18); color: #5ef0b4; border: 1px solid rgba(22,196,127,.45); }
  .bad { background: rgba(239,68,68,.20); color: #ff9c9c; border: 1px solid rgba(239,68,68,.50); }
  .warn { background: rgba(245,158,11,.18); color: #ffd07a; border: 1px solid rgba(245,158,11,.45); }
  .info { background: rgba(56,189,248,.16); color: #7dd3fc; border: 1px solid rgba(56,189,248,.40); }
  .banner { background: var(--card); border: 2px solid var(--border); border-radius: 12px; padding: 12px 14px; margin-bottom: 12px; display: flex; flex-wrap: wrap; gap: 12px; align-items: center; justify-content: space-between; }
  .banner.sync-ok { border-color: rgba(22,196,127,.6); }
  .banner.sync-bad { border-color: rgba(239,68,68,.75); }
  .banner-main { font-size: 20px; font-weight: 800; }
  .pill-row { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }
  .stat-chip { background: #0f141e; border: 1px solid var(--border); border-radius: 8px; padding: 6px 10px; font-size: 13px; }
  .stat-chip b { color: #fff; }
  .grid { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 12px; }
  @media (max-width: 1020px) { .grid { grid-template-columns: 1fr; } }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 12px; padding: 12px; }
  .card-hd { display: flex; justify-content: space-between; align-items: center; margin-bottom: 8px; }
  .role-title { font-size: 15px; font-weight: 700; }
  .mode-box { border-radius: 10px; padding: 10px; text-align: center; margin-bottom: 10px; font-size: 26px; font-weight: 900; letter-spacing: 1px; border: 1px solid var(--border); background: #0e131c; }
  .mode-LAND { color: #fbbf24; border-color: rgba(245,158,11,.6); background: rgba(245,158,11,.12); }
  .mode-ALT_HOLD { color: #7dd3fc; border-color: rgba(56,189,248,.6); background: rgba(56,189,248,.12); }
  .mode-LOITER { color: #5ef0b4; border-color: rgba(22,196,127,.6); background: rgba(22,196,127,.12); }
  .mode-STABILIZE, .mode-離線 { color: #ff9c9c; border-color: rgba(239,68,68,.65); background: rgba(239,68,68,.12); }
  .ch-row { display: grid; grid-template-columns: 118px 1fr 92px; gap: 6px; align-items: center; margin: 5px 0; font-size: 12px; }
  .ch-bar-bg { height: 10px; background: #0b0f16; border: 1px solid #263042; border-radius: 6px; position: relative; overflow: hidden; }
  .ch-bar-fill { height: 100%; background: var(--blue); border-radius: 6px; transition: width 60ms linear; }
  .ch-bar-fill.estop { background: var(--red); }
  .ch-bar-fill.loiter { background: var(--green); }
  .ch-val { text-align: right; font-family: ui-monospace, Consolas, monospace; font-size: 12px; }
  .delta-bad { color: #ff8e8e; font-weight: 700; }
  .delta-ok { color: #7e90ac; }
  .kv-grid { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 6px; margin-top: 10px; font-size: 12px; }
  .kv { background: #0f141e; border: 1px solid var(--border); border-radius: 7px; padding: 5px 8px; display: flex; justify-content: space-between; }
  .kv span { color: var(--muted); }
  .kv b { font-family: ui-monospace, Consolas, monospace; }
  .logs { margin-top: 8px; font-size: 11px; color: var(--muted); background: #0b0f16; border-radius: 7px; padding: 6px 8px; min-height: 44px; font-family: ui-monospace, Consolas, monospace; white-space: pre-wrap; }
  .foot { margin-top: 10px; font-size: 12px; color: var(--muted); }
</style>
</head>
<body>
<h1>
  <span>三機 (A / B / C) 即時 Futaba T6K 遙控指令與飛行模式監控（純唯讀）</span>
  <span id="conn" class="badge warn">連線中...</span>
</h1>

<div id="banner" class="banner">
  <div>
    <div id="syncTitle" class="banner-main">等待三機資料...</div>
    <div id="syncSub" style="font-size:13px;color:var(--muted);margin-top:3px;"></div>
  </div>
  <div class="pill-row">
    <div class="stat-chip">CH6 公/自轉：<b id="gCh6">--</b></div>
    <div class="stat-chip">CH7 急停：<b id="gCh7">--</b></div>
    <div class="stat-chip">CH8 VR 邊長：<b id="gCh8">--</b></div>
    <div class="stat-chip">UWB 邊長：<b id="gTri">--</b></div>
  </div>
</div>

<div class="grid" id="cards"></div>
<div class="foot">
  提醒：A 機 S3 (NODE 5) 是實體 SBUS 接收與 50 Hz 轉發/VRB 指令廣播節點，目前 <code>vrb_en=false</code>（VRB 公轉閉環尚未啟用，撥 CH6 只會更新 S3 預留目標值、不會在桌上推動飛機）。此頁純唯讀，絕不解鎖馬達。
</div>

<script>
const CH_META = [
  ["CH1", "橫滾 Roll"],
  ["CH2", "俯仰 Pitch"],
  ["CH3", "油門 Thr"],
  ["CH4", "偏航 Yaw"],
  ["CH5", "模式 CH5"],
  ["CH6", "公/自轉 SWC"],
  ["CH7", "急停 E-Stop"],
  ["CH8", "VR 縮放"],
];

function fmt(v, suffix="") {
  return (v === null || v === undefined) ? "--" : `${v}${suffix}`;
}
function pct(pwm) {
  if (!pwm || pwm <= 0) return 0;
  return Math.max(0, Math.min(100, ((pwm - 950) / 1150) * 100));
}

function initCards() {
  const wrap = document.getElementById("cards");
  wrap.innerHTML = ["A", "B", "C"].map(r => `
    <div class="card" id="card-${r}">
      <div class="card-hd">
        <div class="role-title" id="title-${r}">${r} 機</div>
        <div>
          <span class="badge bad" id="fc-badge-${r}">FC 離線</span>
          <span class="badge bad" id="s3-badge-${r}">S3 離線</span>
        </div>
      </div>
      <div class="mode-box mode-離線" id="mode-${r}">離線</div>
      <div style="display:flex;justify-content:space-between;font-size:12px;margin-bottom:8px;">
        <span id="arm-${r}" class="badge info">--</span>
        <span id="batt-${r}" class="stat-chip" style="padding:2px 8px;">電量: --</span>
      </div>
      <div id="chs-${r}">
        ${CH_META.map((m, i) => `
          <div class="ch-row">
            <span>${m[0]} ${m[1]}</span>
            <div class="ch-bar-bg"><div class="ch-bar-fill" id="bar-${r}-${i}" style="width:0%"></div></div>
            <div class="ch-val" id="val-${r}-${i}">--</div>
          </div>
        `).join("")}
      </div>
      <div class="kv-grid">
        <div class="kv"><span>EKF 旗標</span><b id="ekf-${r}">--</b></div>
        <div class="kv"><span>姿態 R/P</span><b id="att-${r}">--</b></div>
        <div class="kv"><span>相機 / 品質</span><b id="cam-${r}">--</b></div>
        <div class="kv"><span>LiDAR 高度</span><b id="rng-${r}">--</b></div>
        <div class="kv"><span>UWB / 延遲</span><b id="uwb-${r}">--</b></div>
        <div class="kv"><span>trim / vrb_en</span><b id="vrb-${r}">--</b></div>
        <div class="kv"><span>焦距 focal</span><b id="foc-${r}">--</b></div>
        <div class="kv"><span>arm_mask</span><b id="msk-${r}">--</b></div>
        <div class="kv"><span>S3 轉發 cnt</span><b id="rco-${r}">--</b></div>
        <div class="kv"><span>溫度 temp</span><b id="tmp-${r}">--</b></div>
      </div>
      <div class="logs" id="log-${r}">尚無 STATUSTEXT</div>
    </div>
  `).join("");
}

function render(data) {
  const s = data.summary;
  const banner = document.getElementById("banner");
  banner.className = "banner " + (s.mode_sync ? "sync-ok" : "sync-bad");
  document.getElementById("syncTitle").textContent = s.mode_sync
    ? `三機模式一致：${s.common_mode}`
    : `模式不一致／有離線：A=${s.modes.A} | B=${s.modes.B} | C=${s.modes.C}`;
  document.getElementById("syncSub").textContent =
    `在線 FC: ${s.fc_online}/3 · S3: ${s.s3_online}/3 · CH6同步: ${s.ch6_sync ? "OK" : "差異"} · CH7同步: ${s.ch7_sync ? "OK" : "差異"} · CH8同步: ${s.ch8_sync ? "OK" : "差異"} · vrb_en(A)=${s.vrb_en_a}`;

  document.getElementById("gCh6").textContent = `${s.ch6_pwm || "--"} µs (${s.ch6_text})`;
  const ch7El = document.getElementById("gCh7");
  ch7El.textContent = s.ch7_pwm ? `${s.ch7_pwm} µs (${s.estop_active ? "急停觸發" : "已解除"})` : "--";
  ch7El.style.color = s.estop_active ? "#ff8e8e" : "#5ef0b4";
  document.getElementById("gCh8").textContent = s.ch8_pwm ? `${s.ch8_pwm} µs → L*=${fmt(s.ch8_target_L, " m")}` : "--";
  document.getElementById("gTri").textContent = `AB=${fmt(s.tri.ab)} AC=${fmt(s.tri.ac)} BC=${fmt(s.tri.bc)}`;

  for (const r of ["A", "B", "C"]) {
    const d = data.drones[r];
    const fc = d.fc, s3 = d.s3;
    document.getElementById(`title-${r}`).textContent = d.label;

    const fcb = document.getElementById(`fc-badge-${r}`);
    fcb.className = "badge " + (fc.online ? "ok" : "bad");
    fcb.textContent = fc.online ? `FC ${fc.port}` : `FC 離線`;

    const s3b = document.getElementById(`s3-badge-${r}`);
    s3b.className = "badge " + (s3.online ? "ok" : "bad");
    s3b.textContent = s3.online ? `S3 ${s3.port}` : `S3 離線`;

    const mb = document.getElementById(`mode-${r}`);
    mb.className = `mode-box mode-${fc.mode}`;
    mb.textContent = fc.mode;

    const arm = document.getElementById(`arm-${r}`);
    arm.className = "badge " + (fc.armed ? "warn" : "info");
    arm.textContent = fc.armed ? "已解鎖 ARMED" : "上鎖 DISARMED";
    document.getElementById(`batt-${r}`).textContent = `電池: ${fc.batt_v !== null ? fc.batt_v.toFixed(3) + " V" : "--"}`;

    for (let i = 0; i < 8; i++) {
      const v = fc.rc8[i] || 0;
      const bar = document.getElementById(`bar-${r}-${i}`);
      bar.style.width = `${pct(v)}%`;
      bar.className = "ch-bar-fill" + ((i === 6 && v >= 1700) ? " estop" : ((i === 4 && v > 1700) ? " loiter" : ""));
      const del = fc.rc_delta_vs_a ? fc.rc_delta_vs_a[i] : null;
      let dHtml = "";
      if (r !== "A" && del !== null && Math.abs(del) > 30) {
        dHtml = ` <span class="delta-bad">(${del > 0 ? "+" : ""}${del})</span>`;
      }
      document.getElementById(`val-${r}-${i}`).innerHTML = (v > 0 ? `${v}` : "--") + dHtml;
    }

    const ekfEl = document.getElementById(`ekf-${r}`);
    ekfEl.textContent = fc.ekf !== null ? `${fc.ekf} (${fc.ekf === 367 ? "OK" : "異常"})` : "--";
    ekfEl.style.color = fc.ekf === 367 ? "#5ef0b4" : (fc.ekf === null ? "#8b9bb4" : "#ff8e8e");

    document.getElementById(`att-${r}`).textContent = (fc.att_r !== null) ? `${fc.att_r}° / ${fc.att_p}°` : "--";
    const camEl = document.getElementById(`cam-${r}`);
    camEl.textContent = s3.online ? `${s3.cam} (${s3.qual})` : "--";
    camEl.style.color = s3.cam === "running" ? "#5ef0b4" : "#ff8e8e";

    document.getElementById(`rng-${r}`).textContent = fc.rng_m !== null ? `${fc.rng_m.toFixed(2)} m` : "--";
    document.getElementById(`uwb-${r}`).textContent = s3.online ? `${s3.uwb_ok ? "OK" : "FAIL"} / ${fmt(s3.ant_delay)}` : "--";
    document.getElementById(`vrb-${r}`).textContent = s3.online ? `${s3.uwb_trim} / ${s3.vrb_en}` : "--";
    document.getElementById(`foc-${r}`).textContent = s3.focal !== null ? `${s3.focal}` : "--";
    document.getElementById(`msk-${r}`).textContent = s3.arm_mask || "--";
    document.getElementById(`rco-${r}`).textContent = s3.online ? `${s3.rc_ovr_tx} / ${s3.rc_cnt}` : "--";
    document.getElementById(`tmp-${r}`).textContent = s3.temp_c !== null ? `${s3.temp_c} °C` : "--";
    document.getElementById(`log-${r}`).textContent = (fc.texts && fc.texts.length) ? fc.texts.join("\n") : (fc.err || "尚無 STATUSTEXT");
  }
}

initCards();
function connectWs() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const ws = new WebSocket(`${proto}://${location.host}/ws`);
  const badge = document.getElementById("conn");
  ws.onopen = () => { badge.className = "badge ok"; badge.textContent = "即時監控中 (10 Hz)"; };
  ws.onmessage = (ev) => { try { render(JSON.parse(ev.data)); } catch(e) {} };
  ws.onclose = () => { badge.className = "badge bad"; badge.textContent = "斷線重連中..."; setTimeout(connectWs, 1000); };
}
connectWs();
</script>
</body>
</html>
"""

app = FastAPI(title="3-Drone Live RC Monitor")


@app.get("/")
async def index():
    return HTMLResponse(HTML_PAGE)


@app.get("/api/state")
async def api_state():
    return JSONResponse(STATE.snapshot())


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    try:
        while True:
            await ws.send_json(STATE.snapshot())
            await asyncio.sleep(0.1)
    except WebSocketDisconnect:
        pass
    except Exception:
        pass


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=8766)
    args = parser.parse_args()

    threads: List[threading.Thread] = []
    for role, meta in DRONES.items():
        t1 = threading.Thread(target=fc_worker, args=(role, meta), daemon=True)
        t2 = threading.Thread(target=s3_worker, args=(role, meta), daemon=True)
        t1.start()
        t2.start()
        threads.extend([t1, t2])

    lan_ip = detect_lan_ip()
    print(f"Live 3-Drone RC Monitor: http://127.0.0.1:{args.port} | LAN: http://{lan_ip}:{args.port}", flush=True)
    try:
        uvicorn.run(app, host="0.0.0.0", port=args.port, log_level="warning")
    finally:
        STOP_EVENT.set()


if __name__ == "__main__":
    main()
