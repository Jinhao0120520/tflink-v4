#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
UWB 3D 空間即時測距上位機 (ESP32-C3 + B&T BU01 DW1000)
自動連接電腦上的 UWB 主機 (Anchor) USB 序列埠，並在瀏覽器開啟 60FPS 互動式 3D 空間視覺化介面。
"""

import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import re
import threading
import time
import webbrowser

import serial
import serial.tools.list_ports

# 已知專案內 XIAO ESP32-S3 的序號，自動模式下不主動干擾它們
KNOWN_NON_UWB_SERIALS = set()

RE_PLAIN_AVG = re.compile(r"平均距離:\s*([0-9]+(?:\.[0-9]+)?)")
RE_PLAIN_RAW = re.compile(r"單次:\s*([0-9]+(?:\.[0-9]+)?)")


class UwbState:
    def __init__(self):
        self.lock = threading.Lock()
        self.target_port = "AUTO"
        self.active_port = ""
        self.connected = False
        self.status_text = "正在自動搜尋 UWB 主機 (Anchor)..."
        self.chip_ok = False
        self.dev_id = ""
        self.seq = 0
        self.raw_m = 0.0
        self.avg_m = 0.0
        self.offset_m = 0.0
        self.baseline_m = None
        self.min_m = None
        self.max_m = None
        self.rssi = None
        self.fp = None
        self.speed_mps = 0.0
        self.hz = 0.0
        self.last_rx_mono = 0.0
        self.last_hb_mono = 0.0
        self.demo_mode = False
        self.rx_timestamps = deque(maxlen=30)
        self.history = deque(maxlen=240)  # (rel_sec, cal_m, raw_m)
        self.last_lines = deque(maxlen=12)
        self.start_mono = time.monotonic()
        self._source = None
        self._device_ms = None
        self._sample_time = 0.0
        self.last_rejected_mono = 0.0

    def add_log(self, line: str):
        with self.lock:
            self.last_lines.append(f"[{time.strftime('%H:%M:%S')}] {line[:140]}")

    def update_measurement(self, raw_m: float, avg_m: float, rssi=None, fp=None, seq=None,
                           t_ms=None, boot=None, speed_mps=None):
        now = time.monotonic()
        if not all(math.isfinite(float(v)) for v in (raw_m, avg_m)):
            return False
        if t_ms is not None and (type(t_ms) is not int or not 0 <= t_ms <= 0xffffffff):
            return False
        with self.lock:
            source = (self.active_port, boot, t_ms is not None)
            dt = None
            if self._source != source:
                self._source = source
                self.rx_timestamps.clear()
                self.hz = self.speed_mps = 0.0
                self._sample_time = 0.0
            elif t_ms is not None:
                elapsed_ms = (t_ms - self._device_ms) & 0xffffffff
                if not 0 < elapsed_ms < 0x80000000:
                    return False
                dt = elapsed_ms / 1000.0
            else:
                dt = now - self.last_rx_mono  # legacy firmware and demo
            previous_range = self.avg_m
            self._device_ms = t_ms
            self._sample_time += dt or 0.0
            self.raw_m = max(0.0, float(raw_m))
            self.avg_m = max(0.0, float(avg_m))
            cal_m = max(0.0, self.avg_m + self.offset_m)

            if self.baseline_m is None:
                self.baseline_m = cal_m

            if self.min_m is None or cal_m < self.min_m:
                self.min_m = cal_m
            if self.max_m is None or cal_m > self.max_m:
                self.max_m = cal_m

            if speed_mps is not None and math.isfinite(float(speed_mps)):
                self.speed_mps = float(speed_mps)
            elif dt is not None and dt > 0.02:
                inst_v = (self.avg_m - previous_range) / dt
                self.speed_mps = 0.7 * self.speed_mps + 0.3 * inst_v

            if rssi is not None:
                self.rssi = float(rssi)
            if fp is not None:
                self.fp = float(fp)
            if seq is not None:
                self.seq = int(seq)
            else:
                self.seq += 1

            self.last_rx_mono = now
            self.last_hb_mono = now
            self.chip_ok = True
            self.rx_timestamps.append(self._sample_time)
            if len(self.rx_timestamps) >= 2:
                span = self.rx_timestamps[-1] - self.rx_timestamps[0]
                if span > 0.05:
                    self.hz = (len(self.rx_timestamps) - 1) / span

            self.history.append((round(now - self.start_mono, 2), round(cal_m, 3), round(self.raw_m, 3)))
            return True

    def snapshot(self, ports_list):
        now = time.monotonic()
        with self.lock:
            cal_m = max(0.0, self.avg_m + self.offset_m)
            age_ms = int((now - self.last_rx_mono) * 1000) if self.last_rx_mono > 0 else -1
            if age_ms > 2000:
                hz_val = 0.0
                speed_val = 0.0
            else:
                hz_val = round(self.hz, 1)
                speed_val = round(self.speed_mps, 2)

            delta_m = round(cal_m - self.baseline_m, 3) if self.baseline_m is not None else 0.0
            return {
                "target_port": self.target_port,
                "active_port": self.active_port,
                "connected": self.connected,
                "demo_mode": self.demo_mode,
                "status_text": self.status_text,
                "chip_ok": self.chip_ok,
                "dev_id": self.dev_id,
                "seq": self.seq,
                "raw_m": round(self.raw_m, 3),
                "avg_m": round(self.avg_m, 3),
                "cal_m": round(cal_m, 3),
                "offset_m": round(self.offset_m, 3),
                "baseline_m": round(self.baseline_m, 3) if self.baseline_m is not None else 0.0,
                "delta_m": delta_m,
                "min_m": round(self.min_m, 3) if self.min_m is not None else None,
                "max_m": round(self.max_m, 3) if self.max_m is not None else None,
                "rssi": round(self.rssi, 1) if self.rssi is not None else None,
                "fp": round(self.fp, 1) if self.fp is not None else None,
                "speed_mps": speed_val,
                "hz": hz_val,
                "age_ms": age_ms,
                "available_ports": ports_list,
                "history": list(self.history)[-150:],
                "last_lines": list(self.last_lines),
            }


STATE = UwbState()


def list_usb_ports():
    out = []
    for p in serial.tools.list_ports.comports():
        hwid = (p.hwid or "").upper()
        if "BTHENUM" in hwid:
            continue
        ser_num = (p.serial_number or "").upper()
        is_known_s3 = ser_num in KNOWN_NON_UWB_SERIALS
        label = f"{p.device} ({p.description})"
        if is_known_s3:
            label += " [既有 S3]"
        out.append({"device": p.device, "label": label, "is_known_s3": is_known_s3})
    return out


def parse_serial_line(line: str) -> bool:
    line = line.strip()
    if not line:
        return False

    if line.startswith("{") and line.endswith("}"):
        try:
            obj = json.loads(line)
            msg_type = obj.get("type", "")
            if msg_type == "uwb":
                accepted = STATE.update_measurement(
                    raw_m=obj["raw_m"],
                    avg_m=obj.get("avg_m", obj.get("raw_m", 0.0)),
                    rssi=obj.get("rssi"),
                    fp=obj.get("fp"),
                    seq=obj.get("seq"),
                    t_ms=obj.get("t_ms"), boot=obj.get("boot"), speed_mps=obj.get("speed_mps"),
                )
                if not accepted:
                    return False
                with STATE.lock:
                    STATE.status_text = f"即時測距連線中 ({STATE.active_port})"
                return True
            elif msg_type == "uwb_rejected":
                with STATE.lock:
                    STATE.last_hb_mono = STATE.last_rejected_mono = time.monotonic()
                    STATE.chip_ok = True
                    STATE.status_text = f"本筆未採用（{obj.get('reason', 'unknown')}）"
                STATE.add_log(line)
                return True
            elif msg_type in ("status", "hb"):
                with STATE.lock:
                    STATE.chip_ok = bool(obj.get("chip_ok", False))
                    STATE.dev_id = str(obj.get("dev_id", ""))
                    STATE.last_hb_mono = time.monotonic()
                    if STATE.chip_ok:
                        if time.monotonic() - max(STATE.last_rx_mono, STATE.last_rejected_mono) > 2.5:
                            STATE.status_text = f"主機就緒 ({STATE.active_port}) — 等待從機 (Tag) 訊號..."
                    else:
                        STATE.status_text = f"主機已連上 ({STATE.active_port})，但未讀到 BU01 (請檢查焊接)"
                STATE.add_log(line)
                return True
            elif msg_type == "tag_hb":
                with STATE.lock:
                    STATE.status_text = f"⚠️ 目前插在 {STATE.active_port} 的是【從機 Tag】，請改插【主機 Anchor】！"
                STATE.add_log(line)
                return True
        except Exception:
            pass

    # 相容純文字輸出格式 (例如上一版 Arduino Serial Monitor 範例)
    m_avg = RE_PLAIN_AVG.search(line)
    if m_avg:
        avg_v = float(m_avg.group(1))
        m_raw = RE_PLAIN_RAW.search(line)
        raw_v = float(m_raw.group(1)) if m_raw else avg_v
        STATE.update_measurement(raw_m=raw_v, avg_m=avg_v)
        with STATE.lock:
            STATE.status_text = f"即時測距連線中 ({STATE.active_port})"
        return True

    if "DECA" in line:
        with STATE.lock:
            STATE.chip_ok = True
            STATE.dev_id = line
            STATE.last_hb_mono = time.monotonic()
        STATE.add_log(line)
        return True

    STATE.add_log(line)
    return False


def open_passive_serial(port_name: str, timeout: float = 0.25) -> serial.Serial:
    ser = serial.Serial()
    ser.port = port_name
    ser.baudrate = 115200
    ser.timeout = timeout
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def serial_worker():
    demo_t0 = time.monotonic()
    while True:
        with STATE.lock:
            demo = STATE.demo_mode
            target = STATE.target_port

        if demo:
            t = time.monotonic() - demo_t0
            sim_raw = 2.5 + 1.8 * math.sin(t * 0.85) + 0.03 * math.sin(t * 9.3)
            sim_avg = 2.5 + 1.8 * math.sin(t * 0.85)
            with STATE.lock:
                STATE.connected = True
                STATE.active_port = "DEMO"
                STATE.dev_id = "DECA - Simulated DW1000"
                STATE.status_text = "模擬走動展示模式中 (關閉模擬即可切回真實 USB 主機)"
            STATE.update_measurement(
                raw_m=sim_raw,
                avg_m=sim_avg,
                rssi=-68.0 - 4.0 * sim_avg,
                fp=-71.0 - 4.0 * sim_avg,
            )
            time.sleep(0.08)
            continue

        ports = list_usb_ports()
        candidates = []
        if target != "AUTO":
            candidates = [target]
        else:
            # 優先測試非既有 S3 的新 USB 埠位
            candidates = [p["device"] for p in ports if not p["is_known_s3"]]

        if not candidates:
            with STATE.lock:
                STATE.connected = False
                STATE.active_port = ""
                STATE.status_text = "尚未偵測到 ESP32-C3 USB 埠位，請插上【主機 Anchor】..."
            time.sleep(1.0)
            continue

        locked_port = None
        for cand in candidates:
            try:
                with open_passive_serial(cand, timeout=0.3) as ser:
                    probe_deadline = time.monotonic() + (2.2 if target == "AUTO" else 0.5)
                    if target != "AUTO":
                        locked_port = cand
                        break
                    while time.monotonic() < probe_deadline:
                        raw = ser.readline()
                        if not raw:
                            continue
                        txt = raw.decode("utf-8", errors="replace").strip()
                        if parse_serial_line(txt) or "ANCHOR" in txt or "uwb" in txt or "平均距離" in txt:
                            locked_port = cand
                            break
                    if locked_port:
                        break
            except Exception:
                continue

        if not locked_port and len(candidates) == 1:
            # 若電腦上只有唯一一顆新的 USB C3 板子，直接連上監聽
            locked_port = candidates[0]

        if not locked_port:
            with STATE.lock:
                STATE.connected = False
                STATE.active_port = ""
                STATE.status_text = "正在掃描 USB 序列埠尋找 UWB 主機..."
            time.sleep(1.0)
            continue

        try:
            with open_passive_serial(locked_port, timeout=0.25) as ser:
                with STATE.lock:
                    STATE.connected = True
                    STATE.active_port = locked_port
                    if "即時測距" not in STATE.status_text:
                        STATE.status_text = f"已連接 {locked_port}，等待 UWB 資料..."

                while True:
                    with STATE.lock:
                        if STATE.demo_mode or (STATE.target_port != "AUTO" and STATE.target_port != locked_port):
                            break
                    raw = ser.readline()
                    if raw:
                        txt = raw.decode("utf-8", errors="replace").strip()
                        if txt:
                            parse_serial_line(txt)
        except Exception as e:
            with STATE.lock:
                STATE.connected = False
                STATE.active_port = ""
                STATE.status_text = f"{locked_port} 連線中斷 ({e})，重連中..."
            time.sleep(1.0)


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>UWB 3D 空間即時測距上位機</title>
<style>
  :root {
    --bg: #070b14;
    --panel: rgba(13, 21, 38, 0.88);
    --border: rgba(56, 189, 248, 0.25);
    --cyan: #22d3ee;
    --green: #34d399;
    --amber: #fbbf24;
    --rose: #fb7185;
    --text: #e2e8f0;
    --muted: #94a3b8;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; font-family: "Microsoft JhengHei", "Segoe UI", system-ui, sans-serif; }
  body { background: var(--bg); color: var(--text); overflow: hidden; height: 100vh; display: flex; flex-direction: column; }

  header {
    height: 54px; padding: 0 18px; display: flex; align-items: center; justify-content: space-between;
    background: rgba(10, 16, 30, 0.95); border-bottom: 1px solid var(--border); z-index: 10;
  }
  .brand { display: flex; align-items: center; gap: 12px; font-weight: 700; font-size: 17px; letter-spacing: 0.5px; }
  .dot { width: 11px; height: 11px; border-radius: 50%; background: var(--amber); box-shadow: 0 0 10px var(--amber); }
  .dot.ok { background: var(--green); box-shadow: 0 0 12px var(--green); }
  .status-pill { font-size: 13px; color: var(--cyan); background: rgba(34,211,238,0.1); padding: 4px 12px; border-radius: 999px; border: 1px solid rgba(34,211,238,0.3); }

  .top-controls { display: flex; align-items: center; gap: 10px; font-size: 13px; }
  select, input, button {
    background: #0f172a; color: var(--text); border: 1px solid rgba(148,163,184,0.35);
    border-radius: 6px; padding: 5px 10px; font-size: 13px; outline: none;
  }
  button { cursor: pointer; transition: all 0.15s; font-weight: 600; }
  button:hover { border-color: var(--cyan); color: #fff; background: rgba(34,211,238,0.18); }
  button.active { background: rgba(251,191,36,0.22); border-color: var(--amber); color: var(--amber); }

  main { flex: 1; position: relative; display: flex; min-height: 0; }
  #canvas3d { flex: 1; width: 100%; height: 100%; cursor: grab; display: block; }
  #canvas3d:active { cursor: grabbing; }

  .hud-right {
    width: 340px; padding: 14px; display: flex; flex-direction: column; gap: 12px;
    background: var(--panel); border-left: 1px solid var(--border); overflow-y: auto; z-index: 5;
  }
  .card {
    background: rgba(15, 23, 42, 0.78); border: 1px solid rgba(56, 189, 248, 0.18);
    border-radius: 10px; padding: 12px 14px;
  }
  .card-title { font-size: 12px; color: var(--muted); text-transform: uppercase; letter-spacing: 1px; margin-bottom: 6px; }
  .big-dist { font-size: 46px; font-weight: 800; color: var(--cyan); line-height: 1.05; font-variant-numeric: tabular-nums; }
  .sub-dist { font-size: 15px; color: #cbd5e1; margin-top: 4px; font-variant-numeric: tabular-nums; }

  .grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin-top: 6px; }
  .stat-box { background: rgba(2, 6, 23, 0.55); padding: 8px 10px; border-radius: 7px; border: 1px solid rgba(148,163,184,0.12); }
  .stat-label { font-size: 11px; color: var(--muted); }
  .stat-val { font-size: 17px; font-weight: 700; margin-top: 2px; font-variant-numeric: tabular-nums; }

  .cal-row { display: flex; gap: 6px; margin-top: 8px; align-items: center; }
  .cal-row input { width: 82px; text-align: center; }

  .hint-overlay {
    position: absolute; left: 16px; top: 14px; pointer-events: none;
    background: rgba(10, 16, 30, 0.75); border: 1px solid rgba(56,189,248,0.22);
    padding: 8px 12px; border-radius: 8px; font-size: 12px; color: var(--muted); line-height: 1.6;
  }
  .bottom-chart {
    height: 135px; background: rgba(9, 14, 26, 0.96); border-top: 1px solid var(--border);
    padding: 8px 16px; display: flex; flex-direction: column;
  }
  .chart-header { display: flex; justify-content: space-between; font-size: 12px; color: var(--muted); margin-bottom: 4px; }
  #chartCanvas { flex: 1; width: 100%; height: 100%; display: block; }
  .log-box { font-family: Consolas, monospace; font-size: 11px; color: #94a3b8; max-height: 92px; overflow-y: auto; line-height: 1.45; }
</style>
</head>
<body>
<header>
  <div class="brand">
    <div id="connDot" class="dot"></div>
    <span>UWB 3D 空間即時測距上位機</span>
    <span id="statusPill" class="status-pill">連線初始化中...</span>
  </div>
  <div class="top-controls">
    <label>主機埠位：</label>
    <select id="portSelect" onchange="changePort(this.value)">
      <option value="AUTO">自動偵測 (AUTO)</option>
    </select>
    <button onclick="resetView()">重置 3D 視角</button>
    <button id="demoBtn" onclick="toggleDemo()">模擬走動測試</button>
  </div>
</header>

<main>
  <canvas id="canvas3d"></canvas>
  <div class="hint-overlay">
    <strong style="color:#e2e8f0">3D 互動操作：</strong>左鍵拖曳 360° 旋轉 ｜ 滾輪縮放空間 ｜ 右鍵平移<br>
    <span style="color:#22d3ee">● 青色原點</span>：主機 Anchor (連電腦) &nbsp;｜&nbsp;
    <span style="color:#fb7185">● 紅色光點 + 半透明球殼</span>：手持從機 Tag 即時直線距離 <i>R</i>
  </div>

  <aside class="hud-right">
    <div class="card">
      <div class="card-title">兩點即時直線距離 (Straight-Line Distance)</div>
      <div class="big-dist"><span id="distM">0.00</span> <small style="font-size:20px;color:#94a3b8">m</small></div>
      <div class="sub-dist">約 <strong id="distCm" style="color:#fff">0.0</strong> cm &nbsp;｜&nbsp; 原始未校準: <span id="rawM">0.00</span> m</div>
      <div class="grid2" style="margin-top:10px">
        <div class="stat-box">
          <div class="stat-label">相對起點變動 (Δd)</div>
          <div id="deltaM" class="stat-val" style="color:var(--amber)">+0.00 m</div>
        </div>
        <div class="stat-box">
          <div class="stat-label">徑向移動速度</div>
          <div id="speedVal" class="stat-val">0.00 m/s</div>
        </div>
      </div>
      <div style="margin-top:8px; display:flex; gap:6px;">
        <button style="flex:1" onclick="setZeroBaseline()">設目前位置為變動起點 (Δ=0)</button>
      </div>
    </div>

    <div class="card">
      <div class="card-title">空間統計與訊號健康度</div>
      <div class="grid2">
        <div class="stat-box">
          <div class="stat-label">最近距離 (Min)</div>
          <div id="minM" class="stat-val" style="color:var(--green)">--</div>
        </div>
        <div class="stat-box">
          <div class="stat-label">最遠距離 (Max)</div>
          <div id="maxM" class="stat-val" style="color:var(--rose)">--</div>
        </div>
        <div class="stat-box">
          <div class="stat-label">測距更新率</div>
          <div id="hzVal" class="stat-val">0.0 Hz</div>
        </div>
        <div class="stat-box">
          <div class="stat-label">UWB 訊號強度</div>
          <div id="rssiVal" class="stat-val">-- dBm</div>
        </div>
      </div>
      <div style="margin-top:8px; display:flex; justify-content:space-between; align-items:center; font-size:12px; color:var(--muted);">
        <span>BU01 晶片：<strong id="chipState" style="color:#fff">檢查中</strong></span>
        <button onclick="resetStats()" style="padding:3px 8px;font-size:11px;">清除極值</button>
      </div>
    </div>

    <div class="card">
      <div class="card-title">一鍵捲尺校準 (免重燒韌體)</div>
      <div style="font-size:12px;color:var(--muted);line-height:1.45;">
        將兩顆 UWB 放固定已知距離（如 2.00 m），輸入實際公尺按下校準：
      </div>
      <div class="cal-row">
        <input id="calInput" type="number" step="0.05" value="2.00">
        <span>m</span>
        <button style="flex:1" onclick="calibrateDistance()">套用校準</button>
        <button onclick="clearOffset()">歸零</button>
      </div>
      <div style="font-size:11px;color:var(--muted);margin-top:5px;">
        目前補償偏移量：<span id="offsetVal">0.000</span> m
      </div>
    </div>

    <div class="card" style="flex:1; display:flex; flex-direction:column; min-height:110px;">
      <div class="card-title">3D 標籤視角方位角 (單基站示意方向)</div>
      <input id="azSlider" type="range" min="-180" max="180" value="25" style="width:100%;margin:4px 0 8px 0;">
      <div class="card-title">主機底層狀態紀錄</div>
      <div id="logBox" class="log-box">等待序列埠資料...</div>
    </div>
  </aside>
</main>

<section class="bottom-chart">
  <div class="chart-header">
    <span>即時直線距離變動曲線 (最近 150 筆取樣)</span>
    <span id="seqInfo">封包序號 #0</span>
  </div>
  <canvas id="chartCanvas"></canvas>
</section>

<script>
let state = {
  cal_m: 0, raw_m: 0, delta_m: 0, speed_mps: 0, hz: 0, age_ms: -1,
  connected: false, demo_mode: false, chip_ok: false, history: [], available_ports: []
};
let smoothDist = 0.0;
let pulsePhase = 0.0;

// 3D Camera Orbit State
let camYaw = -0.65, camPitch = 0.48, camDist = 9.5;
let panX = 1.2, panY = 0.6;
let dragging = false, rightDrag = false, lastMX = 0, lastMY = 0;

const c3d = document.getElementById('canvas3d');
const ctx = c3d.getContext('2d');
const cChart = document.getElementById('chartCanvas');
const ctxChart = cChart.getContext('2d');

function resizeAll() {
  const dpr = window.devicePixelRatio || 1;
  c3d.width = c3d.clientWidth * dpr;
  c3d.height = c3d.clientHeight * dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

  cChart.width = cChart.clientWidth * dpr;
  cChart.height = cChart.clientHeight * dpr;
  ctxChart.setTransform(dpr, 0, 0, dpr, 0, 0);
}
window.addEventListener('resize', resizeAll);
setTimeout(resizeAll, 50);

c3d.addEventListener('contextmenu', e => e.preventDefault());
c3d.addEventListener('mousedown', e => {
  dragging = true;
  rightDrag = (e.button === 2);
  lastMX = e.clientX; lastMY = e.clientY;
});
window.addEventListener('mouseup', () => dragging = false);
window.addEventListener('mousemove', e => {
  if (!dragging) return;
  const dx = e.clientX - lastMX, dy = e.clientY - lastMY;
  lastMX = e.clientX; lastMY = e.clientY;
  if (rightDrag) {
    panX -= dx * 0.012;
    panY += dy * 0.012;
  } else {
    camYaw += dx * 0.007;
    camPitch = Math.max(0.08, Math.min(1.45, camPitch + dy * 0.007));
  }
});
c3d.addEventListener('wheel', e => {
  e.preventDefault();
  camDist = Math.max(2.0, Math.min(35.0, camDist * (1 + e.deltaY * 0.001)));
}, { passive: false });

function resetView() {
  camYaw = -0.65; camPitch = 0.48; camDist = Math.max(6.5, smoothDist * 2.1 + 3.0);
  panX = Math.min(4.0, smoothDist * 0.35); panY = 0.6;
}

// Project 3D world (x, y_up, z) -> 2D canvas
function project3D(wx, wy, wz, w, h) {
  // Shift by pan target
  const tx = wx - panX, ty = wy - panY, tz = wz;
  // Rotate around Y (camYaw)
  const cy = Math.cos(camYaw), sy = Math.sin(camYaw);
  const rx = tx * cy - tz * sy;
  const rz = tx * sy + tz * cy;
  // Rotate around X (camPitch)
  const cp = Math.cos(camPitch), sp = Math.sin(camPitch);
  const ry = ty * cp - rz * sp;
  const cz = ty * sp + rz * cp + camDist;
  if (cz < 0.15) return null;
  const fov = Math.min(w, h) * 0.92;
  return {
    x: w * 0.5 + (rx / cz) * fov,
    y: h * 0.54 - (ry / cz) * fov,
    z: cz,
    scale: fov / cz
  };
}

function drawLine3D(w, h, p1, p2, color, width = 1, dash = []) {
  const a = project3D(p1[0], p1[1], p1[2], w, h);
  const b = project3D(p2[0], p2[1], p2[2], w, h);
  if (!a || !b) return;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  if (dash.length) ctx.setLineDash(dash);
  ctx.beginPath();
  ctx.moveTo(a.x, a.y);
  ctx.lineTo(b.x, b.y);
  ctx.stroke();
  ctx.restore();
}

function drawRing3D(w, h, cx, cy, cz, radius, plane, color, width = 1, segs = 64) {
  if (radius <= 0.02) return;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.beginPath();
  let started = false;
  for (let i = 0; i <= segs; i++) {
    const ang = (i / segs) * Math.PI * 2;
    let x = cx, y = cy, z = cz;
    if (plane === 'xz') { x += Math.cos(ang) * radius; z += Math.sin(ang) * radius; }
    else if (plane === 'xy') { x += Math.cos(ang) * radius; y += Math.sin(ang) * radius; }
    else { y += Math.cos(ang) * radius; z += Math.sin(ang) * radius; }
    const p = project3D(x, y, z, w, h);
    if (!p) { started = false; continue; }
    if (!started) { ctx.moveTo(p.x, p.y); started = true; }
    else ctx.lineTo(p.x, p.y);
  }
  ctx.stroke();
  ctx.restore();
}

function render3D() {
  const w = c3d.clientWidth, h = c3d.clientHeight;
  ctx.clearRect(0, 0, w, h);

  // Subtle space background radial gradient
  const grad = ctx.createRadialGradient(w * 0.5, h * 0.5, 20, w * 0.5, h * 0.5, Math.max(w, h) * 0.7);
  grad.addColorStop(0, '#0d182e');
  grad.addColorStop(1, '#050811');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, w, h);

  // Smooth interpolation for silky 60fps movement
  const targetR = (state.age_ms >= 0 && state.age_ms < 4000) ? state.cal_m : smoothDist;
  smoothDist += (targetR - smoothDist) * 0.18;
  pulsePhase = (pulsePhase + 0.025) % 1.0;

  // Dynamic grid bound
  const gridHalf = Math.max(8, Math.ceil((smoothDist + 2) / 2) * 2);
  const step = gridHalf > 16 ? 2 : 1;

  // 1. 3D Floor Grid (y = 0)
  for (let i = -gridHalf; i <= gridHalf; i += step) {
    const isAxis = (i === 0);
    const col = isAxis ? 'rgba(56, 189, 248, 0.30)' : 'rgba(148, 163, 184, 0.09)';
    drawLine3D(w, h, [i, 0, -gridHalf], [i, 0, gridHalf], col, isAxis ? 1.5 : 1);
    drawLine3D(w, h, [-gridHalf, 0, i], [gridHalf, 0, i], col, isAxis ? 1.5 : 1);
  }

  // 2. Ground Reference Radar Rings (1m, 2m, 3m, 5m, 10m)
  const rings = [1, 2, 3, 5, 8, 10, 15];
  ctx.font = '11px "Segoe UI", sans-serif';
  for (const r of rings) {
    if (r > gridHalf) continue;
    drawRing3D(w, h, 0, 0, 0, r, 'xz', 'rgba(34, 211, 238, 0.16)', 1, 56);
    const lblP = project3D(0, 0, r, w, h);
    if (lblP) {
      ctx.fillStyle = 'rgba(148, 163, 184, 0.55)';
      ctx.fillText(r + 'm', lblP.x + 4, lblP.y - 2);
    }
  }

  // 3. Coordinate Axes at Origin
  drawLine3D(w, h, [0, 0, 0], [1.2, 0, 0], '#ef4444', 2.2); // X
  drawLine3D(w, h, [0, 0, 0], [0, 1.2, 0], '#22c55e', 2.2); // Y (Height)
  drawLine3D(w, h, [0, 0, 0], [0, 0, 1.2], '#3b82f6', 2.2); // Z

  // Anchor height = 1.0m tripod stand
  const anchorPos = [0, 1.0, 0];
  drawLine3D(w, h, [0, 0, 0], anchorPos, 'rgba(34, 211, 238, 0.75)', 3);

  // 4. 3D Equidistant UWB Sphere Shell around Anchor (Radius = smoothDist)
  if (smoothDist > 0.04) {
    drawRing3D(w, h, anchorPos[0], anchorPos[1], anchorPos[2], smoothDist, 'xz', 'rgba(251, 113, 133, 0.42)', 1.6, 72);
    drawRing3D(w, h, anchorPos[0], anchorPos[1], anchorPos[2], smoothDist, 'xy', 'rgba(251, 113, 133, 0.22)', 1.1, 72);
    drawRing3D(w, h, anchorPos[0], anchorPos[1], anchorPos[2], smoothDist, 'yz', 'rgba(251, 113, 133, 0.22)', 1.1, 72);
  }

  // 5. Compute Tag 3D Position along selected azimuth angle
  const azDeg = parseFloat(document.getElementById('azSlider').value || '25');
  const azRad = azDeg * Math.PI / 180.0;
  const tagPos = [
    Math.cos(azRad) * smoothDist,
    1.0,
    Math.sin(azRad) * smoothDist
  ];

  // Ground drop shadow for Tag
  drawLine3D(w, h, [tagPos[0], 0, tagPos[2]], tagPos, 'rgba(251, 113, 133, 0.5)', 1.5, [4, 4]);
  drawLine3D(w, h, [0, 0, 0], [tagPos[0], 0, tagPos[2]], 'rgba(251, 191, 36, 0.28)', 1.5, [5, 5]);

  // 6. Glowing Straight-Line Measurement Beam (Anchor <-> Tag)
  drawLine3D(w, h, anchorPos, tagPos, 'rgba(34, 211, 238, 0.28)', 7);
  drawLine3D(w, h, anchorPos, tagPos, '#fbbf24', 2.4);

  // Animated ToF radio pulse traveling back and forth between Anchor and Tag
  if (state.age_ms >= 0 && state.age_ms < 2500 && smoothDist > 0.05) {
    const pingT = pulsePhase < 0.5 ? (pulsePhase * 2) : (2 - pulsePhase * 2);
    const px = anchorPos[0] + (tagPos[0] - anchorPos[0]) * pingT;
    const py = anchorPos[1] + (tagPos[1] - anchorPos[1]) * pingT;
    const pz = anchorPos[2] + (tagPos[2] - anchorPos[2]) * pingT;
    const pp = project3D(px, py, pz, w, h);
    if (pp) {
      ctx.beginPath();
      ctx.arc(pp.x, pp.y, 5, 0, Math.PI * 2);
      ctx.fillStyle = '#ffffff';
      ctx.fill();
    }
  }

  // 7. Draw Anchor Node Beacon
  const pAnc = project3D(anchorPos[0], anchorPos[1], anchorPos[2], w, h);
  if (pAnc) {
    ctx.beginPath();
    ctx.arc(pAnc.x, pAnc.y, 14, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(34, 211, 238, 0.22)';
    ctx.fill();
    ctx.beginPath();
    ctx.arc(pAnc.x, pAnc.y, 6.5, 0, Math.PI * 2);
    ctx.fillStyle = '#22d3ee';
    ctx.fill();
    ctx.fillStyle = '#e2e8f0';
    ctx.font = 'bold 12px "Microsoft JhengHei", sans-serif';
    ctx.fillText('主機 Anchor (0,0)', pAnc.x - 45, pAnc.y - 16);
  }

  // 8. Draw Moving Tag Node + Floating 3D Distance Callout
  const pTag = project3D(tagPos[0], tagPos[1], tagPos[2], w, h);
  const pShadow = project3D(tagPos[0], 0, tagPos[2], w, h);
  if (pShadow) {
    ctx.beginPath();
    ctx.ellipse(pShadow.x, pShadow.y, 10, 5, 0, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(251, 113, 133, 0.30)';
    ctx.fill();
  }
  if (pTag) {
    ctx.beginPath();
    ctx.arc(pTag.x, pTag.y, 17, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(251, 113, 133, 0.25)';
    ctx.fill();
    ctx.beginPath();
    ctx.arc(pTag.x, pTag.y, 8, 0, Math.PI * 2);
    ctx.fillStyle = '#fb7185';
    ctx.fill();

    // Floating badge above Tag
    const label = `手持從機 Tag：${smoothDist.toFixed(2)} m (${(smoothDist * 100).toFixed(1)} cm)`;
    ctx.font = 'bold 13px "Microsoft JhengHei", sans-serif';
    const tw = ctx.measureText(label).width + 18;
    const bx = pTag.x - tw / 2, by = pTag.y - 42;
    ctx.fillStyle = 'rgba(15, 23, 42, 0.90)';
    ctx.strokeStyle = '#fb7185';
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.roundRect(bx, by, tw, 26, 6);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#ffffff';
    ctx.fillText(label, bx + 9, by + 17);
  }

  // Midpoint Beam Distance Tag
  const midP = project3D(tagPos[0] * 0.5, 1.0, tagPos[2] * 0.5, w, h);
  if (midP && smoothDist > 0.35) {
    ctx.fillStyle = '#fbbf24';
    ctx.font = 'bold 13px Consolas, sans-serif';
    ctx.fillText(`R = ${smoothDist.toFixed(2)} m`, midP.x + 6, midP.y - 8);
  }

  requestAnimationFrame(render3D);
}
requestAnimationFrame(render3D);

function renderChart() {
  const w = cChart.clientWidth, h = cChart.clientHeight;
  ctxChart.clearRect(0, 0, w, h);
  const hist = state.history || [];
  if (hist.length < 2) {
    ctxChart.fillStyle = '#64748b';
    ctxChart.font = '12px "Microsoft JhengHei", sans-serif';
    ctxChart.fillText('等待測距資料進入後自動繪製即時距離曲線...', 12, h * 0.55);
    return;
  }

  let maxV = 1.0, minV = 0.0;
  for (const item of hist) {
    if (item[1] > maxV) maxV = item[1];
  }
  maxV = Math.ceil(maxV * 1.15 * 2) / 2;

  const padL = 42, padR = 12, padT = 8, padB = 16;
  const cw = w - padL - padR, ch = h - padT - padB;

  // Horizontal guide lines
  ctxChart.strokeStyle = 'rgba(148,163,184,0.14)';
  ctxChart.fillStyle = '#94a3b8';
  ctxChart.font = '10px Consolas, sans-serif';
  for (let i = 0; i <= 2; i++) {
    const val = minV + (maxV - minV) * (1 - i / 2);
    const y = padT + (i / 2) * ch;
    ctxChart.beginPath();
    ctxChart.moveTo(padL, y);
    ctxChart.lineTo(padL + cw, y);
    ctxChart.stroke();
    ctxChart.fillText(val.toFixed(1) + 'm', 4, y + 3);
  }

  // Line path
  ctxChart.beginPath();
  for (let i = 0; i < hist.length; i++) {
    const x = padL + (i / (hist.length - 1)) * cw;
    const norm = (hist[i][1] - minV) / Math.max(0.01, maxV - minV);
    const y = padT + (1 - norm) * ch;
    if (i === 0) ctxChart.moveTo(x, y);
    else ctxChart.lineTo(x, y);
  }
  ctxChart.strokeStyle = '#22d3ee';
  ctxChart.lineWidth = 2.2;
  ctxChart.stroke();
}

async function postConfig(payload) {
  await fetch('/api/config', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(payload)
  });
}

function changePort(val) { postConfig({ target_port: val }); }
function toggleDemo() { postConfig({ demo_mode: !state.demo_mode }); }
function setZeroBaseline() { postConfig({ set_baseline: true }); }
function resetStats() { postConfig({ reset_stats: true }); }
function clearOffset() { postConfig({ offset_m: 0.0 }); }
function calibrateDistance() {
  const target = parseFloat(document.getElementById('calInput').value);
  if (!isNaN(target) && target >= 0) {
    postConfig({ calibrate_target_m: target });
  }
}

async function pollState() {
  try {
    const r = await fetch('/api/state', { cache: 'no-store' });
    const data = await r.json();
    state = data;

    const fresh = data.age_ms >= 0 && data.age_ms <= 500;
    document.getElementById('distM').textContent = fresh ? data.cal_m.toFixed(2) : '--';
    document.getElementById('distCm').textContent = fresh ? (data.cal_m * 100).toFixed(1) : '--';
    document.getElementById('rawM').textContent = fresh ? data.raw_m.toFixed(2) : '--';

    const sign = data.delta_m >= 0 ? '+' : '';
    const dEl = document.getElementById('deltaM');
    dEl.textContent = `${sign}${data.delta_m.toFixed(2)} m`;
    dEl.style.color = Math.abs(data.delta_m) < 0.05 ? '#e2e8f0' : (data.delta_m > 0 ? '#fbbf24' : '#34d399');

    const spEl = document.getElementById('speedVal');
    const dirTxt = Math.abs(data.speed_mps) < 0.06 ? '' : (data.speed_mps > 0 ? ' ↗遠離' : ' ↘靠近');
    spEl.textContent = fresh ? `${Math.abs(data.speed_mps).toFixed(2)} m/s${dirTxt}` : '--';

    document.getElementById('minM').textContent = data.min_m !== null ? data.min_m.toFixed(2) + ' m' : '--';
    document.getElementById('maxM').textContent = data.max_m !== null ? data.max_m.toFixed(2) + ' m' : '--';
    document.getElementById('hzVal').textContent = data.hz.toFixed(1) + ' Hz';
    document.getElementById('rssiVal').textContent = data.rssi !== null ? data.rssi.toFixed(1) + ' dBm' : '-- dBm';
    document.getElementById('offsetVal').textContent = (data.offset_m >= 0 ? '+' : '') + data.offset_m.toFixed(3);
    document.getElementById('seqInfo').textContent = `封包 #${data.seq} ｜ 資料延遲: ${data.age_ms >= 0 ? data.age_ms + ' ms' : '等待中'}`;

    const chipEl = document.getElementById('chipState');
    chipEl.textContent = data.chip_ok ? 'DECA 正常' : (data.connected ? '未檢出' : '未連線');
    chipEl.style.color = data.chip_ok ? '#34d399' : '#fbbf24';

    document.getElementById('statusPill').textContent = data.status_text;
    const dot = document.getElementById('connDot');
    if (data.connected && data.age_ms >= 0 && data.age_ms < 2500) dot.className = 'dot ok';
    else dot.className = 'dot';

    const demoBtn = document.getElementById('demoBtn');
    demoBtn.className = data.demo_mode ? 'active' : '';
    demoBtn.textContent = data.demo_mode ? '關閉模擬 (切回實機)' : '模擬走動測試';

    // Update port dropdown options cleanly
    const sel = document.getElementById('portSelect');
    const wanted = ['AUTO', ...data.available_ports.map(p => p.device)];
    const current = Array.from(sel.options).map(o => o.value);
    if (JSON.stringify(wanted) !== JSON.stringify(current)) {
      sel.innerHTML = '<option value="AUTO">自動偵測 (AUTO)</option>';
      for (const p of data.available_ports) {
        const opt = document.createElement('option');
        opt.value = p.device;
        opt.textContent = p.label;
        sel.appendChild(opt);
      }
      sel.value = data.target_port;
    }

    if (data.last_lines && data.last_lines.length) {
      document.getElementById('logBox').innerText = data.last_lines.slice().reverse().join('\n');
    }

    renderChart();
  } catch (e) {}
  setTimeout(pollState, 80);
}
pollState();
</script>
</body>
</html>
"""


class UwbHttpHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        return

    def do_GET(self):
        if self.path.startswith("/api/state"):
            body = json.dumps(STATE.snapshot(list_usb_ports()), ensure_ascii=False).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            body = HTML_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    def do_POST(self):
        if self.path.startswith("/api/config"):
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                cfg = json.loads(raw.decode("utf-8", errors="replace"))
            except Exception:
                cfg = {}

            with STATE.lock:
                if "target_port" in cfg:
                    STATE.target_port = str(cfg["target_port"])
                    STATE.demo_mode = False
                if "demo_mode" in cfg:
                    STATE.demo_mode = bool(cfg["demo_mode"])
                if "offset_m" in cfg:
                    STATE.offset_m = float(cfg["offset_m"])
                if "calibrate_target_m" in cfg and STATE.avg_m > 0:
                    STATE.offset_m = float(cfg["calibrate_target_m"]) - STATE.avg_m
                if cfg.get("set_baseline"):
                    STATE.baseline_m = max(0.0, STATE.avg_m + STATE.offset_m)
                if cfg.get("reset_stats"):
                    STATE.min_m = None
                    STATE.max_m = None
                    STATE.history.clear()

            resp = b'{"ok":true}'
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(resp)))
            self.end_headers()
            self.wfile.write(resp)
        else:
            self.send_response(404)
            self.end_headers()


def main():
    parser = argparse.ArgumentParser(description="UWB 3D Real-Time Upper-Computer")
    parser.add_argument("--http-port", type=int, default=8765, help="Local HTTP port")
    parser.add_argument("--port", default="AUTO", help="Initial COM port or AUTO")
    parser.add_argument("--no-browser", action="store_true", help="Do not auto-open browser")
    args = parser.parse_args()

    STATE.target_port = args.port

    t = threading.Thread(target=serial_worker, daemon=True)
    t.start()

    url = f"http://127.0.0.1:{args.http_port}"
    server = ThreadingHTTPServer(("127.0.0.1", args.http_port), UwbHttpHandler)

    print("=" * 68)
    print("  🚀 UWB 3D 空間即時測距上位機已啟動！")
    print(f"  🌐 瀏覽器畫面網址: {url}")
    print("  📡 自動掃描並鎖定連接電腦的 ESP32-C3 【主機 Anchor】...")
    print("     (關閉此視窗即可停止上位機)")
    print("=" * 68)

    if not args.no_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n上位機已關閉。")


if __name__ == "__main__":
    main()
