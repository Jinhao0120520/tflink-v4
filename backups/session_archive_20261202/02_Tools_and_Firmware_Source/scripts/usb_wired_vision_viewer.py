#!/usr/bin/env python3
"""
Wired USB-C Live Video + ArUco Pose + BLUE FC TELEM2 MAVLink Viewer
Connects over USB Serial (e.g. COM35) to firmware/blue_s3_telem2_vision (100% Wi-Fi/BT OFF)
and serves a real-time HUD dashboard at http://127.0.0.1:8088
"""
import argparse
import json
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial

MAGIC = b"\xff\xaa\x55\xfe"
# struct UsbStreamHeader (66 bytes packed little-endian):
# 4s magic, I jpeg_len, I frame_seq, H sensor_pid,
# B fc_connected, B fc_locked, B tx_gpio, B rx_gpio,
# I uart_baud, B fc_sysid, B fc_armed, B fc_custom_mode, b tag_id,
# f fwd_m, f right_m, f down_m, f vision_fps, I fc_rx_pkts, I fc_tx_pkts, 8h corners_px
HDR_FMT = "<4sIIHBBBBIBBBbffffII8h"
HDR_SIZE = struct.calcsize(HDR_FMT)

COPTER_MODES = {
    0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED",
    5: "LOITER", 6: "RTL", 7: "CIRCLE", 9: "LAND", 11: "DRIFT",
    13: "SPORT", 15: "AUTOTUNE", 16: "POSHOLD", 17: "BRAKE",
    21: "SMART_RTL", 22: "FLOWHOLD",
}


class StreamState:
    def __init__(self):
        self.lock = threading.Lock()
        self.latest_jpeg = b""
        self.meta = {
            "connected_usb": False,
            "port": "",
            "frame_seq": 0,
            "usb_fps": 0.0,
            "vision_fps": 0.0,
            "sensor_pid_hex": "--",
            "fc_connected": False,
            "fc_locked": False,
            "tx_gpio": 0,
            "rx_gpio": 0,
            "uart_baud": 0,
            "fc_sysid": 0,
            "fc_armed": False,
            "fc_mode": "--",
            "fc_rx_pkts": 0,
            "fc_tx_pkts": 0,
            "tag_id": 0,
            "fwd_m": 0.0,
            "right_m": 0.0,
            "down_m": 0.0,
            "corners": [-1] * 8,
            "jpeg_bytes": 0,
        }
        self.pending_cmd: bytes | None = None


STATE = StreamState()

HTML_PAGE = """<!doctype html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<title>BLUE2 TELEM2 ↔ XIAO S3 Sense 有線即時影像與 MAVLink 監看台</title>
<style>
  body { margin:0; font-family: system-ui, -apple-system, sans-serif; background:#0b1120; color:#e2e8f0; }
  .wrap { max-width: 1080px; margin: 18px auto; padding: 0 16px; }
  .topbar { display:flex; justify-content:space-between; align-items:center; background:#1e293b; padding:12px 18px; border-radius:12px; border:1px solid #334155; margin-bottom:14px; }
  .title { font-size:1.15rem; font-weight:700; color:#38bdf8; }
  .rf-safe { background:#064e3b; color:#6ee7b7; border:1px solid #059669; padding:5px 12px; border-radius:999px; font-size:0.85rem; font-weight:700; }
  .grid { display:grid; grid-template-columns: 660px 1fr; gap:16px; }
  .card { background:#1e293b; border:1px solid #334155; border-radius:12px; padding:14px; }
  .canvas-box { position:relative; width:640px; height:480px; background:#020617; border-radius:8px; overflow:hidden; margin:0 auto; }
  canvas { width:640px; height:480px; display:block; image-rendering: pixelated; }
  .kv { display:flex; justify-content:space-between; padding:7px 0; border-bottom:1px solid #334155; font-size:0.92rem; }
  .kv:last-child { border-bottom:none; }
  .ok { color:#4ade80; font-weight:700; }
  .warn { color:#fbbf24; font-weight:700; }
  code { background:#0f172a; padding:2px 6px; border-radius:5px; color:#7dd3fc; }
  button { margin-top:10px; width:100%; padding:9px; border-radius:8px; border:none; background:#0284c7; color:#fff; font-weight:700; cursor:pointer; }
  button:hover { background:#0369a1; }
</style>
</head>
<body>
<div class="wrap">
  <div class="topbar">
    <div class="title">BLUE 飛控 (TELEM2) ↔ XIAO ESP32-S3 Sense 有線影像與 MAVLink 監看台</div>
    <div class="rf-safe">🛡️ Wi-Fi / BT 射頻模組完全關閉 (無天線安全模式)</div>
  </div>
  <div class="grid">
    <div class="card">
      <div class="canvas-box">
        <canvas id="cv" width="640" height="480"></canvas>
      </div>
    </div>
    <div class="card">
      <h3 style="margin:0 0 10px;color:#94a3b8;font-size:0.98rem;">飛控 TELEM2 與視覺即時遙測</h3>
      <div class="kv"><span>USB 連接埠</span><code id="port">--</code></div>
      <div class="kv"><span>相機感測器</span><code id="cam">--</code></div>
      <div class="kv"><span>影像串流 / 機載辨識幀率</span><code id="fps">--</code></div>
      <div class="kv"><span>BLUE 飛控 TELEM2 連線</span><span id="fc_conn" class="warn">--</span></div>
      <div class="kv"><span>鎖定腳位與鮑率</span><code id="uart">--</code></div>
      <div class="kv"><span>飛控狀態 (SYS / Mode)</span><code id="fcmode">--</code></div>
      <div class="kv"><span>MAVLink 收發計數</span><code id="pkts">--</code></div>
      <div class="kv"><span>ArUco 鎖定標籤 ID</span><span id="tag" class="warn">未偵測</span></div>
      <div class="kv"><span>機體前向偏移 X (Fwd)</span><code id="px">0.00 m</code></div>
      <div class="kv"><span>機體右向偏移 Y (Right)</span><code id="py">0.00 m</code></div>
      <div class="kv"><span>相對高度 Z (Down)</span><code id="pz">0.00 m</code></div>
      <button onclick="fetch('/pingfc',{method:'POST'})">發送雙向 MAVLink 測試 (PINGFC → TELEM2)</button>
    </div>
  </div>
</div>
<script>
const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');
let latestMeta = null;

async function pollMeta() {
  try {
    const r = await fetch('/meta?t=' + Date.now());
    if (r.ok) {
      const d = await r.json();
      latestMeta = d;
      document.getElementById('port').textContent = d.port + (d.connected_usb ? ' (ONLINE)' : ' (WAIT)');
      document.getElementById('cam').textContent = 'PID ' + d.sensor_pid_hex + ' (' + d.jpeg_bytes + ' B/frame)';
      document.getElementById('fps').textContent = 'USB ' + d.usb_fps.toFixed(1) + ' FPS | S3 ' + d.vision_fps.toFixed(1) + ' FPS';
      const fcEl = document.getElementById('fc_conn');
      fcEl.textContent = d.fc_connected ? '已連線 LOCKED' : (d.fc_locked ? '已鎖定等待封包' : '自動掃描中...');
      fcEl.className = d.fc_connected ? 'ok' : 'warn';
      document.getElementById('uart').textContent = 'TX=GPIO' + d.tx_gpio + ' RX=GPIO' + d.rx_gpio + ' @ ' + d.uart_baud;
      document.getElementById('fcmode').textContent = 'SYS=' + d.fc_sysid + ' | ' + d.fc_mode + (d.fc_armed ? ' (ARMED)' : ' (DISARMED)');
      document.getElementById('pkts').textContent = 'RX ' + d.fc_rx_pkts + ' | TX ' + d.fc_tx_pkts;
      const tEl = document.getElementById('tag');
      if (d.tag_id > 0) {
        tEl.textContent = 'ID ' + d.tag_id + ' 已鎖定';
        tEl.className = 'ok';
      } else {
        tEl.textContent = '搜尋中 (對準 ID 27 / 37)';
        tEl.className = 'warn';
      }
      document.getElementById('px').textContent = (d.fwd_m >= 0 ? '+' : '') + d.fwd_m.toFixed(3) + ' m';
      document.getElementById('py').textContent = (d.right_m >= 0 ? '+' : '') + d.right_m.toFixed(3) + ' m';
      document.getElementById('pz').textContent = d.down_m.toFixed(3) + ' m';
    }
  } catch (e) {}
  setTimeout(pollMeta, 200);
}

function drawLoop() {
  const img = new Image();
  img.onload = () => {
    ctx.drawImage(img, 0, 0, 640, 480);
    // Draw center crosshair
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.65)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(320, 0); ctx.lineTo(320, 480);
    ctx.moveTo(0, 240); ctx.lineTo(640, 240);
    ctx.stroke();

    // Draw ArUco quad if valid (scale 320x240 -> 640x480 = 2x)
    if (latestMeta && latestMeta.tag_id > 0 && latestMeta.corners[0] >= 0) {
      const c = latestMeta.corners;
      ctx.strokeStyle = '#4ade80';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(c[0]*2, c[1]*2);
      ctx.lineTo(c[2]*2, c[3]*2);
      ctx.lineTo(c[4]*2, c[5]*2);
      ctx.lineTo(c[6]*2, c[7]*2);
      ctx.closePath();
      ctx.stroke();

      // Highlight TL corner (orientation reference)
      ctx.fillStyle = '#f43f5e';
      ctx.beginPath();
      ctx.arc(c[0]*2, c[1]*2, 6, 0, Math.PI*2);
      ctx.fill();

      const cx = (c[0]+c[2]+c[4]+c[6]) * 0.5;
      const cy = (c[1]+c[3]+c[5]+c[7]) * 0.5;
      ctx.fillStyle = '#4ade80';
      ctx.font = 'bold 16px system-ui';
      ctx.fillText('ArUco ID ' + latestMeta.tag_id + ' (' + latestMeta.down_m.toFixed(2) + 'm)', cx + 8, cy - 8);
    }
    setTimeout(drawLoop, 45);
  };
  img.onerror = () => setTimeout(drawLoop, 150);
  img.src = '/frame.jpg?t=' + Date.now();
}

pollMeta();
drawLoop();
</script>
</body>
</html>
"""


class ViewerHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        return

    def do_GET(self):
        if self.path.startswith("/frame.jpg"):
            with STATE.lock:
                jpg = STATE.latest_jpeg
            if not jpg:
                self.send_response(204)
                self.end_headers()
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(jpg)))
            self.end_headers()
            self.wfile.write(jpg)
        elif self.path.startswith("/meta"):
            with STATE.lock:
                body = json.dumps(STATE.meta).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        else:
            body = HTML_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(body)

    def do_POST(self):
        if self.path.startswith("/pingfc"):
            with STATE.lock:
                STATE.pending_cmd = b"PINGFC\r\n"
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b"OK")
        else:
            self.send_response(404)
            self.end_headers()


def serial_worker(port: str):
    buf = bytearray()
    last_lease_t = 0.0
    fps_count = 0
    fps_t0 = time.time()

    was_waiting = False
    while True:
        try:
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = 921600  # USB CDC ignores UART baud and runs at full USB speed
            ser.timeout = 0.05
            ser.dtr = True
            ser.rts = False
            ser.open()
            was_waiting = False
            with STATE.lock:
                STATE.meta["connected_usb"] = True
                STATE.meta["port"] = port
            print(f"[USB-VIEWER] Connected to {port} (Zero-RF Wired Stream Active)", flush=True)

            while True:
                now = time.time()
                if now - last_lease_t >= 0.8:
                    ser.write(b"VIEW\r\n")
                    last_lease_t = now

                with STATE.lock:
                    cmd = STATE.pending_cmd
                    STATE.pending_cmd = None
                if cmd:
                    ser.write(cmd)

                chunk = ser.read(8192)
                if chunk:
                    buf.extend(chunk)

                while True:
                    idx = buf.find(MAGIC)
                    if idx < 0:
                        if len(buf) > 4:
                            del buf[:-4]
                        break
                    if idx > 0:
                        del buf[:idx]
                    if len(buf) < HDR_SIZE:
                        break

                    unpacked = struct.unpack(HDR_FMT, buf[:HDR_SIZE])
                    jpeg_len = unpacked[1]
                    if jpeg_len == 0 or jpeg_len > 65536:
                        del buf[:4]
                        continue
                    if len(buf) < HDR_SIZE + jpeg_len:
                        break

                    jpg = bytes(buf[HDR_SIZE : HDR_SIZE + jpeg_len])
                    del buf[: HDR_SIZE + jpeg_len]

                    fps_count += 1
                    dt = now - fps_t0
                    cur_usb_fps = None
                    if dt >= 1.0:
                        cur_usb_fps = fps_count / dt
                        fps_count = 0
                        fps_t0 = now

                    if len(jpg) >= 4 and jpg[0] == 0xFF and jpg[1] == 0xD8:
                        mode_num = unpacked[10]
                        with STATE.lock:
                            STATE.latest_jpeg = jpg
                            m = STATE.meta
                            m["frame_seq"] = unpacked[2]
                            m["sensor_pid_hex"] = f"0x{unpacked[3]:04X}"
                            m["fc_connected"] = bool(unpacked[4])
                            m["fc_locked"] = bool(unpacked[5])
                            m["tx_gpio"] = unpacked[6]
                            m["rx_gpio"] = unpacked[7]
                            m["uart_baud"] = unpacked[8]
                            m["fc_sysid"] = unpacked[9]
                            m["fc_armed"] = bool(unpacked[10])
                            m["fc_mode"] = COPTER_MODES.get(unpacked[11], f"MODE_{unpacked[11]}")
                            m["tag_id"] = unpacked[12]
                            m["fwd_m"] = round(unpacked[13], 4)
                            m["right_m"] = round(unpacked[14], 4)
                            m["down_m"] = round(unpacked[15], 4)
                            m["vision_fps"] = round(unpacked[16], 1)
                            m["fc_rx_pkts"] = unpacked[17]
                            m["fc_tx_pkts"] = unpacked[18]
                            m["corners"] = list(unpacked[19:27])
                            m["jpeg_bytes"] = len(jpg)
                            if cur_usb_fps is not None:
                                m["usb_fps"] = round(cur_usb_fps, 1)

        except Exception as e:
            with STATE.lock:
                STATE.meta["connected_usb"] = False
            if not was_waiting:
                print(f"[USB-VIEWER] Waiting for {port}: {e}", flush=True)
                was_waiting = True
            time.sleep(1.0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM35", help="Camera XIAO ESP32-S3 USB port (default: COM35)")
    parser.add_argument("--http-port", type=int, default=8088, help="Local HTTP viewer port (default: 8088)")
    args = parser.parse_args()

    t = threading.Thread(target=serial_worker, args=(args.port,), daemon=True)
    t.start()

    srv = ThreadingHTTPServer(("127.0.0.1", args.http_port), ViewerHandler)
    print(f"=== Wired Vision Viewer Ready: http://127.0.0.1:{args.http_port} (USB {args.port}, Wi-Fi OFF) ===", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
