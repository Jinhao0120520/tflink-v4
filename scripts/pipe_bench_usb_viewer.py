#!/usr/bin/env python3
"""
Real-time USB-C Live Video + ArUco Pose HUD for `pipe_bench` (XIAO ESP32-S3 Sense).
Auto-detects any connected ESP32-S3 (`VID:PID=303A:1001`), streams 320x240 grayscale frames
using the firmware's native `SN\n` -> `IMG <seq> 320 240 76800 <adler32>\n<raw>` protocol,
and overlays live `|T` ArUco subpixel polygons, `|P` 3D pose, `|A` FC attitude, and `|V` VISTA status.
"""
import argparse
import json
import re
import struct
import threading
import time
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial
import serial.tools.list_ports

IMG_HDR_RE = re.compile(rb"IMG (\d+) (\d+) (\d+) (\d+) (\d+)\r?\n")


class ViewerState:
    def __init__(self):
        self.lock = threading.Lock()
        self.connected = False
        self.port = ""
        self.serial_num = ""
        self.img_seq = 0
        self.img_w = 320
        self.img_h = 240
        self.latest_gray = b""
        self.img_fps = 0.0
        self.vision_fps = 0.0
        self.tags = []
        self.pose = {"valid": False, "inliers": 0, "x": 0.0, "y": 0.0, "z": 0.0}
        self.att = {"valid": False, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}
        self.vista_q = 0.0
        self.vista_tag = 0
        self.last_update_ms = 0


STATE = ViewerState()

HTML_PAGE = """<!doctype html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<title>XIAO ESP32-S3 Sense 即時視覺影像與 ArUco 定位監看台</title>
<style>
  body { margin:0; font-family: system-ui, -apple-system, sans-serif; background:#0b1120; color:#e2e8f0; }
  .wrap { max-width: 1120px; margin: 16px auto; padding: 0 16px; }
  .topbar { display:flex; justify-content:space-between; align-items:center; background:#1e293b; padding:12px 18px; border-radius:12px; border:1px solid #334155; margin-bottom:14px; }
  .title { font-size:1.15rem; font-weight:700; color:#38bdf8; }
  .badge { padding:6px 14px; border-radius:999px; font-size:0.88rem; font-weight:700; }
  .badge-ok { background:#064e3b; color:#6ee7b7; border:1px solid #059669; }
  .badge-wait { background:#78350f; color:#fde68a; border:1px solid #d97706; }
  .grid { display:grid; grid-template-columns: 668px 1fr; gap:16px; }
  .card { background:#1e293b; border:1px solid #334155; border-radius:12px; padding:14px; }
  .canvas-box { position:relative; width:640px; height:480px; background:#020617; border-radius:8px; overflow:hidden; margin:0 auto; border:1px solid #1e293b; }
  canvas { width:640px; height:480px; display:block; image-rendering: pixelated; }
  .overlay-wait { position:absolute; inset:0; display:flex; flex-direction:column; align-items:center; justify-content:center; background:rgba(2,6,23,0.86); text-align:center; padding:24px; }
  .overlay-wait h2 { margin:0 0 8px; color:#fbbf24; font-size:1.25rem; }
  .overlay-wait p { margin:4px 0; color:#cbd5e1; font-size:0.95rem; }
  .kv { display:flex; justify-content:space-between; align-items:center; padding:8px 0; border-bottom:1px solid #334155; font-size:0.93rem; }
  .kv:last-child { border-bottom:none; }
  .ok { color:#4ade80; font-weight:700; }
  .warn { color:#fbbf24; font-weight:700; }
  code { background:#0f172a; padding:3px 8px; border-radius:6px; color:#7dd3fc; font-size:0.92rem; }
  .tags-list { margin-top:8px; display:flex; flex-wrap:wrap; gap:6px; }
  .tag-pill { background:#065f46; color:#a7f3d0; border:1px solid #10b981; border-radius:6px; padding:3px 8px; font-size:0.84rem; font-weight:700; }
</style>
</head>
<body>
<div class="wrap">
  <div class="topbar">
    <div class="title">📷 XIAO ESP32-S3 Sense (`pipe_bench`) 即時影像與 ArUco 3D 視覺監看台</div>
    <div id="conn_badge" class="badge badge-wait">等待插入視覺 S3 USB-C...</div>
  </div>
  <div class="grid">
    <div class="card">
      <div class="canvas-box">
        <canvas id="cv" width="640" height="480"></canvas>
        <div id="wait_box" class="overlay-wait">
          <h2>請將「有鏡頭的視覺 S3」插上電腦 USB-C</h2>
          <p>系統正在背景自動偵測 USB 連接埠，插上後畫面將於 1 秒內自動跳出！</p>
          <p style="color:#94a3b8;font-size:0.85rem;">（註：此視覺韌體已關閉 Wi-Fi 射頻，即時影像透過 S3 的 USB-C 高速傳輸）</p>
        </div>
      </div>
    </div>
    <div class="card">
      <h3 style="margin:0 0 10px;color:#94a3b8;font-size:0.98rem;">即時視覺辨識與 3D 定位數據</h3>
      <div class="kv"><span>S3 USB 連接埠</span><code id="port">--</code></div>
      <div class="kv"><span>機載辨識幀率 / 畫面串流幀率</span><code id="fps">--</code></div>
      <div class="kv"><span>鎖定 ArUco 標籤</span><span id="tag_summary" class="warn">未偵測</span></div>
      <div id="tags_pills" class="tags-list"></div>
      <div class="kv"><span>融合定位狀態 (`|P`)</span><span id="p_valid" class="warn">無定位</span></div>
      <div class="kv"><span>相對座標 X</span><code id="px">0.000 m</code></div>
      <div class="kv"><span>相對座標 Y</span><code id="py">0.000 m</code></div>
      <div class="kv"><span>相對高度 Z (距離)</span><code id="pz">0.000 m</code></div>
      <div class="kv"><span>VISTA 追蹤品質 (`Q`)</span><code id="vq">0.0 %</code></div>
      <div class="kv"><span>飛控姿態輸入 (`|A`)</span><code id="att">--</code></div>
    </div>
  </div>
</div>
<script>
const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');
const off = document.createElement('canvas');
off.width = 320; off.height = 240;
const offCtx = off.getContext('2d');
const imgData = offCtx.createImageData(320, 240);
let latestMeta = null;
let hasFrame = false;

function drawOverlay() {
  // Crosshair
  ctx.strokeStyle = 'rgba(56,189,248,0.45)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(320, 0); ctx.lineTo(320, 480);
  ctx.moveTo(0, 240); ctx.lineTo(640, 240);
  ctx.stroke();

  if (!latestMeta || !latestMeta.tags) return;
  for (const t of latestMeta.tags) {
    const c = t.corners;
    if (!c || c.length < 8) continue;
    ctx.strokeStyle = '#22c55e';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(c[0]*2, c[1]*2);
    ctx.lineTo(c[2]*2, c[3]*2);
    ctx.lineTo(c[4]*2, c[5]*2);
    ctx.lineTo(c[6]*2, c[7]*2);
    ctx.closePath();
    ctx.stroke();

    // Corner 0 marker (orientation)
    ctx.fillStyle = '#ef4444';
    ctx.beginPath();
    ctx.arc(c[0]*2, c[1]*2, 4, 0, Math.PI*2);
    ctx.fill();

    const cx = (c[0]+c[2]+c[4]+c[6])*0.5;
    const cy = (c[1]+c[3]+c[5]+c[7])*0.5;
    ctx.fillStyle = 'rgba(2,6,23,0.78)';
    ctx.fillRect(cx - 34, cy - 12, 68, 22);
    ctx.fillStyle = '#4ade80';
    ctx.font = 'bold 13px system-ui, sans-serif';
    ctx.fillText('ID ' + t.id, cx - 18, cy + 4);
  }
}

async function pollFrame() {
  try {
    const r = await fetch('/frame.bin?t=' + Date.now(), {cache: 'no-store'});
    if (r.status === 200) {
      const buf = await r.arrayBuffer();
      if (buf.byteLength >= 8 + 76800) {
        const u8 = new Uint8Array(buf, 8, 76800);
        const dst = imgData.data;
        for (let i = 0, j = 0; i < 76800; i++, j += 4) {
          const v = u8[i];
          dst[j] = v; dst[j+1] = v; dst[j+2] = v; dst[j+3] = 255;
        }
        offCtx.putImageData(imgData, 0, 0);
        ctx.imageSmoothingEnabled = false;
        ctx.drawImage(off, 0, 0, 640, 480);
        drawOverlay();
        hasFrame = true;
      }
    }
  } catch (e) {}
  setTimeout(pollFrame, 75);
}

async function pollState() {
  try {
    const r = await fetch('/state?t=' + Date.now(), {cache: 'no-store'});
    const d = await r.json();
    latestMeta = d;
    const badge = document.getElementById('conn_badge');
    const waitBox = document.getElementById('wait_box');
    if (d.connected) {
      badge.textContent = '🟢 已連線 ' + d.port + ' (' + d.serial_num + ')';
      badge.className = 'badge badge-ok';
      waitBox.style.display = 'none';
      if (!hasFrame) {
        ctx.fillStyle = '#020617';
        ctx.fillRect(0, 0, 640, 480);
        drawOverlay();
      }
    } else {
      badge.textContent = '🟠 等待插入視覺 S3 USB-C...';
      badge.className = 'badge badge-wait';
      waitBox.style.display = 'flex';
      hasFrame = false;
    }
    document.getElementById('port').textContent = d.connected ? d.port : '搜尋中...';
    document.getElementById('fps').textContent = d.vision_fps.toFixed(1) + ' FPS (辨識) / ' + d.img_fps.toFixed(1) + ' FPS (影像)';
    const ts = document.getElementById('tag_summary');
    const pills = document.getElementById('tags_pills');
    if (d.tags && d.tags.length > 0) {
      ts.textContent = '已鎖定 ' + d.tags.length + ' 顆標籤';
      ts.className = 'ok';
      pills.innerHTML = d.tags.map(t => `<span class="tag-pill">ID ${t.id} (${t.side_px.toFixed(0)}px, Z=${t.z.toFixed(2)}m)</span>`).join('');
    } else {
      ts.textContent = '畫面無標籤';
      ts.className = 'warn';
      pills.innerHTML = '';
    }
    const pv = document.getElementById('p_valid');
    if (d.pose.valid) {
      pv.textContent = '3D 定位有效 (Inliers: ' + d.pose.inliers + ')';
      pv.className = 'ok';
      document.getElementById('px').textContent = d.pose.x.toFixed(3) + ' m';
      document.getElementById('py').textContent = d.pose.y.toFixed(3) + ' m';
      document.getElementById('pz').textContent = d.pose.z.toFixed(3) + ' m';
    } else {
      pv.textContent = '等待標籤進入視野';
      pv.className = 'warn';
    }
    document.getElementById('vq').textContent = d.vista_q.toFixed(1) + ' %' + (d.vista_tag ? ' (主標籤 ID ' + d.vista_tag + ')' : '');
    document.getElementById('att').textContent = d.att.valid
      ? `R ${d.att.roll.toFixed(1)}° / P ${d.att.pitch.toFixed(1)}° / Y ${d.att.yaw.toFixed(1)}°`
      : '未接飛控或等待姿態';
  } catch (e) {}
  setTimeout(pollState, 120);
}

pollFrame();
pollState();
</script>
</body>
</html>
"""


def parse_telemetry_line(line: str, f_counter: list[int]):
    if not line.startswith("F "):
        return
    f_counter[0] += 1
    tags = []
    for m in re.finditer(r"\|T (\d+) ([^|]+)", line):
        tid = int(m.group(1))
        parts = m.group(2).strip().split()
        if len(parts) >= 24:
            try:
                side_px = float(parts[8])
                tx, ty, tz = float(parts[9]), float(parts[10]), float(parts[11])
                corners = [float(parts[k]) for k in range(16, 24)]
                tags.append({"id": tid, "side_px": side_px, "x": tx, "y": ty, "z": tz, "corners": corners})
            except ValueError:
                pass

    pm = re.search(r"\|P (\d+) (\d+) (\d+) ([^\s]+) ([^\s]+) ([^\s]+)", line)
    pose = {"valid": False, "inliers": 0, "x": 0.0, "y": 0.0, "z": 0.0}
    if pm and pm.group(1) == "1":
        try:
            pose = {
                "valid": True,
                "inliers": int(pm.group(3)),
                "x": float(pm.group(4)),
                "y": float(pm.group(5)),
                "z": float(pm.group(6)),
            }
        except ValueError:
            pass

    am = re.search(r"\|A (\d+) ([^\s]+) ([^\s]+) ([^\s|]+)", line)
    att = {"valid": False, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}
    if am and am.group(1) == "1":
        try:
            att = {
                "valid": True,
                "roll": float(am.group(2)),
                "pitch": float(am.group(3)),
                "yaw": float(am.group(4)),
            }
        except ValueError:
            pass

    vm = re.search(r"\|V \d+ \d+ \d+ \d+ (\d+) ([^\s]+)", line)
    vq = 0.0
    vtag = 0
    if vm:
        try:
            vtag = int(vm.group(1))
            vq = float(vm.group(2))
        except ValueError:
            pass

    with STATE.lock:
        STATE.tags = tags
        STATE.pose = pose
        STATE.att = att
        STATE.vista_q = vq
        STATE.vista_tag = vtag
        STATE.last_update_ms = int(time.time() * 1000)


def find_vision_s3_port(preferred_port: str | None) -> tuple[str | None, str]:
    ports = list(serial.tools.list_ports.comports())
    if preferred_port:
        for p in ports:
            if p.device.upper() == preferred_port.upper():
                return p.device, (p.serial_number or "")
    candidates = []
    for p in ports:
        hwid = (p.hwid or "").upper()
        if "303A:1001" in hwid:
            # Skip known camera-less telemetry radio MAC unless it's the only option
            sn = (p.serial_number or "").upper()
            prio = 1 if "90:70:69:11:76:C4" in sn else 0
            candidates.append((prio, p.device, p.serial_number or ""))
    if not candidates:
        return None, ""
    candidates.sort()
    return candidates[0][1], candidates[0][2]


def serial_worker(preferred_port: str | None):
    while True:
        port, sn = find_vision_s3_port(preferred_port)
        if not port:
            with STATE.lock:
                STATE.connected = False
                STATE.port = ""
                STATE.serial_num = ""
                STATE.vision_fps = 0.0
                STATE.img_fps = 0.0
            time.sleep(0.5)
            continue

        try:
            ser = serial.Serial(port, 115200, timeout=0.05)
            ser.dtr = True
            ser.rts = False
        except Exception:
            time.sleep(0.5)
            continue

        with STATE.lock:
            STATE.connected = True
            STATE.port = port
            STATE.serial_num = sn

        buf = bytearray()
        last_sn_req = 0.0
        awaiting_img = False
        f_counter = [0]
        img_counter = 0
        rate_t0 = time.time()

        try:
            while True:
                now = time.time()
                if not awaiting_img and (now - last_sn_req >= 0.08):
                    ser.write(b"P3SN")
                    last_sn_req = now
                    awaiting_img = True
                elif awaiting_img and (now - last_sn_req >= 0.6):
                    # Timeout safeguard: re-request snap
                    awaiting_img = False

                chunk = ser.read(16384)
                if chunk:
                    buf.extend(chunk)

                # Process buffer: check for IMG header first
                while True:
                    m = IMG_HDR_RE.search(buf)
                    if m:
                        # Parse any text lines before IMG header
                        if m.start() > 0:
                            pre = bytes(buf[: m.start()]).decode("utf-8", errors="ignore")
                            for ln in pre.splitlines():
                                parse_telemetry_line(ln.strip(), f_counter)
                            del buf[: m.start()]
                            continue

                        img_len = int(m.group(4))
                        hdr_end = m.end()
                        if len(buf) < hdr_end + img_len:
                            # Wait for full 76,800 grayscale bytes
                            break

                        seq = int(m.group(1))
                        w = int(m.group(2))
                        h = int(m.group(3))
                        expected_adler = int(m.group(5))
                        raw_img = bytes(buf[hdr_end : hdr_end + img_len])
                        del buf[: hdr_end + img_len]
                        awaiting_img = False

                        if (zlib.adler32(raw_img) & 0xFFFFFFFF) == expected_adler:
                            img_counter += 1
                            with STATE.lock:
                                STATE.img_seq = seq
                                STATE.img_w = w
                                STATE.img_h = h
                                STATE.latest_gray = raw_img
                        continue

                    # No IMG header in buffer: parse complete lines except last partial line
                    nl = buf.rfind(b"\n")
                    if nl == -1:
                        if len(buf) > 131072:
                            buf.clear()
                        break
                    # Keep tail if it might start with "IMG "
                    last_line_start = buf.rfind(b"\n", 0, nl) + 1
                    if buf[last_line_start : last_line_start + 4] == b"IMG ":
                        if last_line_start > 0:
                            text_blk = bytes(buf[:last_line_start]).decode("utf-8", errors="ignore")
                            for ln in text_blk.splitlines():
                                parse_telemetry_line(ln.strip(), f_counter)
                            del buf[:last_line_start]
                        break

                    text_blk = bytes(buf[: nl + 1]).decode("utf-8", errors="ignore")
                    del buf[: nl + 1]
                    for ln in text_blk.splitlines():
                        parse_telemetry_line(ln.strip(), f_counter)
                    break

                if now - rate_t0 >= 1.0:
                    dt = now - rate_t0
                    with STATE.lock:
                        STATE.vision_fps = f_counter[0] / dt
                        STATE.img_fps = img_counter / dt
                    f_counter[0] = 0
                    img_counter = 0
                    rate_t0 = now
        except Exception:
            try:
                ser.close()
            except Exception:
                pass
            with STATE.lock:
                STATE.connected = False
            time.sleep(0.4)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def do_GET(self):
        if self.path == "/" or self.path.startswith("/?"):
            body = HTML_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith("/state"):
            with STATE.lock:
                payload = {
                    "connected": STATE.connected,
                    "port": STATE.port,
                    "serial_num": STATE.serial_num,
                    "img_seq": STATE.img_seq,
                    "img_fps": STATE.img_fps,
                    "vision_fps": STATE.vision_fps,
                    "tags": STATE.tags,
                    "pose": STATE.pose,
                    "att": STATE.att,
                    "vista_q": STATE.vista_q,
                    "vista_tag": STATE.vista_tag,
                }
            body = json.dumps(payload).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith("/frame.bin"):
            with STATE.lock:
                if not STATE.connected or not STATE.latest_gray:
                    self.send_response(204)
                    self.end_headers()
                    return
                hdr = struct.pack("<IHH", STATE.img_seq, STATE.img_w, STATE.img_h)
                body = hdr + STATE.latest_gray
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_response(404)
            self.end_headers()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default=None, help="Optional fixed COM port (auto-detects S3 if omitted)")
    parser.add_argument("--http-port", type=int, default=8088)
    args = parser.parse_args()

    t = threading.Thread(target=serial_worker, args=(args.port,), daemon=True)
    t.start()

    srv = ThreadingHTTPServer(("127.0.0.1", args.http_port), Handler)
    print(f"[VIEWER] Live pipe_bench viewer listening on http://127.0.0.1:{args.http_port}", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
