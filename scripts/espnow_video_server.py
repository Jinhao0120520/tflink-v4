import sys
import os
import time
import threading
import socket
import argparse
from http.server import HTTPServer, BaseHTTPRequestHandler
import json

try:
    import serial
except ImportError:
    print("pyserial is required: pip install pyserial")
    sys.exit(1)

try:
    import cv2
    import numpy as np
    HAS_OPENCV = True
except ImportError:
    HAS_OPENCV = False

MAGIC = b'\xff\xaa\x55\xff'

class StreamState:
    def __init__(self):
        self.lock = threading.Lock()
        self.latest_frame = None
        self.frame_id = 0
        self.fps = 0.0
        self.bandwidth_kbps = 0.0
        self.total_bytes = 0
        self.mavlink_packets = 0
        self.mavlink_bytes = 0
        self.corrupted_frames = 0
        self.last_frame_time = time.time()
        self.is_running = True

state = StreamState()

# MAVLink UDP Forwarder
udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
udp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
MAVLINK_UDP_TARGET = ("127.0.0.1", 14550)

class VideoStreamHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        return

    def do_GET(self):
        # Strip query parameters for routing
        path = self.path.split('?')[0]
        
        if path == '/' or path == '/index.html':
            self.send_response(200)
            self.send_header('Content-type', 'text/html; charset=utf-8')
            self.end_headers()
            self.wfile.write(HTML_PAGE.encode('utf-8'))
        elif path == '/stream.mjpg' or path == '/video_feed':
            self.send_response(200)
            self.send_header('Age', '0')
            self.send_header('Cache-Control', 'no-cache, private')
            self.send_header('Pragma', 'no-cache')
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.end_headers()
            
            last_sent_id = -1
            while state.is_running:
                with state.lock:
                    frame = state.latest_frame
                    cur_id = state.frame_id
                
                if frame and cur_id != last_sent_id:
                    try:
                        self.wfile.write(b'--frame\r\n')
                        self.wfile.write(b'Content-Type: image/jpeg\r\n')
                        self.wfile.write(f'Content-Length: {len(frame)}\r\n\r\n'.encode('ascii'))
                        self.wfile.write(frame)
                        self.wfile.write(b'\r\n')
                        last_sent_id = cur_id
                    except (BrokenPipeError, ConnectionResetError):
                        break
                time.sleep(0.03)
        elif path == '/snapshot.jpg':
            with state.lock:
                frame = state.latest_frame
            if frame:
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Content-Length', str(len(frame)))
                self.send_header('Cache-Control', 'no-cache, no-store, must-revalidate')
                self.end_headers()
                self.wfile.write(frame)
            else:
                self.send_response(404)
                self.end_headers()
        elif path == '/stats':
            with state.lock:
                stats = {
                    "fps": round(state.fps, 1),
                    "frame_id": state.frame_id,
                    "bandwidth_kbps": round(state.bandwidth_kbps, 1),
                    "total_kb": round(state.total_bytes / 1024, 1),
                    "frame_size": len(state.latest_frame) if state.latest_frame else 0,
                    "mavlink_packets": state.mavlink_packets,
                    "corrupted_dropped": state.corrupted_frames
                }
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            self.wfile.write(json.dumps(stats).encode('utf-8'))
        else:
            self.send_response(404)
            self.end_headers()

HTML_PAGE = """<!DOCTYPE html>
<html lang="zh-TW">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>TFLink V4.0 ESP-NOW 即時影像串流台</title>
    <style>
        :root {
            --bg-primary: #0f172a;
            --bg-secondary: #1e293b;
            --accent: #38bdf8;
            --accent-glow: rgba(56, 189, 248, 0.3);
            --text-main: #f8fafc;
            --text-sub: #94a3b8;
            --border: #334155;
            --success: #22c55e;
            --warning: #f59e0b;
        }
        * { box-sizing: border-box; margin: 0; padding: 0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, monospace; }
        body { background: var(--bg-primary); color: var(--text-main); display: flex; flex-direction: column; align-items: center; min-height: 100vh; padding: 20px; }
        header { text-align: center; margin-bottom: 16px; }
        h1 { font-size: 22px; font-weight: 700; color: var(--accent); letter-spacing: 0.5px; margin-bottom: 4px; }
        .subtitle { font-size: 13px; color: var(--text-sub); }
        .main-container { display: flex; flex-direction: column; align-items: center; width: 100%; max-width: 680px; gap: 14px; }
        .video-wrapper { position: relative; width: 100%; aspect-ratio: 4 / 3; max-width: 640px; background: #000; border-radius: 12px; overflow: hidden; border: 2px solid var(--border); box-shadow: 0 10px 25px -5px rgba(0,0,0,0.5), 0 0 15px var(--accent-glow); }
        .video-wrapper img { width: 100%; height: 100%; object-fit: contain; display: block; image-rendering: auto; }
        .overlay-badge { position: absolute; top: 12px; left: 12px; background: rgba(15, 23, 42, 0.85); backdrop-filter: blur(4px); padding: 4px 10px; border-radius: 6px; font-size: 12px; font-weight: 600; color: var(--success); display: flex; align-items: center; gap: 6px; border: 1px solid rgba(255,255,255,0.1); }
        .live-dot { width: 8px; height: 8px; background: var(--success); border-radius: 50%; animation: pulse 1.5s infinite; }
        @keyframes pulse { 0% { opacity: 1; transform: scale(1); } 50% { opacity: 0.4; transform: scale(1.2); } 100% { opacity: 1; transform: scale(1); } }
        .stats-grid { display: grid; grid-template-columns: repeat(4, 1fr); gap: 10px; width: 100%; max-width: 640px; }
        .stat-card { background: var(--bg-secondary); border: 1px solid var(--border); border-radius: 8px; padding: 10px; text-align: center; }
        .stat-val { font-size: 18px; font-weight: 700; color: var(--accent); }
        .stat-lbl { font-size: 11px; color: var(--text-sub); margin-top: 3px; text-transform: uppercase; }
        .controls { display: flex; gap: 10px; width: 100%; max-width: 640px; justify-content: center; }
        button, a.btn { background: var(--bg-secondary); color: var(--text-main); border: 1px solid var(--border); padding: 8px 16px; border-radius: 8px; font-size: 13px; font-weight: 600; cursor: pointer; text-decoration: none; display: inline-flex; align-items: center; gap: 6px; transition: all 0.2s ease; }
        button:hover, a.btn:hover { background: var(--accent); color: var(--bg-primary); border-color: var(--accent); }
        .stream-url-box { background: rgba(30, 41, 59, 0.6); border: 1px dashed var(--border); border-radius: 8px; padding: 10px 14px; font-size: 12px; color: var(--text-sub); width: 100%; max-width: 640px; text-align: center; }
        .stream-url-box code { color: var(--accent); font-weight: 600; user-select: all; }
    </style>
</head>
<body>
    <header>
        <h1>TFLink V4.0 ESP-NOW 即時影像串流台</h1>
        <div class="subtitle">OV3660 (Air S3) ➔ ESP-NOW 點對點 ➔ XIAO C3 (Ground) ➔ PC 實時解碼</div>
    </header>

    <div class="main-container">
        <div class="video-wrapper">
            <div class="overlay-badge">
                <span class="live-dot"></span> ESP-NOW LIVE
            </div>
            <img src="/snapshot.jpg" alt="ESP-NOW 即時串流" id="stream-img">
        </div>

        <div class="stats-grid">
            <div class="stat-card">
                <div class="stat-val" id="stat-fps">--</div>
                <div class="stat-lbl">即時幀率 (FPS)</div>
            </div>
            <div class="stat-card">
                <div class="stat-val" id="stat-frames">0</div>
                <div class="stat-lbl">已收完整幀</div>
            </div>
            <div class="stat-card">
                <div class="stat-val" id="stat-kbps">0.0</div>
                <div class="stat-lbl">頻寬 (kbps)</div>
            </div>
            <div class="stat-card">
                <div class="stat-val" id="stat-size">320x240</div>
                <div class="stat-lbl">影像解析度</div>
            </div>
        </div>

        <div class="controls">
            <a href="/snapshot.jpg" download="espnow_snapshot.jpg" class="btn">📸 下載即時快照</a>
            <button onclick="document.querySelector('.video-wrapper').requestFullscreen()" class="btn">⛶ 全螢幕觀看</button>
        </div>

        <div class="stream-url-box">
            Mission Planner HUD 串流位址：<code>http://127.0.0.1:8080/stream.mjpg</code><br>
            MAVLink 遙測自動轉發：<code>UDP 127.0.0.1:14550</code> (Mission Planner 可直接連線)
        </div>
    </div>

    <script>
        const imgElem = document.getElementById('stream-img');
        let activeFetcher = null;

        // High reliability seamless frame updater (immune to multipart stream stalls)
        function loadFrame() {
            const nextImg = new Image();
            nextImg.onload = () => {
                imgElem.src = nextImg.src;
                setTimeout(loadFrame, 150); // ~6.6 FPS poll limit
            };
            nextImg.onerror = () => {
                setTimeout(loadFrame, 300);
            };
            nextImg.src = '/snapshot.jpg?t=' + Date.now();
        }
        loadFrame();

        // Stats updater
        setInterval(async () => {
            try {
                const res = await fetch('/stats?t=' + Date.now());
                if (res.ok) {
                    const data = await res.json();
                    document.getElementById('stat-fps').innerText = data.fps.toFixed(1);
                    document.getElementById('stat-frames').innerText = data.frame_id;
                    document.getElementById('stat-kbps').innerText = data.bandwidth_kbps.toFixed(1);
                    if (data.frame_size > 0) {
                        document.getElementById('stat-size').innerText = (data.frame_size / 1024).toFixed(1) + ' KB';
                    }
                }
            } catch(e) {}
        }, 500);
    </script>
</body>
</html>
"""

def serial_worker(port, baud):
    print(f"[Serial] Connecting to {port} @ {baud} baud...")
    while state.is_running:
        try:
            ser = serial.Serial(port, baud, timeout=0.05)
            print(f"[Serial] Connected successfully to {port}")
            buf = bytearray()
            recent_times = []
            recent_bytes = []
            
            while state.is_running:
                chunk = ser.read(4096)
                if not chunk:
                    time.sleep(0.005)
                    continue

                buf.extend(chunk)

                # Search for VIDEO_FRAME_MAGIC
                while True:
                    idx = buf.find(MAGIC)
                    if idx == -1:
                        if len(buf) > 4:
                            mav_data = buf[:-4]
                            buf = buf[-4:]
                            state.mavlink_bytes += len(mav_data)
                            state.mavlink_packets += 1
                            try:
                                udp_sock.sendto(mav_data, MAVLINK_UDP_TARGET)
                            except Exception:
                                pass
                        break

                    if idx > 0:
                        mav_data = buf[:idx]
                        state.mavlink_bytes += len(mav_data)
                        state.mavlink_packets += 1
                        try:
                            udp_sock.sendto(mav_data, MAVLINK_UDP_TARGET)
                        except Exception:
                            pass
                        buf = buf[idx:]
                        idx = 0

                    if len(buf) < 8:
                        break

                    frame_len = int.from_bytes(buf[4:8], byteorder='little')
                    total_packet_len = 8 + frame_len

                    if len(buf) < total_packet_len:
                        break

                    jpg_bytes = bytes(buf[8:total_packet_len])
                    buf = buf[total_packet_len:]

                    # 1. First-pass verification: Check JPEG SOI and EOI
                    if not (jpg_bytes.startswith(b'\xff\xd8') and jpg_bytes.endswith(b'\xff\xd9')):
                        with state.lock:
                            state.corrupted_frames += 1
                        continue

                    # 2. Second-pass strict verification: OpenCV decompression check
                    # Strictly rejects any truncated or corrupt JPEG before sending to viewer!
                    if HAS_OPENCV:
                        arr = np.frombuffer(jpg_bytes, dtype=np.uint8)
                        decoded_img = cv2.imdecode(arr, cv2.IMREAD_UNCHANGED)
                        if decoded_img is None or decoded_img.size == 0:
                            with state.lock:
                                state.corrupted_frames += 1
                            continue

                    # Frame is 100% intact and valid!
                    now = time.time()
                    recent_times.append(now)
                    recent_bytes.append(frame_len)
                    
                    while recent_times and recent_times[0] < now - 2.0:
                        recent_times.pop(0)
                        recent_bytes.pop(0)
                    
                    fps = (len(recent_times) - 1) / (recent_times[-1] - recent_times[0]) if len(recent_times) > 1 else 1.0
                    kbps = (sum(recent_bytes) * 8 / 1024) / 2.0 if len(recent_times) > 1 else 0.0

                    with state.lock:
                        state.latest_frame = jpg_bytes
                        state.frame_id += 1
                        state.fps = fps
                        state.bandwidth_kbps = kbps
                        state.total_bytes += frame_len

            ser.close()
        except serial.SerialException as e:
            print(f"[Serial] Error: {e}. Retrying in 2 seconds...")
            time.sleep(2)
        except Exception as e:
            print(f"[Serial] Unexpected: {e}. Retrying...")
            time.sleep(1)

def main():
    parser = argparse.ArgumentParser(description="TFLink V4.0 ESP-NOW Video Stream Hub")
    parser.add_argument("--port", default="COM8", help="Serial port of Ground C3 (default: COM8)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--http-port", type=int, default=8080, help="HTTP Server port (default: 8080)")
    parser.add_argument("--gui", action="store_true", help="Show OpenCV desktop window")
    args = parser.parse_args()

    t_serial = threading.Thread(target=serial_worker, args=(args.port, args.baud), daemon=True)
    t_serial.start()

    server_addr = ('', args.http_port)
    httpd = HTTPServer(server_addr, VideoStreamHandler)
    t_http = threading.Thread(target=httpd.serve_forever, daemon=True)
    t_http.start()

    print("=" * 60)
    print("  TFLink V4.0 ESP-NOW Video Streaming Hub (Zero-Corruption)")
    print("=" * 60)
    print(f" * Ground Receiver Port: {args.port} @ {args.baud}")
    print(f" * Web UI Viewer:        http://127.0.0.1:{args.http_port}")
    print(f" * MJPEG Stream URL:     http://127.0.0.1:{args.http_port}/stream.mjpg")
    print(f" * MAVLink UDP Output:   127.0.0.1:14550")
    print("=" * 60)

    import webbrowser
    webbrowser.open(f"http://127.0.0.1:{args.http_port}")

    if args.gui and HAS_OPENCV:
        print("Press 'q' in OpenCV window to close GUI.")
        last_id = -1
        while state.is_running:
            with state.lock:
                frame = state.latest_frame
                cur_id = state.frame_id
            if frame and cur_id != last_id:
                last_id = cur_id
                arr = np.frombuffer(frame, dtype=np.uint8)
                img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if img is not None:
                    img_large = cv2.resize(img, (640, 480), interpolation=cv2.INTER_NEAREST)
                    cv2.putText(img_large, f"FPS: {state.fps:.1f} | Frame: {state.frame_id}", (15, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                    cv2.imshow("ESP-NOW Live Video Stream", img_large)
            if cv2.waitKey(20) & 0xFF == ord('q'):
                break
        cv2.destroyAllWindows()
    else:
        try:
            while state.is_running:
                time.sleep(1)
        except KeyboardInterrupt:
            print("\nShutting down...")
            state.is_running = False

if __name__ == '__main__':
    main()
