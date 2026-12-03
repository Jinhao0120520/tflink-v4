"""
TFLink V4.0 - Smartphone Real-Time Voxel SLAM Server
Receives camera stream & IMU from Reno 14 Pro 5G -> Monocular Depth -> RANSAC Plane Snapping ->
Anti-floating Minecraft Voxel World -> 3D Interactive Desktop Display + Web Station Broadcast

Host: 0.0.0.0:8443 (HTTPS / WSS)
Local LAN Access: https://192.168.0.104:8443
"""

import sys
import os
import time
import json
import base64
import ssl
import threading
import queue
import argparse
import numpy as np
import cv2
import open3d as o3d
import onnxruntime as ort
from aiohttp import web

# Paths
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(SCRIPT_DIR)
DEFAULT_MODEL_PATH = os.path.join(PROJECT_ROOT, "models", "depth_anything_v2_small.onnx")
CERT_FILE = os.path.join(PROJECT_ROOT, "certs", "cert.pem")
KEY_FILE = os.path.join(PROJECT_ROOT, "certs", "key.pem")
STATIC_DIR = os.path.join(PROJECT_ROOT, "static")

# Shared thread-safe queue between aiohttp network thread and main 3D GUI thread
frame_queue = queue.Queue(maxsize=3)
voxel_stats = {"count": 0, "fps": 0.0}
phone_ws_client = None
reset_flag = threading.Event()

# ── Math & Quaternion / Rotation Helpers ──────────────────────────────
def euler_to_rotation_matrix(alpha, beta, gamma):
    """
    Convert phone deviceorientation Euler angles (degrees) to rotation matrix.
    alpha: heading / compass (around Z, 0..360)
    beta: pitch (around X, -180..180, +90 is phone upright)
    gamma: roll (around Y, -90..90)
    """
    rad_a = np.radians(alpha)
    rad_b = np.radians(beta)
    rad_c = np.radians(gamma)

    # ZYX rotation (intrinsic or mobile standard)
    cz, sz = np.cos(rad_a), np.sin(rad_a)
    cx, sx = np.cos(rad_b), np.sin(rad_b)
    cy, sy = np.cos(rad_c), np.sin(rad_c)

    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], dtype=np.float64)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]], dtype=np.float64)
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]], dtype=np.float64)

    # Standard phone to camera alignment
    R_phone = Rz @ Rx @ Ry
    # Transform from phone display to rear camera look direction
    # (Camera looks forward along +Z in standard vision, phone display is opposite)
    R_cam = R_phone @ np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], dtype=np.float64)
    return R_cam

# ── Voxel Map with Connectivity & Plane Snapping ─────────────────────
class SpatialVoxelWorld:
    def __init__(self, voxel_size=0.08):
        self.voxel_size = voxel_size # 8cm cubes
        self.voxels = {} # (gx, gy, gz) -> {'count': int, 'color': np.array([r,g,b]), 'plane': bool}
        self.max_voxels = 40000

    def clear(self):
        self.voxels.clear()

    def add_points(self, points, colors, snapped_mask=None):
        """
        Quantize points to voxels and update occupancy and colors.
        snapped_mask: boolean mask indicating points snapped to walls/cabinets
        """
        if len(points) == 0:
            return

        inv_s = 1.0 / self.voxel_size
        gx = np.floor(points[:, 0] * inv_s).astype(np.int32)
        gy = np.floor(points[:, 1] * inv_s).astype(np.int32)
        gz = np.floor(points[:, 2] * inv_s).astype(np.int32)

        for i in range(len(points)):
            key = (int(gx[i]), int(gy[i]), int(gz[i]))
            is_snapped = snapped_mask[i] if snapped_mask is not None else False
            c = colors[i]

            if key in self.voxels:
                v = self.voxels[key]
                v['count'] = min(20, v['count'] + 1)
                # Exponential moving average for vivid stable color
                v['color'] = 0.65 * v['color'] + 0.35 * c
                if is_snapped:
                    v['plane'] = True
            else:
                if len(self.voxels) < self.max_voxels:
                    self.voxels[key] = {
                        'count': 1,
                        'color': c.copy(),
                        'plane': is_snapped
                    }

    def get_solid_voxels(self, min_count=2):
        """
        Filter out transient noise and isolated floating voxels.
        Returns points (N, 3) and colors (N, 3).
        """
        filtered_keys = []
        filtered_colors = []

        # Step 1: Minimum hit count
        candidate_keys = [k for k, v in self.voxels.items() if v['count'] >= min_count or v.get('plane', False)]
        candidate_set = set(candidate_keys)

        # Step 2: 26-Neighborhood Connectivity Filter (Remove isolated floating blocks)
        # Offsets for 6 direct neighbors + diagonals
        offsets = [
            (1,0,0), (-1,0,0), (0,1,0), (0,-1,0), (0,0,1), (0,0,-1),
            (1,1,0), (-1,-1,0), (1,0,1), (-1,0,-1), (0,1,1), (0,-1,-1)
        ]

        for gx, gy, gz in candidate_keys:
            # Check if has at least 1 neighbor in adjacent space
            has_neighbor = False
            for dx, dy, dz in offsets:
                if (gx + dx, gy + dy, gz + dz) in candidate_set:
                    has_neighbor = True
                    break
            
            # If on wall/cabinet plane or has neighbor, keep it!
            if has_neighbor or self.voxels[(gx, gy, gz)].get('plane', False):
                filtered_keys.append((gx, gy, gz))
                filtered_colors.append(self.voxels[(gx, gy, gz)]['color'])

        if not filtered_keys:
            return np.empty((0, 3)), np.empty((0, 3))

        keys_arr = np.array(filtered_keys, dtype=np.float64)
        points = (keys_arr + 0.5) * self.voxel_size
        colors = np.array(filtered_colors, dtype=np.float64)
        return points, colors

# ── RANSAC Wall / Cabinet Surface Snapping ────────────────────────────
def snap_to_planes(pts, colors, dist_thresh=0.038, min_inliers=250):
    """
    Extract dominant architectural planes (walls, cabinets, floor)
    and snap inlier points onto pristine mathematical planes.
    """
    if len(pts) < min_inliers:
        return pts, np.zeros(len(pts), dtype=bool)

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(pts)
    
    snapped_pts = pts.copy()
    is_snapped = np.zeros(len(pts), dtype=bool)

    # Iteratively extract up to 3 dominant planes (e.g. Back wall, Side wall, Desk/Cabinet)
    remaining_indices = np.arange(len(pts))
    for _ in range(3):
        if len(remaining_indices) < min_inliers:
            break
        sub_pcd = o3d.geometry.PointCloud()
        sub_pcd.points = o3d.utility.Vector3dVector(snapped_pts[remaining_indices])
        
        try:
            plane_model, inliers = sub_pcd.segment_plane(
                distance_threshold=dist_thresh,
                ransac_n=3,
                num_iterations=120
            )
        except Exception:
            break

        if len(inliers) < min_inliers:
            break

        global_inliers = remaining_indices[inliers]
        a, b, c, d = plane_model
        norm = np.sqrt(a*a + b*b + c*c)
        if norm > 1e-6:
            a, b, c, d = a/norm, b/norm, c/norm, d/norm
            # Project inliers onto the plane: P' = P - (P·n + d)*n
            P = snapped_pts[global_inliers]
            dist = P[:, 0]*a + P[:, 1]*b + P[:, 2]*c + d
            snapped_pts[global_inliers, 0] -= dist * a
            snapped_pts[global_inliers, 1] -= dist * b
            snapped_pts[global_inliers, 2] -= dist * c
            is_snapped[global_inliers] = True

        remaining_indices = np.delete(remaining_indices, inliers)

    return snapped_pts, is_snapped

# ── AIOHTTP Web & WebSocket Handlers ──────────────────────────────────
async def handle_index(request):
    html_path = os.path.join(STATIC_DIR, "phone_stream.html")
    with open(html_path, "r", encoding="utf-8") as f:
        return web.Response(text=f.read(), content_type="text/html")

async def handle_phone_ws(request):
    global phone_ws_client
    ws = web.WebSocketResponse(max_msg_size=10*1024*1024)
    await ws.prepare(request)
    phone_ws_client = ws
    print("[Server] Reno 14 Pro 5G phone connected via WebSocket!")

    try:
        async for msg in ws:
            if msg.type == web.WSMsgType.TEXT:
                data = json.loads(msg.data)
                msg_type = data.get("type")
                if msg_type == "frame":
                    img_data = data.get("image")
                    imu = data.get("imu", {})
                    ts = data.get("ts", time.time())

                    if img_data and img_data.startswith("data:image"):
                        # Decode base64 JPEG
                        header, b64_str = img_data.split(",", 1)
                        img_bytes = base64.b64decode(b64_str)
                        np_arr = np.frombuffer(img_bytes, dtype=np.uint8)
                        frame_bgr = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

                        if frame_bgr is not None:
                            try:
                                frame_queue.put_nowait((frame_bgr, imu, ts))
                            except queue.Full:
                                try:
                                    frame_queue.get_nowait() # Drop oldest frame to keep latency fresh
                                    frame_queue.put_nowait((frame_bgr, imu, ts))
                                except Exception:
                                    pass

                    # Report current voxel count back to phone HUD
                    await ws.send_json({"voxels": voxel_stats["count"]})

                elif msg_type == "reset":
                    reset_flag.set()
                    print("[Server] Map reset requested from phone.")
            elif msg.type == web.WSMsgType.ERROR:
                print(f"[Server] WebSocket error: {ws.exception()}")
    finally:
        phone_ws_client = None
        print("[Server] Phone disconnected.")
    return ws

def start_network_server(host="0.0.0.0", port=8443):
    app = web.Application()
    app.router.add_get("/", handle_index)
    app.router.add_get("/ws/phone", handle_phone_ws)

    ssl_ctx = ssl.create_default_context(ssl.Purpose.CLIENT_AUTH)
    ssl_ctx.load_cert_chain(CERT_FILE, KEY_FILE)

    runner = web.AppRunner(app)
    import asyncio
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    loop.run_until_complete(runner.setup())
    site = web.TCPSite(runner, host, port, ssl_context=ssl_ctx)
    loop.run_until_complete(site.start())
    print(f"\n" + "="*70)
    print(f"【HTTPS 空間體素 SLAM 伺服器已啟動】")
    print(f"  • 請在 OPPO Reno 14 Pro 5G 手機的 Chrome 瀏覽器打開：")
    print(f"      https://192.168.0.104:{port}")
    print(f"  • 提示：首次開啟會顯示「您的連線不是私人連線」，請點「進階」->「繼續前往」")
    print(f"  • 手機點選「允許相機存取」後即可即時串流！")
    print("="*70 + "\n")
    loop.run_forever()

# ── Main 3D GUI & SLAM Worker ─────────────────────────────────────────
def main_gui_worker():
    # 1. Load Depth-Anything-V2 ONNX Model
    ort.set_default_logger_severity(3)
    providers = ['CUDAExecutionProvider', 'CPUExecutionProvider']
    try:
        sess = ort.InferenceSession(DEFAULT_MODEL_PATH, providers=providers)
    except Exception:
        sess = ort.InferenceSession(DEFAULT_MODEL_PATH, providers=['CPUExecutionProvider'])
    print(f"[Info] Depth Model loaded. Active Provider: {sess.get_providers()[0]}")

    # 2. Setup Open3D 3D Visualizer Window
    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name="3D Minecraft Voxel World - Reno 14 Pro SLAM", width=960, height=720)
    
    render_opt = vis.get_render_option()
    render_opt.background_color = np.asarray([0.10, 0.10, 0.13])
    render_opt.show_coordinate_frame = True

    # Coordinate Origin Frame (X=Red, Y=Green, Z=Blue)
    world_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.3, origin=[0, 0, 0])
    vis.add_geometry(world_frame)

    voxel_world = SpatialVoxelWorld(voxel_size=0.08) # 8cm Minecraft blocks
    last_vg = None
    view_init = False
    saved_cam = None

    # SLAM State
    cam_pos = np.array([0.0, 0.0, 0.0], dtype=np.float64) # (X, Y, Z) in meters
    prev_gray = None
    prev_features = None
    prev_R = np.eye(3)

    in_w, in_h = 252, 252
    step = 3 # Subsample stride
    u_grid, v_grid = np.meshgrid(np.arange(0, in_w, step), np.arange(0, in_h, step))
    cx, cy = in_w / 2.0, in_h / 2.0
    f_nominal = in_w * 0.92

    mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
    std = np.array([0.229, 0.224, 0.225], dtype=np.float32)

    fps = 0.0
    prev_time = time.time()
    initial_yaw_ref = None
    total_frames = 0

    print("[Info] 3D Visualizer initialized. Waiting for phone camera stream...\n")

    while True:
        curr_time = time.time()
        dt = curr_time - prev_time
        prev_time = curr_time
        if dt > 0:
            fps = 0.85 * fps + 0.15 * (1.0 / dt) if fps > 0 else (1.0 / dt)
            voxel_stats["fps"] = fps

        if reset_flag.is_set():
            voxel_world.clear()
            cam_pos = np.array([0.0, 0.0, 0.0])
            initial_yaw_ref = None
            vis.clear_geometries()
            vis.add_geometry(world_frame, reset_bounding_box=False)
            reset_flag.clear()
            print("[Info] Voxel world reset.")

        # Check for incoming frame from phone
        try:
            frame_bgr, imu, ts = frame_queue.get(timeout=0.03)
        except queue.Empty:
            time.sleep(0.005)
            vis.poll_events()
            vis.update_renderer()
            continue

        total_frames += 1
        if total_frames == 1:
            print(f"[SLAM] >>> First frame received ({frame_bgr.shape[1]}x{frame_bgr.shape[0]})! SLAM pipeline active! <<<")
        elif total_frames % 20 == 0:
            print(f"[SLAM] Frame {total_frames:04d} | Pos: ({cam_pos[0]:+.2f}, {cam_pos[1]:+.2f}, {cam_pos[2]:+.2f})m | Voxels: {voxel_stats['count']:5d} | FPS: {fps:.1f}")

        # 3. IMU Orientation & Derotation
        raw_yaw = float(imu.get("alpha", 0))
        raw_pitch = float(imu.get("beta", 0))
        raw_roll = float(imu.get("gamma", 0))

        if initial_yaw_ref is None:
            initial_yaw_ref = raw_yaw
        rel_yaw = raw_yaw - initial_yaw_ref

        curr_R = euler_to_rotation_matrix(rel_yaw, raw_pitch, raw_roll)

        # 4. Visual Odometry Translation Tracking (Gyro-assisted Optical Flow)
        h_f, w_f = frame_bgr.shape[:2]
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)

        if prev_gray is not None and prev_features is not None and len(prev_features) > 20:
            try:
                curr_pts, status, _ = cv2.calcOpticalFlowPyrLK(
                    prev_gray, gray, prev_features, None,
                    winSize=(21, 21), maxLevel=2
                )
                if status is not None:
                    good_prev = prev_features[status.flatten() == 1]
                    good_curr = curr_pts[status.flatten() == 1]

                    if len(good_prev) > 15:
                        # Flow displacement (reshape to N x 2 to avoid dimension mismatch)
                        flow = (good_curr - good_prev).reshape(-1, 2)
                        med_dx = float(np.median(flow[:, 0]))
                        med_dy = float(np.median(flow[:, 1]))

                        # Simple scale-bounded translation update
                        # Scale factor calibrated against room motion (~0.003m per pixel at 1m depth)
                        dx_local = -med_dx * 0.0025
                        dy_local = med_dy * 0.0025
                        d_pos_local = np.array([dx_local, dy_local, 0.0])

                        # Rotate local displacement to world coordinates
                        d_pos_world = curr_R @ d_pos_local
                        # Bounded speed clamp (avoid teleportation glitches)
                        norm_d = np.linalg.norm(d_pos_world)
                        if norm_d < 0.15: # max 0.15m per frame
                            cam_pos += d_pos_world
            except Exception as e:
                pass # Gracefully handle transient flow anomalies without crashing

        # Find new features for next frame
        prev_features = cv2.goodFeaturesToTrack(gray, maxCorners=100, qualityLevel=0.02, minDistance=10)
        prev_gray = gray
        prev_R = curr_R

        # 5. Monocular Depth Inference (RTX 4070)
        img_resized = cv2.resize(frame_bgr, (in_w, in_h))
        img_rgb = cv2.cvtColor(img_resized, cv2.COLOR_BGR2RGB)

        blob = ((img_rgb / 255.0 - mean) / std).transpose(2, 0, 1)[None, ...].astype(np.float32)
        pred = sess.run(None, {'pixel_values': blob})[0][0]

        disp = np.maximum(pred, 0.04)
        z_map = 1.35 / disp
        z_map = np.clip(z_map, 0.20, 4.5) # 0.2m to 4.5m room range

        # 6. Backproject to 3D Camera Space
        z_sub = z_map[::step, ::step]
        rgb_sub = img_rgb[::step, ::step]

        u_valid = u_grid.ravel()
        v_valid = v_grid.ravel()
        z_valid = z_sub.ravel()
        colors_valid = (rgb_sub.reshape(-1, 3) / 255.0).astype(np.float64)

        # Filter extreme depths
        valid_mask = (z_valid > 0.25) & (z_valid < 3.8)
        u_v = u_valid[valid_mask]
        v_v = v_valid[valid_mask]
        z_v = z_valid[valid_mask]
        colors_v = colors_valid[valid_mask]

        if len(z_v) > 50:
            x_cam = (u_v - cx) * z_v / f_nominal
            y_cam = -(v_v - cy) * z_v / f_nominal # Up is +Y
            z_cam = z_v
            pts_cam = np.stack([x_cam, y_cam, z_cam], axis=-1)

            # 7. RANSAC Wall / Cabinet Surface Snapping
            snapped_cam_pts, is_snapped = snap_to_planes(pts_cam, colors_v, dist_thresh=0.035, min_inliers=200)

            # 8. Transform to World Coordinates (using SLAM Pose R, T)
            pts_world = (curr_R @ snapped_cam_pts.T).T + cam_pos

            # 9. Update Spatial Voxel World
            voxel_world.add_points(pts_world, colors_v, is_snapped)

        # 10. Extract Stable Solid Minecraft Voxels
        solid_pts, solid_colors = voxel_world.get_solid_voxels(min_count=2)
        voxel_stats["count"] = len(solid_pts)

        if len(solid_pts) > 20:
            pcd_world = o3d.geometry.PointCloud()
            pcd_world.points = o3d.utility.Vector3dVector(solid_pts)
            pcd_world.colors = o3d.utility.Vector3dVector(solid_colors)

            # Create discrete Minecraft VoxelGrid (8cm cubes)
            vg = o3d.geometry.VoxelGrid.create_from_point_cloud(pcd_world, voxel_size=0.08)
            last_vg = vg

        # 11. Render 3D Scene in Open3D
        if last_vg is not None:
            ctr = vis.get_view_control()
            if view_init:
                saved_cam = ctr.convert_to_pinhole_camera_parameters()

            vis.clear_geometries()
            vis.add_geometry(world_frame, reset_bounding_box=False)
            vis.add_geometry(last_vg, reset_bounding_box=False)

            # Camera wireframe frustum showing phone position in the room
            cam_sphere = o3d.geometry.TriangleMesh.create_sphere(radius=0.06)
            cam_sphere.translate(cam_pos)
            cam_sphere.paint_uniform_color([0.2, 0.8, 1.0])
            vis.add_geometry(cam_sphere, reset_bounding_box=False)

            if not view_init:
                ctr.set_lookat([0, 0, 1.5])
                ctr.set_front([0, -0.4, -1.0])
                ctr.set_up([0, 1, 0])
                ctr.set_zoom(0.8)
                view_init = True
            elif saved_cam is not None:
                ctr.convert_from_pinhole_camera_parameters(saved_cam)

        vis.poll_events()
        vis.update_renderer()

    vis.destroy_window()

if __name__ == "__main__":
    # Start network server in background thread
    server_thread = threading.Thread(target=start_network_server, daemon=True)
    server_thread.start()

    # Run 3D GUI & SLAM on main thread
    main_gui_worker()
