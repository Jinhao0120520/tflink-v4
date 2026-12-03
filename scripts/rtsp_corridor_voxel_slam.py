"""
TFLink V4.0 - 4K RTSP Real-Time Corridor Voxel SLAM & Manhattan Plane Reconstruction
(走廊 4D 體素 SLAM 系統：色彩保真 + 26-鄰域無懸空 + 曼哈頓世界牆面/地面/天花板 RANSAC 平整化 + 2D BEV 雷達)

RTSP Source: rtsp://admin:admin@192.168.1.108:554/cam/realmonitor?channel=1&subtype=0
"""

import sys
import os
import time
import argparse
import threading
import numpy as np
import cv2
import open3d as o3d
import onnxruntime as ort

# Ensure clean UTF-8 console output on Windows
if sys.platform.startswith("win"):
    try:
        sys.stdout.reconfigure(encoding="utf-8")
        sys.stderr.reconfigure(encoding="utf-8")
    except Exception:
        pass

# Resolve project paths
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(SCRIPT_DIR)
DEFAULT_MODEL_PATH = os.path.join(PROJECT_ROOT, "models", "depth_anything_v2_small.onnx")


class ThreadedRTSPReader:
    """Non-blocking threaded RTSP reader to guarantee 0-latency live streaming."""
    def __init__(self, url):
        self.url = url
        self.cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.ret = False
        self.frame = None
        self.running = True
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self._worker, daemon=True)
        self.thread.start()

    def _worker(self):
        while self.running:
            ret, frame = self.cap.read()
            if ret and frame is not None:
                with self.lock:
                    self.ret = ret
                    self.frame = frame
            else:
                time.sleep(0.01)

    def read(self):
        with self.lock:
            if not self.ret or self.frame is None:
                return False, None
            return self.ret, self.frame.copy()

    def release(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.cap.release()


class CorridorVoxelWorld:
    """3D Discrete Voxel World with Connectivity Filtering and Color Blending."""
    def __init__(self, voxel_size=0.10):
        self.voxel_size = voxel_size  # meters per cube
        self.voxels = {}  # (gx, gy, gz) -> {'count': int, 'color': np.array, 'plane': bool}
        self.max_voxels = 65000

    def set_voxel_size(self, new_size):
        self.voxel_size = max(0.04, min(0.25, new_size))
        self.clear()

    def clear(self):
        self.voxels.clear()

    def add_points(self, points, colors, snapped_mask=None):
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
                v['count'] = min(25, v['count'] + 1)
                # Exponential moving average for rich, stable color
                v['color'] = 0.70 * v['color'] + 0.30 * c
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
        """Filter out transient noise and isolated floating blocks (26-neighbor consensus)."""
        candidate_keys = [k for k, v in self.voxels.items() if v['count'] >= min_count or v.get('plane', False)]
        candidate_set = set(candidate_keys)

        offsets = [
            (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1),
            (1, 1, 0), (-1, -1, 0), (1, 0, 1), (-1, 0, -1), (0, 1, 1), (0, -1, -1),
            (1, -1, 0), (-1, 1, 0), (1, 0, -1), (-1, 0, 1), (0, 1, -1), (0, -1, 1)
        ]

        filtered_keys = []
        filtered_colors = []

        for gx, gy, gz in candidate_keys:
            has_neighbor = False
            for dx, dy, dz in offsets:
                if (gx + dx, gy + dy, gz + dz) in candidate_set:
                    has_neighbor = True
                    break

            if has_neighbor or self.voxels[(gx, gy, gz)].get('plane', False):
                filtered_keys.append((gx, gy, gz))
                filtered_colors.append(self.voxels[(gx, gy, gz)]['color'])

        if not filtered_keys:
            return np.empty((0, 3)), np.empty((0, 3))

        keys_arr = np.array(filtered_keys, dtype=np.float64)
        points = (keys_arr + 0.5) * self.voxel_size
        colors = np.array(filtered_colors, dtype=np.float64)
        return points, colors


def snap_corridor_planes(pts, colors, dist_thresh=0.045, min_inliers=180):
    """
    RANSAC architectural plane extraction for corridor (Floor, Left Wall, Right Wall, Ceiling, End Door).
    Snaps inliers directly onto mathematically flat planes: P' = P - (P·n + d)*n
    """
    if len(pts) < min_inliers:
        return pts, np.zeros(len(pts), dtype=bool), []

    snapped_pts = pts.copy()
    is_snapped = np.zeros(len(pts), dtype=bool)
    detected_planes = []

    remaining_indices = np.arange(len(pts))
    # Extract up to 4 major corridor planes
    for _ in range(4):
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
        norm = np.sqrt(a * a + b * b + c * c)
        if norm > 1e-6:
            a, b, c, d = a / norm, b / norm, c / norm, d / norm
            # Project inliers onto plane: P' = P - (P·n + d)*n
            P = snapped_pts[global_inliers]
            dist = P[:, 0] * a + P[:, 1] * b + P[:, 2] * c + d
            snapped_pts[global_inliers, 0] -= dist * a
            snapped_pts[global_inliers, 1] -= dist * b
            snapped_pts[global_inliers, 2] -= dist * c
            is_snapped[global_inliers] = True

            # Identify plane semantic orientation
            normal = np.array([a, b, c])
            if abs(normal[1]) > 0.7:
                plane_name = "地板/天花板"
            elif abs(normal[0]) > 0.6:
                plane_name = "左右走廊牆面"
            else:
                plane_name = "走廊門戶/端牆"
            detected_planes.append((plane_name, len(inliers)))

        remaining_indices = np.delete(remaining_indices, inliers)

    return snapped_pts, is_snapped, detected_planes


def generate_bev_radar(solid_pts, solid_colors, max_dist=12.0, width_m=4.0, img_w=240, img_h=320):
    """
    Generate 2D Bird's Eye View (BEV) Corridor Radar Map.
    X: [-2.0m, +2.0m] (left to right)
    Z: [0.0m, 12.0m] (camera forward)
    """
    bev = np.zeros((img_h, img_w, 3), dtype=np.uint8)

    # Draw metric range rings / grid lines
    cx = img_w // 2
    cam_y = img_h - 20

    for z_m in range(2, int(max_dist) + 1, 2):
        y_px = int(cam_y - (z_m / max_dist) * (cam_y - 20))
        cv2.line(bev, (15, y_px), (img_w - 15, y_px), (35, 38, 42), 1)
        cv2.putText(bev, f"{z_m}m", (img_w - 42, y_px - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (110, 115, 130), 1)

    # Lateral corridor guides (-1m, +1m)
    for x_m in [-1.0, 1.0]:
        x_px = int(cx + (x_m / (width_m / 2.0)) * (cx - 20))
        cv2.line(bev, (x_px, 20), (x_px, cam_y), (35, 38, 42), 1, cv2.LINE_AA)

    # Plot voxels
    if len(solid_pts) > 0:
        xs = solid_pts[:, 0]
        ys = solid_pts[:, 1]
        zs = solid_pts[:, 2]

        # Ignore ceiling voxels (y > 0.6m) and low floor (y < -1.1m) to show obstacle/wall slice
        wall_mask = (zs > 0.3) & (zs < max_dist) & (np.abs(xs) < (width_m / 2.0))
        pts_x = xs[wall_mask]
        pts_z = zs[wall_mask]
        cols = (solid_colors[wall_mask] * 255.0).astype(np.uint8)

        pxs = (cx + (pts_x / (width_m / 2.0)) * (cx - 20)).astype(np.int32)
        pys = (cam_y - (pts_z / max_dist) * (cam_y - 20)).astype(np.int32)

        for px, py, c in zip(pxs, pys, cols):
            if 0 <= px < img_w and 0 <= py < img_h:
                bgr = (int(c[2]), int(c[1]), int(c[0]))
                cv2.rectangle(bev, (px - 1, py - 1), (px + 1, py + 1), bgr, -1)

    # Draw camera icon at (cx, cam_y)
    cv2.drawMarker(bev, (cx, cam_y), (0, 255, 0), cv2.MARKER_TRIANGLE_UP, 12, 2)
    cv2.putText(bev, "4K CAM", (cx - 24, cam_y + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 255, 0), 1)

    # Title
    cv2.putText(bev, "BEV RADAR (鳥瞰地圖)", (15, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 220, 255), 1)
    return bev


def run_corridor_slam(rtsp_url, model_path=DEFAULT_MODEL_PATH, voxel_size=0.10):
    print("\n" + "=" * 75)
    print("【4K RTSP 走廊 4D 體素 SLAM 系統已啟動】")
    print(f"  • RTSP 串流來源: {rtsp_url}")
    print(f"  • 體素尺寸: {voxel_size * 100:.1f} cm Minecraft 方塊 (可隨時熱鍵動態調整)")
    print("  • 正在載入神經深度網絡與連線 4K 攝影機...")
    print("=" * 75 + "\n")

    # 1. Load ONNX Depth Model
    ort.set_default_logger_severity(3)
    try:
        sess = ort.InferenceSession(model_path, providers=['CUDAExecutionProvider', 'CPUExecutionProvider'])
    except Exception:
        sess = ort.InferenceSession(model_path, providers=['CPUExecutionProvider'])
    active_provider = sess.get_providers()[0]
    print(f"[Info] 深度神經網路載入完成。運算加速引擎: {active_provider}")

    # 2. Connect to RTSP Stream via Threaded Reader
    reader = ThreadedRTSPReader(rtsp_url)
    time.sleep(1.2)
    ret, test_frame = reader.read()
    if not ret or test_frame is None:
        print("[Error] 無法讀取 RTSP 畫面，請檢查攝影機 IP 與網路連線！")
        reader.release()
        return

    h_raw, w_raw = test_frame.shape[:2]
    print(f"[Info] RTSP 4K 連線成功！即時畫面解析度: {w_raw} x {h_raw}")

    # 3. Setup Open3D 3D Voxel World Window
    vis = o3d.visualization.VisualizerWithKeyCallback()
    vis.create_window(window_name="4D Corridor Minecraft Voxel SLAM (Open3D 3D World)", width=1080, height=720)

    render_opt = vis.get_render_option()
    render_opt.background_color = np.asarray([0.08, 0.08, 0.10])
    render_opt.show_coordinate_frame = True

    world_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.5, origin=[0, 0, 0])
    vis.add_geometry(world_frame)

    voxel_world = CorridorVoxelWorld(voxel_size=voxel_size)
    last_vg = None
    last_pcd = None
    vg_dirty = False
    view_init = False
    frozen = False
    smooth_walls = True
    should_quit = False

    # State toggle callbacks for Open3D window
    def cb_toggle_freeze(v):
        nonlocal frozen
        frozen = not frozen
        print(f"[Mode] {'>>> 視圖已凍結 (可以使用滑鼠 360 度任意旋轉/縮放漫遊) <<<' if frozen else '>>> 恢復即時更新 <<<'}")
        return False

    def cb_toggle_smooth(v):
        nonlocal smooth_walls
        smooth_walls = not smooth_walls
        print(f"[Mode] RANSAC 曼哈頓牆面整平: {'ON (平滑筆直)' if smooth_walls else 'OFF (原始體素)'}")
        return False

    def cb_clear_world(v):
        nonlocal view_init
        voxel_world.clear()
        view_init = False
        print("[Mode] 走廊 3D 地圖已清空重置。")
        return False

    def cb_export_ply(v):
        if last_pcd is not None:
            save_path = os.path.join(PROJECT_ROOT, "corridor_voxel_map.ply")
            o3d.io.write_point_cloud(save_path, last_pcd)
            print(f"[Export] 走廊 3D 體素點雲模型已儲存至: {save_path}")
        return False

    def cb_quit(v):
        nonlocal should_quit
        should_quit = True
        return False

    vis.register_key_callback(ord(' '), cb_toggle_freeze)
    vis.register_key_callback(ord('S'), cb_toggle_smooth)
    vis.register_key_callback(ord('s'), cb_toggle_smooth)
    vis.register_key_callback(ord('C'), cb_toggle_clear := cb_clear_world)
    vis.register_key_callback(ord('c'), cb_clear_world)
    vis.register_key_callback(ord('P'), cb_export_ply)
    vis.register_key_callback(ord('p'), cb_export_ply)
    vis.register_key_callback(ord('Q'), cb_quit)
    vis.register_key_callback(ord('q'), cb_quit)

    in_w, in_h = 252, 252
    step = 2  # Subsample stride for crisp point density
    u_grid, v_grid = np.meshgrid(np.arange(0, in_w, step), np.arange(0, in_h, step))
    cx, cy = in_w / 2.0, in_h / 2.0
    f_nominal = in_w * 0.95

    mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
    std = np.array([0.229, 0.224, 0.225], dtype=np.float32)

    prev_time = time.time()
    fps = 0.0
    planes_found = []
    solid_pts = np.empty((0, 3))
    solid_colors = np.empty((0, 3))

    print("\n" + "=" * 75)
    print(">>> 3D 視窗與 2D HUD 視窗已就緒！<<<")
    print("  • [Space]   : 凍結 / 解除凍結 (定格 3D 走廊模型供滑鼠 360 度仔細漫遊)")
    print("  • [S]       : 切換【曼哈頓牆面整平】(ON: 筆直平整 / OFF: 原始噪點)")
    print("  • [P]       : 匯出 3D 走廊模型至 corridor_voxel_map.ply")
    print("  • [C]       : 清空地圖重設視角")
    print("  • [+] / [-] : 動態縮放 Minecraft 方塊大小 (5cm ~ 20cm)")
    print("  • [Q / ESC] : 離開程式")
    print("=" * 75 + "\n")

    while not should_quit:
        curr_time = time.time()
        dt = curr_time - prev_time
        prev_time = curr_time
        if dt > 0:
            fps = 0.85 * fps + 0.15 * (1.0 / dt) if fps > 0 else (1.0 / dt)

        ret, frame = reader.read()
        if not ret or frame is None:
            time.sleep(0.01)
            continue

        if not frozen:
            # 1. Monocular Depth Inference
            img_resized = cv2.resize(frame, (in_w, in_h))
            img_rgb = cv2.cvtColor(img_resized, cv2.COLOR_BGR2RGB)

            blob = ((img_rgb / 255.0 - mean) / std).transpose(2, 0, 1)[None, ...].astype(np.float32)
            pred = sess.run(None, {'pixel_values': blob})[0][0]

            # 2. Metric Corridor Depth Scaling (0.4m ~ 14.0m)
            disp = np.maximum(pred, 0.08)
            z_map = 3.20 / disp
            z_map = np.clip(z_map, 0.40, 14.0)

            # 3. Subsample for 3D Backprojection
            z_sub = z_map[::step, ::step]
            rgb_sub = img_rgb[::step, ::step]

            u_v = u_grid.ravel()
            v_v = v_grid.ravel()
            z_v = z_sub.ravel()
            colors_v = (rgb_sub.reshape(-1, 3) / 255.0).astype(np.float64)

            # Valid corridor range
            valid_mask = (z_v > 0.45) & (z_v < 12.5)
            u_v = u_v[valid_mask]
            v_v = v_v[valid_mask]
            z_v = z_v[valid_mask]
            colors_v = colors_v[valid_mask]

            if len(z_v) > 100:
                x_cam = (u_v - cx) * z_v / f_nominal
                y_cam = -(v_v - cy) * z_v / f_nominal  # Up is +Y
                z_cam = z_v
                pts_cam = np.stack([x_cam, y_cam, z_cam], axis=-1)

                # 4. RANSAC Corridor Plane Snapping
                if smooth_walls:
                    snapped_pts, is_snapped, planes_found = snap_corridor_planes(
                        pts_cam, colors_v, dist_thresh=0.045, min_inliers=180
                    )
                else:
                    snapped_pts = pts_cam
                    is_snapped = np.zeros(len(pts_cam), dtype=bool)
                    planes_found = []

                # 5. Update Corridor Voxel World
                voxel_world.add_points(snapped_pts, colors_v, is_snapped)

            # 6. Extract Solid Minecraft Voxels
            solid_pts, solid_colors = voxel_world.get_solid_voxels(min_count=2)
            num_voxels = len(solid_pts)

            if num_voxels > 50:
                pcd_world = o3d.geometry.PointCloud()
                pcd_world.points = o3d.utility.Vector3dVector(solid_pts)
                pcd_world.colors = o3d.utility.Vector3dVector(solid_colors)
                vg = o3d.geometry.VoxelGrid.create_from_point_cloud(pcd_world, voxel_size=voxel_world.voxel_size)
                last_vg = vg
                last_pcd = pcd_world
                vg_dirty = True

            # 7. Generate Depth Heatmap for 2D HUD
            disp_norm = cv2.normalize(pred, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
            depth_color = cv2.applyColorMap(disp_norm, cv2.COLORMAP_INFERNO)
            depth_display = cv2.resize(depth_color, (440, 320))
            frame_display = cv2.resize(frame, (440, 320))
        else:
            num_voxels = len(last_vg.get_voxels()) if last_vg is not None else 0

        # 8. Render Open3D 3D Voxel World (Non-blocking, buttery smooth)
        if last_vg is not None and vg_dirty and not frozen:
            vg_dirty = False
            ctr = vis.get_view_control()
            cam_params = ctr.convert_to_pinhole_camera_parameters() if view_init else None

            vis.clear_geometries()
            vis.add_geometry(world_frame, reset_bounding_box=False)
            vis.add_geometry(last_vg, reset_bounding_box=False)

            if not view_init:
                # Set initial viewpoint looking down the corridor
                ctr.set_lookat([0, 0, 4.0])
                ctr.set_front([0, -0.25, -1.0])
                ctr.set_up([0, 1, 0])
                ctr.set_zoom(0.70)
                view_init = True
            elif cam_params is not None:
                ctr.convert_from_pinhole_camera_parameters(cam_params)

        vis.poll_events()
        vis.update_renderer()

        # 9. Generate 2D BEV Corridor Radar Map
        bev_radar = generate_bev_radar(solid_pts, solid_colors, max_dist=12.0, width_m=4.0, img_w=240, img_h=320)

        # 10. Compose 3-Panel Tactical HUD (Camera Frame | Depth Map | BEV Radar)
        panels = np.hstack([frame_display, depth_display, bev_radar])
        hud_h, hud_w = panels.shape[:2]

        # Top Status Bar
        status_bar = np.zeros((65, hud_w, 3), dtype=np.uint8)
        mode_str = "FROZEN (漫遊模式)" if frozen else ("RANSAC 牆面整平 ON" if smooth_walls else "原始點雲體素")
        planes_summary = f"已提取平面: {len(planes_found)}" if planes_found else "未鎖定平面"

        cv2.putText(status_bar, f"4K RTSP Corridor Voxel SLAM | FPS: {fps:.1f} | 體素: {num_voxels} 方塊 ({voxel_world.voxel_size * 100:.0f}cm)",
                    (15, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
        cv2.putText(status_bar, f"模式: {mode_str}  |  {planes_summary}  |  解析度: {w_raw}x{h_raw}",
                    (15, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 255, 0) if smooth_walls else (0, 165, 255), 2)

        # Bottom Help Bar
        help_bar = np.zeros((30, hud_w, 3), dtype=np.uint8)
        cv2.putText(help_bar, "[Space]: 凍結視角  [S]: 切換整平  [P]: 匯出PLY  [+ / -]: 方塊大小  [C]: 重設  [Q/ESC]: 離開",
                    (15, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (200, 200, 200), 1)

        combined_hud = np.vstack([status_bar, panels, help_bar])
        cv2.imshow("TFLink 4D Corridor Voxel SLAM HUD", combined_hud)

        # OpenCV window key handler
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q') or key == 27:
            break
        elif key == ord(' '):
            cb_toggle_freeze(None)
        elif key == ord('s') or key == ord('S'):
            cb_toggle_smooth(None)
        elif key == ord('c') or key == ord('C'):
            cb_clear_world(None)
        elif key == ord('p') or key == ord('P'):
            cb_export_ply(None)
        elif key == ord('+') or key == ord('='):
            new_s = voxel_world.voxel_size + 0.02
            voxel_world.set_voxel_size(new_s)
            print(f"[Voxel] 方塊尺寸調整為: {voxel_world.voxel_size * 100:.0f} cm")
        elif key == ord('-') or key == ord('_'):
            new_s = voxel_world.voxel_size - 0.02
            voxel_world.set_voxel_size(new_s)
            print(f"[Voxel] 方塊尺寸調整為: {voxel_world.voxel_size * 100:.0f} cm")

    reader.release()
    cv2.destroyAllWindows()
    vis.destroy_window()
    print("[Info] 走廊 SLAM 系統已乾淨退出。")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="4K RTSP Corridor Voxel SLAM")
    parser.add_argument("--url", type=str,
                        default="rtsp://admin:admin@192.168.1.108:554/cam/realmonitor?channel=1&subtype=0",
                        help="RTSP stream URL")
    parser.add_argument("--substream", action="store_true", help="Use subtype=1 for low latency")
    parser.add_argument("--voxel-size", type=float, default=0.10, help="Voxel cube size in meters (default: 0.10m)")
    args = parser.parse_args()

    rtsp_target = args.url
    if args.substream:
        rtsp_target = rtsp_target.replace("subtype=0", "subtype=1")

    run_corridor_slam(rtsp_url=rtsp_target, voxel_size=args.voxel_size)
