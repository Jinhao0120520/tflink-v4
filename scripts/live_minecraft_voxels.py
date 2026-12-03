"""
TFLink V4.0 - Monocular 3D Minecraft Voxel World Demo
Real-time webcam -> Depth-Anything-V2 -> 3D Discrete Voxel Grid (Minecraft Cubes)

Features:
- Dual-window display:
    1. OpenCV 2D Camera & Depth Heatmap HUD (real-time FPS, bottle distance, voxel count)
    2. Open3D 3D Minecraft Voxel World (interactive mouse orbit, zoom, pan, voxel blocks)
- Foreground Isolation (Press 'B'): Isolate the plastic bottle/hand (<0.75m), removing the background room!
- Freeze / Snapshot (Press Space): Freeze current 3D voxel model to rotate 360 degrees.
- Voxel Size Tuning (Press '+' or '-'): Adjust Minecraft block size (2cm - 6cm).
- Mirror Mode (Press 'M'): Toggle selfie mirror mode.
- Clear/Reset (Press 'C'): Reset view.
"""

import sys
import os
import time
import argparse
import numpy as np
import cv2
import open3d as o3d
import onnxruntime as ort

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(SCRIPT_DIR)
DEFAULT_MODEL_PATH = os.path.join(PROJECT_ROOT, "models", "depth_anything_v2_small.onnx")

def setup_onnx_model(model_path=None):
    if model_path is None:
        model_path = DEFAULT_MODEL_PATH
    if not os.path.exists(model_path):
        print(f"[Error] Model file not found: {model_path}")
        sys.exit(1)
    
    # Silence verbose provider fallback warnings
    ort.set_default_logger_severity(3)
    
    providers = ['CUDAExecutionProvider', 'CPUExecutionProvider']
    try:
        sess = ort.InferenceSession(model_path, providers=providers)
    except Exception as e:
        sess = ort.InferenceSession(model_path, providers=['CPUExecutionProvider'])
    
    active_provider = sess.get_providers()[0]
    print(f"[Info] Depth Model loaded successfully. Active Provider: {active_provider}")
    return sess

def run_voxel_demo(camera_id=0, model_path=None):
    sess = setup_onnx_model(model_path)
    
    cap = cv2.VideoCapture(camera_id)
    if not cap.isOpened():
        print(f"[Error] Cannot open webcam index {camera_id}")
        return
    
    # Set camera resolution
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    
    # Open3D Visualizer Setup
    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name="3D Minecraft Voxel World (Open3D)", width=800, height=600)
    
    # Visualizer render options
    opt = vis.get_render_option()
    opt.background_color = np.asarray([0.12, 0.12, 0.15]) # Dark slate Minecraft background
    opt.show_coordinate_frame = True
    
    # Coordinate frame
    coord_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2, origin=[0, 0, 0])
    vis.add_geometry(coord_frame)
    
    # Config parameters
    voxel_size = 0.025        # 2.5 cm Minecraft cubes
    isolate_bottle = True     # Default isolate foreground (<0.85m) for crisp object reconstruction
    max_bottle_dist = 0.85    # meters
    mirror_mode = True
    frozen = False
    
    in_w, in_h = 252, 252     # Depth model input resolution (multiple of 14)
    step = 2                  # Pixel stride for point cloud generation
    
    # Pre-create coordinate grid for backprojection
    u_grid, v_grid = np.meshgrid(np.arange(0, in_w, step), np.arange(0, in_h, step))
    cx, cy = in_w / 2.0, in_h / 2.0
    f_nominal = in_w * 0.95   # Webcam focal length approximation
    
    mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
    std = np.array([0.229, 0.224, 0.225], dtype=np.float32)
    
    prev_time = time.time()
    fps = 0.0
    view_initialized = False
    saved_cam_params = None
    last_vg = None
    
    print("\n" + "="*70)
    print("【3D Minecraft 體素即時掃描系統啟動】")
    print("  • 請將【寶特瓶】舉到電腦鏡頭前約 30~60 cm 處！")
    print("  • 操作熱鍵說明：")
    print("      [Space] : 凍結/解除凍結 (定格 3D 模型供 360 度仔細旋轉檢視)")
    print("      [B]     : 切換【寶特瓶特寫/全景】模式 (預設特寫: 濾除背景牆面)")
    print("      [+] / [-]: 調整方塊尺寸 (2cm ~ 6cm)")
    print("      [M]     : 切換鏡像模式")
    print("      [C]     : 重設視角")
    print("      [Q/ESC] : 離開程式")
    print("  • 在 3D 視窗中：滑鼠左鍵拖曳可 360 度旋轉，滾輪縮放，右鍵平移！")
    print("="*70 + "\n")
    
    while True:
        curr_time = time.time()
        dt = curr_time - prev_time
        prev_time = curr_time
        if dt > 0:
            fps = 0.85 * fps + 0.15 * (1.0 / dt) if fps > 0 else (1.0 / dt)
            
        ret, frame = cap.read()
        if not ret:
            print("[Warning] Webcam frame drop")
            time.sleep(0.01)
            continue
            
        if mirror_mode:
            frame = cv2.flip(frame, 1)
            
        h_orig, w_orig = frame.shape[:2]
        
        if not frozen:
            # 1. Preprocess & Run Monocular Depth
            img_resized = cv2.resize(frame, (in_w, in_h))
            img_rgb = cv2.cvtColor(img_resized, cv2.COLOR_BGR2RGB)
            
            blob = ((img_rgb / 255.0 - mean) / std).transpose(2, 0, 1)[None, ...].astype(np.float32)
            pred = sess.run(None, {'pixel_values': blob})[0][0]
            
            # 2. Calibrate Metric Depth
            # pred is disparity (higher = closer). Convert to estimated Z in meters.
            disp = np.maximum(pred, 0.05)
            z_map = 1.30 / disp
            z_map = np.clip(z_map, 0.15, 3.5)
            
            # Sample center distance (where bottle is expected)
            center_dist = float(z_map[in_h//2, in_w//2])
            
            # 3. Subsample for 3D Backprojection
            z_sub = z_map[::step, ::step]
            rgb_sub = img_rgb[::step, ::step]
            
            if isolate_bottle:
                mask = (z_sub > 0.15) & (z_sub < max_bottle_dist)
            else:
                mask = (z_sub > 0.15) & (z_sub < 3.0)
                
            u_valid = u_grid[mask]
            v_valid = v_grid[mask]
            z_valid = z_sub[mask]
            colors_valid = (rgb_sub[mask] / 255.0).astype(np.float64)
            
            if len(z_valid) > 50:
                # 3D Backprojection: Pinhole Model
                x_3d = (u_valid - cx) * z_valid / f_nominal
                y_3d = -(v_valid - cy) * z_valid / f_nominal  # Invert Y so up is +Y
                z_3d = z_valid
                
                pts = np.stack([x_3d, y_3d, z_3d], axis=-1)
                
                # Create Open3D PointCloud
                pcd = o3d.geometry.PointCloud()
                pcd.points = o3d.utility.Vector3dVector(pts)
                pcd.colors = o3d.utility.Vector3dVector(colors_valid)
                
                # Convert to Minecraft Voxel Grid
                vg = o3d.geometry.VoxelGrid.create_from_point_cloud(pcd, voxel_size=voxel_size)
                last_vg = vg
                num_voxels = len(vg.get_voxels())
            else:
                num_voxels = 0
                
            # 4. Generate Depth Color Heatmap for 2D HUD
            disp_norm = cv2.normalize(pred, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
            depth_color = cv2.applyColorMap(disp_norm, cv2.COLORMAP_INFERNO)
            depth_display = cv2.resize(depth_color, (w_orig, h_orig))
        else:
            num_voxels = len(last_vg.get_voxels()) if last_vg is not None else 0
            
        # 5. Update Open3D 3D Voxel Window
        if last_vg is not None:
            ctr = vis.get_view_control()
            if view_initialized:
                saved_cam_params = ctr.convert_to_pinhole_camera_parameters()
                
            vis.clear_geometries()
            vis.add_geometry(coord_frame, reset_bounding_box=False)
            vis.add_geometry(last_vg, reset_bounding_box=False)
            
            if not view_initialized:
                # Set initial camera viewpoint (looking from behind camera slightly above)
                ctr.set_lookat([0, 0, 0.5])
                ctr.set_front([0, -0.3, -1.0])
                ctr.set_up([0, 1, 0])
                ctr.set_zoom(0.7)
                view_initialized = True
            elif saved_cam_params is not None and not frozen:
                ctr.convert_from_pinhole_camera_parameters(saved_cam_params)
                
        vis.poll_events()
        vis.update_renderer()
        
        # 6. Compose 2D HUD
        # Draw reticle on RGB
        cv2.circle(frame, (w_orig//2, h_orig//2), 12, (0, 255, 0), 2)
        cv2.line(frame, (w_orig//2 - 20, h_orig//2), (w_orig//2 + 20, h_orig//2), (0, 255, 0), 1)
        cv2.line(frame, (w_orig//2, h_orig//2 - 20), (w_orig//2, h_orig//2 + 20), (0, 255, 0), 1)
        
        # Combine Side-by-Side: [Webcam RGB | Depth Heatmap]
        hud = np.hstack([frame, depth_display])
        hud_h, hud_w = hud.shape[:2]
        
        # Header Status Bar
        status_bar = np.zeros((70, hud_w, 3), dtype=np.uint8)
        mode_str = "FROZEN (360 Inspect)" if frozen else ("BOTTLE FOCUS (<0.85m)" if isolate_bottle else "FULL ROOM")
        mode_color = (0, 0, 255) if frozen else ((0, 255, 255) if isolate_bottle else (0, 255, 0))
        
        cv2.putText(status_bar, f"FPS: {fps:.1f} | Voxels: {num_voxels} blocks ({voxel_size*100:.1f}cm cubes)", (15, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.putText(status_bar, f"Center Target Dist: {center_dist:.2f} m  |  Mode: {mode_str}", (15, 56),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, mode_color, 2)
        
        # Key Help Bar
        help_bar = np.zeros((35, hud_w, 3), dtype=np.uint8)
        cv2.putText(help_bar, "[Space]: Freeze  [B]: Toggle Focus  [+/-]: Voxel Size  [M]: Mirror  [C]: Reset  [Q]: Exit",
                    (15, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)
        
        combined_display = np.vstack([status_bar, hud, help_bar])
        cv2.imshow("Webcam RGB (Left) & Depth Heatmap (Right)", combined_display)
        
        # Handle Keys
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q') or key == 27:
            break
        elif key == ord(' '):
            frozen = not frozen
            print(f"[Mode] {'>>> FROZEN (You can now rotate around the 3D model with mouse!) <<<' if frozen else '>>> RESUMED LIVE STREAMING <<<'}")
        elif key == ord('b') or key == ord('B'):
            isolate_bottle = not isolate_bottle
            print(f"[Mode] Bottle Isolation: {'ON (<0.85m only)' if isolate_bottle else 'OFF (Full Room)'}")
        elif key == ord('+') or key == ord('='):
            voxel_size = min(0.08, voxel_size + 0.005)
            print(f"[Config] Voxel Size: {voxel_size*100:.1f} cm")
        elif key == ord('-') or key == ord('_'):
            voxel_size = max(0.015, voxel_size - 0.005)
            print(f"[Config] Voxel Size: {voxel_size*100:.1f} cm")
        elif key == ord('m') or key == ord('M'):
            mirror_mode = not mirror_mode
        elif key == ord('c') or key == ord('C'):
            view_initialized = False
            
    cap.release()
    cv2.destroyAllWindows()
    vis.destroy_window()
    print("[Info] Demo exited cleanly.")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Live Monocular 3D Minecraft Voxel World Demo")
    parser.add_argument("--camera", type=int, default=0, help="Webcam device index (default: 0)")
    parser.add_argument("--model", type=str, default=DEFAULT_MODEL_PATH, help="Path to ONNX model")
    args = parser.parse_args()
    
    run_voxel_demo(camera_id=args.camera, model_path=args.model)
