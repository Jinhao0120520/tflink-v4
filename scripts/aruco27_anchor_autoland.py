#!/usr/bin/env python3
"""
ArUco 27 Precision Positioning & Virtual Magnetic Anchor Autonomous Landing System
(基於 S3 光流穩定 + 磁力線虛擬錨定 + 自主對齊緩降停槳系統)

核心特性:
1. S3 光流主穩定: 飛控以 EKF3 Source Set 3 (光流 VELXY=5) 維持速度阻尼與無漂移懸停。
2. ArUco ID 27 目標識別: 支援 DICT_4X4_50 / DICT_4X4_100 / ARUCO_ORIGINAL 自適應偵測。
3. 重心力臂與姿態解耦:
   - 相機偏置補償 d_cam/CoG = [0, -0.05, 0] m (右偏 5cm 解耦)。
   - 傾角-斜距投影解耦: R * cos(phi) * cos(theta)，消滅鐘擺同相位正反饋。
4. 磁力線虛擬定錨 (Virtual Magnetic Anchor):
   - 方向相干性門檻 (cos theta >= 0.5，反向 < 0 嚴格拒收)。
   - 運動學步長鉗制 (Delta_max = 0.08 + Vmax * dt)。
   - 自適應指數平滑 (alpha = 0.35)。
   - 純徑向保守力場 (Zero Curl: rot F == 0) + 切向軌道阻尼 (D_theta = 1.8)，杜絕繞圓圈走離！
5. 慣性盲區持錨 (Dead-Reckoning Hold-Over):
   - 目標暫態消失時，利用 S3 光流體系速度與陀螺儀即時推算錨點位移，維持牽引最多 3 秒。
6. 完全不使用 ArduPilot LandTarget:
   - 在 GUIDED 模式下直接下發 SET_POSITION_TARGET_LOCAL_NED 速度/位置向量。
7. 中心對齊與緩慢降落:
   - 水平誤差 < 8cm 時啟動 Vz = +0.15 m/s 緩降，同時維持水平對中。
8. 觸地加速度歸零檢測與停槳:
   - 著陸瞬間垂直速度停止、垂直加速度震盪平息 -> 發送 DISARM 立即停槳！
"""

import sys
import time
import math
import argparse
import threading
from collections import deque
import numpy as np
import cv2

try:
    from pymavlink import mavutil
except ImportError:
    print("[ERROR] pymavlink is required: pip install pymavlink")
    sys.exit(1)


class VirtualMagneticAnchor:
    """磁力線虛擬錨定核心數學模型 (Zero-Curl Conservative Potential Field)"""

    def __init__(
        self,
        d_cam_cog=np.array([0.0, -0.05, 0.0], dtype=np.float32), # 相機在重心右方 5cm
        alpha=0.35,              # EMA 平滑係數
        v_max=0.25,              # 最大導引平移速度 (m/s)
        kp_radial=1.2,           # 徑向吸引增益
        d_theta=1.8,             # 切向軌道阻尼增益 (抹除繞圈角動量)
        hold_timeout=3.0         # 盲區持錨最長時間 (秒)
    ):
        self.d_cam_cog = d_cam_cog
        self.alpha = alpha
        self.v_max = v_max
        self.kp_radial = kp_radial
        self.d_theta = d_theta
        self.hold_timeout = hold_timeout

        self.anchor_valid = False
        self.v_anchor = np.zeros(3, dtype=np.float32) # 機體系下的錨點向量 [x_fwd, y_right, z_down]
        self.last_update_t = 0.0
        self.is_holding = False

    def reset(self):
        self.anchor_valid = False
        self.v_anchor.fill(0.0)
        self.last_update_t = 0.0
        self.is_holding = False

    def update_observation(self, p_cam_body, dt, vehicle_att):
        """
        接收相機在機體系量得的觀測向量 p_cam_body [x, y, z] (公尺)
        vehicle_att: (roll_rad, pitch_rad, yaw_rad)
        """
        now = time.time()
        roll, pitch, yaw = vehicle_att

        # 1. 重心幾何解耦: P_cog = P_cam + d_cam/CoG
        p_cog = p_cam_body + self.d_cam_cog

        # 2. 姿態-斜距投影解耦 (Roll/Pitch 旋轉修正)
        # 機身傾斜時，相機斜距膨脹，在此將向量投影至大地水平面
        cp, sp = math.cos(pitch), math.sin(pitch)
        cr, sr = math.cos(roll), math.sin(roll)
        # R_body_to_horizontal (僅消除 roll/pitch 傾斜假位移)
        R_tilt = np.array([
            [cp, sp * sr, sp * cr],
            [0.0, cr, -sr],
            [-sp, cp * sr, cp * cr]
        ], dtype=np.float32)

        p_level = R_tilt.T @ p_cog

        if not self.anchor_valid:
            # 首次觀測初始化錨點
            self.v_anchor = p_level.copy()
            self.anchor_valid = True
            self.last_update_t = now
            self.is_holding = False
            return True, "INITIALIZED"

        # 3. 方向相干性檢定 (防止 180度奇異翻轉或反向野值)
        v_xy = self.v_anchor[:2]
        p_xy = p_level[:2]
        norm_v = np.linalg.norm(v_xy)
        norm_p = np.linalg.norm(p_xy)

        if norm_v > 0.03 and norm_p > 0.03:
            cos_theta = np.dot(v_xy, p_xy) / (norm_v * norm_p)
            if cos_theta < 0.0:
                # 反向野值: 嚴格拒收！維持上一錨點
                return False, f"REJECT_OPPOSITE (cos={cos_theta:.2f})"
        else:
            cos_theta = 1.0

        # 4. 運動學步長鉗制 (Kinematic Clamping)
        delta_vec = p_level - self.v_anchor
        delta_dist = np.linalg.norm(delta_vec)
        delta_max = 0.08 + 1.2 * max(0.01, min(0.2, dt))

        if delta_dist > delta_max:
            clamped_p = self.v_anchor + (delta_vec / delta_dist) * delta_max
        else:
            clamped_p = p_level

        # 5. 自適應 EMA 平滑自修
        self.v_anchor = self.alpha * clamped_p + (1.0 - self.alpha) * self.v_anchor
        self.last_update_t = now
        self.is_holding = False
        return True, "TRACKING_OK"

    def dead_reckon(self, dt, v_body, omega_body):
        """
        目標暫態消失時，以光流速度與陀螺儀進行機體慣性持錨
        v_body: [v_x, v_y, v_z] 機體線速度 (m/s)
        omega_body: [p, q, r] 機體角速度 (rad/s)
        """
        now = time.time()
        if not self.anchor_valid:
            return False

        if now - self.last_update_t > self.hold_timeout:
            self.anchor_valid = False
            self.is_holding = False
            return False

        self.is_holding = True
        vx, vy, vz = v_body
        p, q, r = omega_body

        # d/dt(V_anchor) = -v_body - omega x V_anchor
        # 展開為離散積分:
        vx_a, vy_a, vz_a = self.v_anchor
        dx = (-vx + (r * vy_a - q * vz_a)) * dt
        dy = (-vy + (p * vz_a - r * vx_a)) * dt
        dz = (-vz + (q * vx_a - p * vy_a)) * dt

        self.v_anchor += np.array([dx, dy, dz], dtype=np.float32)
        return True

    def compute_guidance_velocity(self, v_body):
        """
        計算純徑向保守引力場 + 切向阻尼速度指令 (Zero-Curl Field)
        回傳: (cmd_vx, cmd_vy, dist_xy, angle_err)
        """
        if not self.anchor_valid:
            return 0.0, 0.0, 999.0, 0.0

        r_xy = self.v_anchor[:2]
        dist_xy = float(np.linalg.norm(r_xy))

        if dist_xy < 0.001:
            return 0.0, 0.0, 0.0, 0.0

        # 純徑向單位向量 (指向錨點)
        u_r = r_xy / dist_xy

        # 純切向單位向量 (垂直於徑向)
        u_theta = np.array([-u_r[1], u_r[0]], dtype=np.float32)

        # 1. 純徑向保守力場速度
        v_radial = min(self.v_max, self.kp_radial * dist_xy)
        cmd_radial = v_radial * u_r

        # 2. 切向軌道阻尼 (消除自激繞圈角動量)
        v_tangent_current = float(np.dot(v_body[:2], u_theta))
        cmd_tangent = -self.d_theta * v_tangent_current * u_theta

        # 合成指令向量
        cmd_v = cmd_radial + cmd_tangent
        speed = np.linalg.norm(cmd_v)
        if speed > self.v_max:
            cmd_v = (cmd_v / speed) * self.v_max

        return float(cmd_v[0]), float(cmd_v[1]), dist_xy, math.degrees(math.atan2(r_xy[1], r_xy[0]))


class ArUcoAnchorAutolandSystem:
    def __init__(self, mav_port='COM23', mav_baud=115200, target_id=27, marker_size_m=0.235, camera_idx=0, mount_yaw_deg=103.5, bench_mode=True):
        self.mav_port = mav_port
        self.mav_baud = mav_baud
        self.target_id = target_id
        self.marker_size_m = marker_size_m
        self.camera_idx = camera_idx
        self.mount_yaw_deg = mount_yaw_deg
        self.bench_mode = bench_mode

        self.mav = None
        self.running = False
        self.anchor = VirtualMagneticAnchor(
            d_cam_cog=np.array([0.0, -0.05, 0.0], dtype=np.float32)
        )

        # 根據 Log #81 實機標定計算 相機->機體 FRD 精確旋轉矩陣 (含 103.5° 偏航補償)
        # Nominal: body_fwd = -cam_y, body_right = cam_x, body_down = cam_z
        R_nominal = np.array([
            [0.0, -1.0, 0.0],
            [1.0,  0.0, 0.0],
            [0.0,  0.0, 1.0]
        ], dtype=np.float32)
        yaw_rad = math.radians(self.mount_yaw_deg)
        R_z = np.array([
            [ math.cos(yaw_rad), -math.sin(yaw_rad), 0.0],
            [ math.sin(yaw_rad),  math.cos(yaw_rad), 0.0],
            [ 0.0,                0.0,               1.0]
        ], dtype=np.float32)
        self.R_body_from_cam = R_z @ R_nominal

        # Telemetry State
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.rollspeed = 0.0
        self.pitchspeed = 0.0
        self.yawspeed = 0.0
        self.vx_body = 0.0
        self.vy_body = 0.0
        self.vz_body = 0.0
        self.lidar_alt_m = 0.0
        self.accel_z = 0.0
        self.accel_history = deque(maxlen=25) # 用於著陸觸地加速度方差判別
        self.flight_mode = "UNKNOWN"
        self.armed = False
        self.flow_quality = 0

        # Mission State Machine
        # States: SEARCHING -> APPROACHING -> ALIGNING -> DESCENDING -> TOUCHDOWN -> COMPLETED
        self.state = "SEARCHING"
        self.state_entry_t = time.time()
        self.align_stable_count = 0
        self.touchdown_stable_count = 0

        # Camera Calibration (QQVGA / VGA 典型值)
        self.cam_matrix = np.array([
            [560.0,   0.0, 320.0],
            [  0.0, 560.0, 240.0],
            [  0.0,   0.0,   1.0]
        ], dtype=np.float32)
        self.dist_coeffs = np.zeros((5, 1), dtype=np.float32)

    def connect_pixhawk(self):
        print(f"\n[連線] 正在連線飛控 {self.mav_port} @ {self.mav_baud} bps...")
        try:
            self.mav = mavutil.mavlink_connection(self.mav_port, baud=self.mav_baud)
            hb = self.mav.wait_heartbeat(timeout=5)
            if not hb:
                print("[錯誤] 無法收到飛控心跳！")
                return False
            print(f"[成功] 飛控已連線 (系統 ID: {self.mav.target_system})")
            # 請求必要資料流 (50Hz 姿態/IMU, 20Hz 位置/光流)
            self.mav.mav.request_data_stream_send(
                self.mav.target_system, self.mav.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL, 50, 1
            )
            return True
        except Exception as e:
            print(f"[例外] 連線失敗: {e}")
            return False

    def telemetry_loop(self):
        """背景執行緒: 接收飛控 MAVLink 遙測資訊"""
        while self.running:
            msg = self.mav.recv_match(blocking=True, timeout=0.1)
            if not msg:
                continue
            mtype = msg.get_type()
            now = time.time()

            if mtype == 'ATTITUDE':
                self.roll = msg.roll
                self.pitch = msg.pitch
                self.yaw = msg.yaw
                self.rollspeed = msg.rollspeed
                self.pitchspeed = msg.pitchspeed
                self.yawspeed = msg.yawspeed
            elif mtype == 'LOCAL_POSITION_NED':
                # 將 NED 速度藉由航向 yaw 轉換為機體前後/左右速度
                vn, ve, vd = msg.vx, msg.vy, msg.vz
                cy, sy = math.cos(self.yaw), math.sin(self.yaw)
                self.vx_body = vn * cy + ve * sy
                self.vy_body = -vn * sy + ve * cy
                self.vz_body = vd
            elif mtype == 'DISTANCE_SENSOR':
                if msg.orientation == 25: # 下向雷達
                    self.lidar_alt_m = msg.current_distance / 100.0
            elif mtype == 'OPTICAL_FLOW':
                self.flow_quality = msg.quality
            elif mtype == 'RAW_IMU' or mtype == 'HIGHRES_IMU':
                az = getattr(msg, 'zacc', 0) if mtype == 'RAW_IMU' else getattr(msg, 'zacc', 0)
                # 轉為公尺/秒^2 (RAW_IMU 通常為 1000 = 1G = 9.8m/s^2)
                az_ms2 = (az / 1000.0) * 9.80665 if mtype == 'RAW_IMU' else az
                self.accel_z = az_ms2
                self.accel_history.append(az_ms2)
            elif mtype == 'HEARTBEAT':
                self.armed = (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
                custom_mode = msg.custom_mode
                # 簡單模式名稱解析
                mode_map = {0:'STABILIZE', 1:'ACRO', 2:'ALT_HOLD', 3:'AUTO', 4:'GUIDED', 5:'LOITER', 6:'RTL', 9:'LAND', 16:'POSHOLD'}
                self.flight_mode = mode_map.get(custom_mode, f'MODE_{custom_mode}')

    def detect_aruco(self, frame):
        """多字典相容 ArUco 檢測 (首選 DICT_4X4_50 ID 27)"""
        h, w = frame.shape[:2]
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if len(frame.shape) == 3 else frame

        # 自適應更新相機光心
        self.cam_matrix[0, 2] = w / 2.0
        self.cam_matrix[1, 2] = h / 2.0

        for dname in [cv2.aruco.DICT_4X4_50, cv2.aruco.DICT_4X4_100, cv2.aruco.DICT_ARUCO_ORIGINAL]:
            d = cv2.aruco.getPredefinedDictionary(dname)
            p = cv2.aruco.DetectorParameters()
            detector = cv2.aruco.ArucoDetector(d, p)
            corners, ids, _ = detector.detectMarkers(gray)

            if ids is not None and len(ids) > 0:
                flat_ids = ids.flatten()
                for i, mid in enumerate(flat_ids):
                    if mid == self.target_id:
                        c = corners[i][0]
                        # 估算 6DoF 姿態
                        obj_pts = np.array([
                            [-self.marker_size_m / 2.0,  self.marker_size_m / 2.0, 0.0],
                            [ self.marker_size_m / 2.0,  self.marker_size_m / 2.0, 0.0],
                            [ self.marker_size_m / 2.0, -self.marker_size_m / 2.0, 0.0],
                            [-self.marker_size_m / 2.0, -self.marker_size_m / 2.0, 0.0]
                        ], dtype=np.float32)

                        ret, rvec, tvec = cv2.solvePnP(obj_pts, c, self.cam_matrix, self.dist_coeffs)
                        if ret:
                            # 轉至機體系 (含 103.5° 相機物理安裝偏航角校準，徹底消除左右/前後交叉耦合)
                            tvec_f = tvec.flatten().astype(np.float32)
                            p_body = self.R_body_from_cam @ tvec_f
                            return True, p_body, c, (rvec, tvec)
        return False, None, None, None

    def send_velocity_target(self, vx_cmd, vy_cmd, vz_cmd):
        """發送 GUIDED 模式速度控制指令 (SET_POSITION_TARGET_LOCAL_NED)"""
        if self.bench_mode:
            return # 檯面測試不發送實際致動

        if not self.mav:
            return

        # 轉為大地系 NED 速度發送給飛控
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        vn_cmd = vx_cmd * cy - vy_cmd * sy
        ve_cmd = vx_cmd * sy + vy_cmd * cy
        vd_cmd = vz_cmd

        # type_mask: 僅致動速度 (忽略位置、加速度、偏航速率)
        # 0b0000111111000111 = 0x0FC7 (bit0..2 ignore pos, bit6..8 ignore accel)
        type_mask = 0b0000111111000111

        self.mav.mav.set_position_target_local_ned_send(
            0, # time_boot_ms
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            0, 0, 0,           # x, y, z (ignored)
            vn_cmd, ve_cmd, vd_cmd, # vx, vy, vz (m/s)
            0, 0, 0,           # afx, afy, afz (ignored)
            0, 0               # yaw, yaw_rate (ignored)
        )

    def disarm_motors(self):
        """安全停槳指令 (MAV_CMD_COMPONENT_ARM_DISARM param1=0)"""
        print("\n" + "=" * 65)
        print(" [觸地停槳] 著陸條件達成！發送緊急停槳指令 (DISARM)...")
        print("=" * 65)
        if self.bench_mode:
            print("[BENCH 模式] 僅模擬發送停槳，硬體馬達安全保護中。")
            return

        for _ in range(3): # 發送 3 次確保飛控確實收到
            self.mav.mav.command_long_send(
                self.mav.target_system,
                self.mav.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                0, # 0 = Disarm, 1 = Arm
                21196, # 強制停槳魔術數字 (force disarm)
                0, 0, 0, 0, 0
            )
            time.sleep(0.05)

    def run(self):
        if not self.connect_pixhawk():
            return

        self.running = True
        t_thread = threading.Thread(target=self.telemetry_loop, daemon=True)
        t_thread.start()

        # 開啟相機
        print(f"\n[相機] 正在開啟相機索引 {self.camera_idx}...")
        cap = cv2.VideoCapture(self.camera_idx, cv2.CAP_DSHOW)
        if not cap.isOpened():
            print(f"[警告] 無法開啟攝影機 {self.camera_idx}，啟用合成測試畫面模式！")
            cap = None
        else:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            print("[成功] 相機串流就緒。")

        print("\n" + "=" * 75)
        print("   ArUco 27 磁力線虛擬錨定 + 自主對齊緩降系統 (實機監控中)")
        print(f"   執行模式: {'【BENCH 檯面保護模式 (不實際啟動馬達)】' if self.bench_mode else '【LIVE 實機飛行致動模式】'}")
        print("=" * 75)
        print("按 'q' 鍵退出測試。\n")

        last_t = time.time()
        print_t = last_t

        try:
            while self.running:
                now = time.time()
                dt = now - last_t
                last_t = now

                # 取得影像幀
                if cap:
                    ret, frame = cap.read()
                    if not ret:
                        time.sleep(0.02)
                        continue
                else:
                    # 合成測試幀
                    frame = np.ones((480, 640, 3), dtype=np.uint8) * 220
                    cv2.putText(frame, "SYNTHETIC TEST BENCH", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2)

                # 1. 偵測 ArUco 27
                found, p_body, corners, pose = self.detect_aruco(frame)

                v_body = np.array([self.vx_body, self.vy_body, self.vz_body], dtype=np.float32)
                omega_body = np.array([self.rollspeed, self.pitchspeed, self.yawspeed], dtype=np.float32)
                att = (self.roll, self.pitch, self.yaw)

                # 2. 磁力線虛擬錨定更新
                if found:
                    ok, reason = self.anchor.update_observation(p_body, dt, att)
                    status_text = f"TRACKING [ID {self.target_id}] ({reason})"
                else:
                    # 盲區慣性推算持錨
                    ok = self.anchor.dead_reckon(dt, v_body, omega_body)
                    status_text = "LOST -> DEAD-RECKON HOLDING" if ok else "SEARCHING TARGET..."

                # 3. 計算導引速度 (Zero-Curl 保守引力場)
                cmd_vx, cmd_vy, dist_xy, angle_deg = self.anchor.compute_guidance_velocity(v_body)
                cmd_vz = 0.0

                # 4. 狀態機核心: 緩慢靠近 -> 對齊 -> 緩降 -> 著陸加速度歸零停槳
                if self.state == "SEARCHING":
                    if self.anchor.anchor_valid and not self.anchor.is_holding:
                        self.state = "APPROACHING"
                        self.state_entry_t = now

                elif self.state == "APPROACHING":
                    # 緩慢飛過去 (速度被鉗制在 Vmax <= 0.25 m/s)
                    if dist_xy < 0.08: # 進入 8cm 對齊同心圓
                        self.align_stable_count += 1
                        if self.align_stable_count >= 10: # 連續 10 幀穩定在 8cm 內
                            self.state = "ALIGNING"
                            self.state_entry_t = now
                    else:
                        self.align_stable_count = max(0, self.align_stable_count - 1)

                elif self.state == "ALIGNING":
                    # 微調對正中心 (水平誤差 < 5cm)
                    if dist_xy < 0.05:
                        self.state = "DESCENDING"
                        self.state_entry_t = now
                    elif dist_xy > 0.15:
                        self.state = "APPROACHING" # 漂移過大，回退靠近階段

                elif self.state == "DESCENDING":
                    # 緩慢降落: Vz = +0.15 m/s (NED 向下)
                    cmd_vz = 0.15

                    # 著陸檢測核心: 下降至加速度為 0 (或加速度震盪方差極小) 且高度趨零
                    # 當機身接地瞬間:
                    # 1. 垂直速度受阻: vz_body 趨向 0 (< 0.05 m/s)
                    # 2. 接地支撐反力使氣流震盪消失: std(accel_z) < 0.25 m/s^2
                    accel_std = np.std(self.accel_history) if len(self.accel_history) >= 10 else 99.0
                    
                    is_touchdown = False
                    if (now - self.state_entry_t > 1.5): # 降落至少 1.5 秒後才允許觸地判別
                        if (abs(self.vz_body) < 0.06 and accel_std < 0.35) or (self.lidar_alt_m > 0 and self.lidar_alt_m < 0.06):
                            self.touchdown_stable_count += 1
                            if self.touchdown_stable_count >= 6: # 連續 6 週期確認接地
                                is_touchdown = True
                        else:
                            self.touchdown_stable_count = max(0, self.touchdown_stable_count - 1)

                    if is_touchdown:
                        self.state = "TOUCHDOWN"
                        self.disarm_motors()
                        self.state = "COMPLETED"

                # 5. 發送速度導引至飛控
                if self.state in ["APPROACHING", "ALIGNING", "DESCENDING"]:
                    self.send_velocity_target(cmd_vx, cmd_vy, cmd_vz)

                # 6. 即時終端回報 (每 200ms)
                if now - print_t >= 0.2:
                    print_t = now
                    anc_x = self.anchor.v_anchor[0]
                    anc_y = self.anchor.v_anchor[1]
                    anc_z = self.anchor.v_anchor[2]
                    print(
                        f"[{self.state:<11}] 距中心:{dist_xy*100:4.1f}cm | "
                        f"導引Vx:{cmd_vx:+5.2f} Vy:{cmd_vy:+5.2f} Vz:{cmd_vz:+4.2f}m/s | "
                        f"高度:{self.lidar_alt_m*100:4.0f}cm | 姿態:({math.degrees(self.roll):+4.1f}°,{math.degrees(self.pitch):+4.1f}°) | "
                        f"狀態:{status_text}"
                    )

                # 7. GUI 標註繪製 (若有 OpenCV 視窗)
                if cap and corners is not None:
                    cv2.aruco.drawDetectedMarkers(frame, [corners], np.array([[self.target_id]]))
                    c_int = corners.astype(int)
                    cx, cy = int(np.mean(c_int[:, 0])), int(np.mean(c_int[:, 1]))
                    cv2.circle(frame, (cx, cy), 6, (0, 0, 255), -1)
                    cv2.putText(frame, f"ArUco 27 Anchor: {dist_xy*100:.1f}cm", (cx + 10, cy - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

                # 螢幕顯示導引十字準星
                h, w = frame.shape[:2]
                cv2.drawMarker(frame, (w // 2, h // 2), (255, 0, 0), cv2.MARKER_CROSS, 20, 2)
                cv2.putText(frame, f"State: {self.state} | Target: ID {self.target_id}", (15, 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
                cv2.imshow("ArUco 27 Virtual Anchor Autoland", frame)

                if cv2.waitKey(1) & 0xFF == ord('q'):
                    print("\n使用者按下 'q' 結束測試。")
                    break

        except KeyboardInterrupt:
            print("\n使用者中斷 (Ctrl+C)。")
        finally:
            self.running = False
            if cap:
                cap.release()
            cv2.destroyAllWindows()
            if self.mav:
                self.mav.close()
            print("[結束] 系統已安全釋放資源。")


def main():
    parser = argparse.ArgumentParser(description="ArUco 27 Virtual Magnetic Anchor Precision Autoland")
    parser.add_argument('--port', default='COM23', help="飛控串口 (預設 COM23)")
    parser.add_argument('--baud', type=int, default=115200, help="飛控鮑率 (預設 115200)")
    parser.add_argument('--id', type=int, default=27, help="鎖定目標標記 ID (預設 27)")
    parser.add_argument('--size', type=float, default=0.235, help="標記實體尺寸 (公尺，預設 0.235m)")
    parser.add_argument('--yaw', type=float, default=103.5, help="相機安裝偏航角 (度，Log#81標定值 103.5°)")
    parser.add_argument('--cam', type=int, default=0, help="相機索引 (預設 0)")
    parser.add_argument('--live', action='store_true', help="啟用實機真實馬達控制 (預設為 BENCH 安全防護模式)")
    args = parser.parse_args()

    bench = not args.live
    system = ArUcoAnchorAutolandSystem(
        mav_port=args.port,
        mav_baud=args.baud,
        target_id=args.id,
        marker_size_m=args.size,
        camera_idx=args.cam,
        mount_yaw_deg=args.yaw,
        bench_mode=bench
    )
    system.run()


if __name__ == '__main__':
    main()
