import cv2
import numpy as np
import serial
import struct
import time

# ==================== 設定區 ====================
PORT = 'COM7'
BAUD = 115200
MARKER_SIZE_MM = 50.0  # 實體標記大小 (已改為您指定的 50.0 mm)
# ===============================================

# 1. 簡易相機校正矩陣 (VGA 640x480)
camera_matrix = np.array([
    [560.0,   0.0, 320.0],
    [  0.0, 560.0, 240.0],
    [  0.0,   0.0,   1.0]
], dtype=np.float32)

dist_coeffs = np.zeros((5, 1), dtype=np.float32)

# 2. 定義要並行檢測的多個字典，確保能找出它是哪一種
detectors = {
    "Original ArUco": cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL),
        cv2.aruco.DetectorParameters()
    ),
    "ArUco 4x4 (100)": cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100),
        cv2.aruco.DetectorParameters()
    ),
    "AprilTag 16h5": cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_16H5),
        cv2.aruco.DetectorParameters()
    ),
    "AprilTag 36h11": cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36H11),
        cv2.aruco.DetectorParameters()
    )
}

print(f"嘗試開啟序列埠 {PORT}...")
try:
    ser = serial.Serial(PORT, BAUD, timeout=1)
except Exception as e:
    print(f"無法開啟 {PORT}，請確認是否被其他程式佔用。錯誤資訊: {e}")
    exit(1)

print("連線成功，等待接收影像串流...")

buffer = b''
HEADER = b'\xAA\xBB\xCC\xDD'

# 用於計算 FPS
fps_time = time.time()
fps_count = 0
fps = 0.0

try:
    while True:
        # 讀取序列埠資料並存入 buffer
        data = ser.read(4096)
        if data:
            buffer += data

        # 尋找幀頭部
        while True:
            header_idx = buffer.find(HEADER)
            if header_idx == -1:
                if len(buffer) > 65536:
                    buffer = buffer[-4:]
                break

            if len(buffer) < header_idx + 8:
                break

            len_bytes = buffer[header_idx + 4 : header_idx + 8]
            img_len = struct.unpack('<I', len_bytes)[0]

            total_size = header_idx + 8 + img_len
            if len(buffer) < total_size:
                break

            img_data = buffer[header_idx + 8 : total_size]
            buffer = buffer[total_size:]  # 移除已處理資料

            # 解碼 JPEG 影像
            nparr = np.frombuffer(img_data, np.uint8)
            frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)

            if frame is not None:
                # 測試水平翻轉以修正左右相反問題
                frame = cv2.flip(frame, 1)

                h, w, _ = frame.shape
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                
                # 歷涉所有偵測器進行辨識
                any_detected = False
                for dict_name, det in detectors.items():
                    corners, ids, rejected = det.detectMarkers(gray)
                    if ids is not None:
                        any_detected = True
                        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                        for i, marker_id in enumerate(ids.flatten()):
                            c = corners[i][0]
                            # 1. 計算標記中心點與畫面中心點的偏差像素距離
                            marker_center_x = int(np.mean(c[:, 0]))
                            marker_center_y = int(np.mean(c[:, 1]))
                            img_center_x = w // 2
                            img_center_y = h // 2
                            pixel_dist = np.sqrt((marker_center_x - img_center_x)**2 + (marker_center_y - img_center_y)**2)
                            
                            cv2.circle(frame, (marker_center_x, marker_center_y), 4, (0, 0, 255), -1)
                            cv2.circle(frame, (img_center_x, img_center_y), 4, (255, 0, 0), -1)
                            cv2.line(frame, (marker_center_x, marker_center_y), (img_center_x, img_center_y), (0, 255, 255), 1)

                            # 2. 姿態估算
                            obj_points = np.array([
                                [-MARKER_SIZE_MM / 2.0,  MARKER_SIZE_MM / 2.0, 0.0],
                                [ MARKER_SIZE_MM / 2.0,  MARKER_SIZE_MM / 2.0, 0.0],
                                [ MARKER_SIZE_MM / 2.0, -MARKER_SIZE_MM / 2.0, 0.0],
                                [-MARKER_SIZE_MM / 2.0, -MARKER_SIZE_MM / 2.0, 0.0]
                            ], dtype=np.float32)

                            success, rvec, tvec = cv2.solvePnP(obj_points, corners[i], camera_matrix, dist_coeffs)
                            if success:
                                cv2.drawFrameAxes(frame, camera_matrix, dist_coeffs, rvec, tvec, 50.0)
                                tx, ty, tz = tvec.flatten()
                                vertical_dist = tz / 10.0
                                
                                R, _ = cv2.Rodrigues(rvec)
                                sy = np.sqrt(R[0,0]*R[0,0] + R[1,0]*R[1,0])
                                singular = sy < 1e-6
                                if not singular:
                                    x_angle = np.arctan2(R[2,1], R[2,2]) * 180 / np.pi
                                    y_angle = np.arctan2(-R[2,0], sy) * 180 / np.pi
                                    z_angle = np.arctan2(R[1,0], R[0,0]) * 180 / np.pi
                                else:
                                    x_angle = np.arctan2(-R[1,2], R[1,1]) * 180 / np.pi
                                    y_angle = np.arctan2(-R[2,0], sy) * 180 / np.pi
                                    z_angle = 0

                            # 3公尺 (300cm) 防撞與安全跟隨提示
                            is_too_close = (vertical_dist < 300.0)
                            
                            # 顯示測量結果在畫面上，多個標記時以高度位移避免重疊
                            info_lines = [
                                f"ID: {marker_id} ({dict_name})",
                                f"Pos X/Y/Z: {tx/10:.1f}, {ty/10:.1f}, {tz/10:.1f} cm",
                                f"Dist (Z): {vertical_dist:.1f} cm",
                                f"Angle X/Y/Z: {x_angle:.1f}, {y_angle:.1f}, {z_angle:.1f} deg",
                                f"Center Err: {pixel_dist:.1f} px",
                                "SAFE DISTANCE" if not is_too_close else "COLLISION WARNING!"
                            ]
                            
                            for idx, text in enumerate(info_lines):
                                color = (0, 255, 0)
                                if is_too_close and idx == 5:
                                    # 防撞提示：閃爍紅色文字
                                    color = (0, 0, 255) if int(time.time() * 5) % 2 == 0 else (0, 255, 255)
                                elif is_too_close:
                                    color = (0, 255, 255) # 警告色
                                cv2.putText(frame, text, (10 + i * 200, 20 + idx * 18), 
                                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1, cv2.LINE_AA)
                                
                            if is_too_close:
                                # 繪製紅色邊界框強調警報
                                cv2.rectangle(frame, (10, h - 50), (w - 10, h - 10), (0, 0, 255), -1)
                                cv2.putText(frame, "COLLISION WARNING: DISTANCE < 3.0M!", (15, h - 22), 
                                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)

                if not any_detected:
                    cv2.putText(frame, "Searching for markers...", (10, 20), 
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1, cv2.LINE_AA)

                # 計算 FPS
                fps_count += 1
                now = time.time()
                if now - fps_time >= 1.0:
                    fps = fps_count / (now - fps_time)
                    fps_count = 0
                    fps_time = now
                
                cv2.putText(frame, f"FPS: {fps:.1f}", (w - 80, 20), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)

                # 顯示影像畫面
                cv2.imshow("ESP32-S3 Cam ArUco Tracker", frame)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

except KeyboardInterrupt:
    print("使用者中斷程式")

finally:
    ser.close()
    cv2.destroyAllWindows()
    print("已關閉連接與視窗。")
