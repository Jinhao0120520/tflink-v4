import os
import sys
import time
import threading
import cv2
import serial
os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil

print("=== ArUco 27 Target & S3/Pixhawk Link Verifier ===")

stop_event = threading.Event()
s3_detected = False
pix_detected = False

def monitor_s3():
    global s3_detected
    try:
        s = serial.Serial('COM15', 115200, timeout=0.1)
        while not stop_event.is_set():
            line = s.readline()
            if line:
                decoded = line.decode('utf-8', errors='replace').strip()
                if '||V ' in decoded or decoded.startswith('V '):
                    if 'V ' in decoded:
                        v_part = decoded[decoded.find('V '):].split()
                        if len(v_part) > 3:
                            tag_id = v_part[2]
                            dist = v_part[7] if len(v_part) > 7 else '0'
                            if tag_id not in ['0', '-1']:
                                s3_detected = True
                                print(f"[S3 DETECTED] Tag ID: {tag_id} | Dist: {dist}m | Raw: {v_part[:8]}")
        s.close()
    except Exception as e:
        print("[S3 Monitor Error]", e)

def monitor_pixhawk():
    global pix_detected
    try:
        m = mavutil.mavlink_connection('COM16', baud=115200)
        m.wait_heartbeat()
        while not stop_event.is_set():
            msg = m.recv_match(type=['LANDING_TARGET', 'STATUSTEXT'], blocking=True, timeout=0.2)
            if msg:
                if msg.get_type() == 'LANDING_TARGET':
                    pix_detected = True
                    print(f"[PIXHAWK MAVLINK] LANDING_TARGET received! Target ID: {msg.target_num}, Angle_X: {msg.angle_x:.2f}, Dist: {msg.distance:.2f}m")
                elif msg.get_type() == 'STATUSTEXT':
                    print(f"[Pixhawk StatusText] {msg.text}")
        m.close()
    except Exception as e:
        print("[Pixhawk Monitor Error]", e)

# Start monitor threads
t1 = threading.Thread(target=monitor_s3, daemon=True)
t2 = threading.Thread(target=monitor_pixhawk, daemon=True)
t1.start()
t2.start()

# Display ArUco 27 window
img = cv2.imread('aruco27_test.png')
cv2.namedWindow('ArUco 27 Target - Show to S3 Camera', cv2.WINDOW_AUTOSIZE)

print("\n>>> 請將 S3 鏡頭對準螢幕上的 ArUco 27 標籤 <<<")
print(">>> 按鍵盤任意鍵或點擊視窗關閉離開 <<<\n")

for i in range(150): # Run for up to 15 seconds
    cv2.imshow('ArUco 27 Target - Show to S3 Camera', img)
    key = cv2.waitKey(100) & 0xFF
    if key != 255: # Key pressed
        break

stop_event.set()
cv2.destroyAllWindows()
print("\nTest finished. S3 Detected Tag:", s3_detected, "| Pixhawk Received LANDING_TARGET:", pix_detected)
