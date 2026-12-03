import time
import sys
from pymavlink import mavutil
from collections import deque

def main():
    port = 'COM23'
    baud = 115200
    print(f"==================================================")
    print(f"  ArduPilot 實機光流與高度計即時驗證工具")
    print(f"  連線埠: {port} @ {baud} bps")
    print(f"==================================================")
    
    try:
        m = mavutil.mavlink_connection(port, baud=baud)
        print("等待飛控心跳 (Heartbeat)...")
        hb = m.wait_heartbeat(timeout=5)
        if not hb:
            print("錯誤: 無法在 5 秒內收到飛控心跳！")
            return
        print(f"飛控已連線 (系統 ID: {m.target_system}, 組件: {m.target_component})")
    except Exception as e:
        print(f"無法開啟串列埠 {port}: {e}")
        return

    # 要求資料流
    m.mav.request_data_stream_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL, 50, 1
    )

    flow_count = 0
    dist_count = 0
    t_start = time.time()
    last_sec_t = t_start

    cur_flow_x = 0
    cur_flow_y = 0
    cur_flow_qual = 0
    cur_flow_dist = -1.0
    cur_dist_cm = -1
    cur_roll_spd = 0.0
    cur_pitch_spd = 0.0
    cur_yaw_spd = 0.0
    cur_ekf_flags = 0

    flow_hz_history = deque(maxlen=5)
    dist_hz_history = deque(maxlen=5)
    
    last_flow_time = time.time()
    max_flow_gap_ms = 0.0

    print("\n[開始即時監控] (按 Ctrl+C 結束測試)")
    print("-" * 75)
    print(f"{'時間':<7} | {'Flow Rate (Hz)':<14} | {'Flow X/Y (px)':<14} | {'Qual':<5} | {'高度(cm)':<8} | {'陀螺儀(rad/s)':<16} | {'狀態'}")
    print("-" * 75)

    last_print = 0
    sample_duration = 15.0 # 預設先監控 15 秒展示
    start_loop = time.time()

    while time.time() - start_loop < sample_duration:
        msg = m.recv_match(blocking=False)
        now = time.time()

        if msg:
            mtype = msg.get_type()
            if mtype == 'OPTICAL_FLOW':
                gap_ms = (now - last_flow_time) * 1000.0
                if gap_ms > max_flow_gap_ms and last_flow_time > 0:
                    max_flow_gap_ms = gap_ms
                last_flow_time = now
                flow_count += 1
                cur_flow_x = msg.flow_x
                cur_flow_y = msg.flow_y
                cur_flow_qual = msg.quality
                cur_flow_dist = msg.ground_distance
            elif mtype == 'DISTANCE_SENSOR':
                dist_count += 1
                cur_dist_cm = msg.current_distance
            elif mtype == 'ATTITUDE':
                cur_roll_spd = msg.rollspeed
                cur_pitch_spd = msg.pitchspeed
                cur_yaw_spd = msg.yawspeed
            elif mtype == 'EKF_STATUS_REPORT':
                cur_ekf_flags = msg.flags

        if now - last_sec_t >= 1.0:
            flow_hz_history.append(flow_count / (now - last_sec_t))
            dist_hz_history.append(dist_count / (now - last_sec_t))
            flow_count = 0
            dist_count = 0
            last_sec_t = now

        if now - last_print >= 0.25:
            last_print = now
            elapsed = now - t_start
            avg_flow_hz = sum(flow_hz_history)/len(flow_hz_history) if flow_hz_history else 0.0
            
            # 狀態判定
            status_flags = []
            if cur_flow_qual < 30:
                status_flags.append("低品質")
            else:
                status_flags.append("優良")
            if cur_dist_cm < 5:
                status_flags.append("距地過近")
            elif cur_dist_cm > 400:
                status_flags.append("超出量程")

            status_str = "/".join(status_flags)
            flow_str = f"{cur_flow_x:+4d}, {cur_flow_y:+4d}"
            gyro_str = f"R:{cur_roll_spd:+5.2f} P:{cur_pitch_spd:+5.2f}"
            
            print(f"{elapsed:6.1f}s | {avg_flow_hz:5.1f} Hz       | {flow_str:<14} | {cur_flow_qual:4d} | {cur_dist_cm:6d}cm  | {gyro_str:<16} | {status_str}")

    print("-" * 75)
    print(f"\n[驗證總結 (15s 抽樣)]")
    avg_flow_hz = sum(flow_hz_history)/len(flow_hz_history) if flow_hz_history else 0.0
    avg_dist_hz = sum(dist_hz_history)/len(dist_hz_history) if dist_hz_history else 0.0
    print(f"1. 光流平均更新率: {avg_flow_hz:.1f} Hz")
    print(f"2. 測距儀平均更新率: {avg_dist_hz:.1f} Hz")
    print(f"3. 測距儀最新讀數: {cur_dist_cm} cm")
    print(f"4. 最新光流品質 (Quality): {cur_flow_qual}/255")
    print(f"5. 最大封包傳輸間隔 (Gap): {max_flow_gap_ms:.1f} ms")
    if avg_flow_hz >= 10.0 and cur_flow_qual >= 30 and cur_dist_cm > 0:
        print(">> 結果判定: 【通過】光流與測距感測器實體通訊正常，具備定點融合基本條件！")
    else:
        print(">> 結果判定: 【異常/未就緒】請檢查感測器鏡頭遮蔽、光照或排線。")

if __name__ == '__main__':
    main()
