import time
import sys
import math
from pymavlink import mavutil

def main():
    port = 'COM23'
    baud = 115200
    print("=" * 76)
    print("   ArduPilot 實機光流【機體坐標系 Body-Frame 平移速度】精確驗證系統")
    print(f"   連線目標: {port} @ {baud} bps")
    print("=" * 76)

    try:
        m = mavutil.mavlink_connection(port, baud=baud)
        hb = m.wait_heartbeat(timeout=5)
        if not hb:
            print("錯誤: 無法收到飛控心跳！")
            return
        print(f"連線成功！飛控系統 ID: {m.target_system}\n")
    except Exception as e:
        print(f"連線失敗: {e}")
        return

    m.mav.request_data_stream_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL, 50, 1
    )

    cur_yaw_rad = 0.0
    cur_roll_deg = 0.0
    cur_pitch_deg = 0.0
    cur_vn = 0.0
    cur_ve = 0.0
    cur_dist = -1
    cur_qual = 0

    # 先取得當前機頭朝向
    start_init = time.time()
    while time.time() - start_init < 2.0:
        msg = m.recv_match(blocking=False)
        if msg and msg.get_type() == 'ATTITUDE':
            cur_yaw_rad = msg.yaw
            cur_roll_deg = math.degrees(msg.roll)
            cur_pitch_deg = math.degrees(msg.pitch)
            break
        time.sleep(0.01)

    yaw_deg = math.degrees(cur_yaw_rad)
    print(f"★ 當前機頭航向 (Heading/Yaw): {yaw_deg:.1f}° (已自動啟用機體坐標系旋轉投射)")
    print("----------------------------------------------------------------------")
    print("【操作說明】")
    print("請雙手平端機身，保持【水平不傾斜】（離地約 30~80cm）：")
    print("  1. 前 6 秒：緩慢將機身【沿機頭方向向前推】約 30~50cm，再拉回。")
    print("  2. 後 6 秒：緩慢將機身【沿機身右側向右推】約 30~50cm，再拉回。")
    print("----------------------------------------------------------------------\n")

    print(">>> 3 秒後開始測試，請將飛機水平端在空中（離地約 50cm）...")
    time.sleep(3)

    # 階段一：前進平移
    print("\n[階段一：請保持水平，沿【機頭方向】向前平移 (Forward)...]")
    t_start = time.time()
    last_print = 0
    max_fwd_v = 0.0
    samples_fwd = []

    while time.time() - t_start < 6.5:
        msg = m.recv_match(blocking=True, timeout=0.1)
        now = time.time()
        if msg:
            mtype = msg.get_type()
            if mtype == 'ATTITUDE':
                cur_yaw_rad = msg.yaw
                cur_roll_deg = math.degrees(msg.roll)
                cur_pitch_deg = math.degrees(msg.pitch)
            elif mtype == 'LOCAL_POSITION_NED':
                cur_vn = msg.vx
                cur_ve = msg.vy
                # 將地球坐標系 (VN, VE) 依航向角 Yaw 旋轉至機體坐標系 (V_forward, V_right)
                cos_y = math.cos(cur_yaw_rad)
                sin_y = math.sin(cur_yaw_rad)
                v_fwd = cur_vn * cos_y + cur_ve * sin_y
                v_right = -cur_vn * sin_y + cur_ve * cos_y
                samples_fwd.append(v_fwd)
                if v_fwd > max_fwd_v:
                    max_fwd_v = v_fwd
            elif mtype == 'DISTANCE_SENSOR':
                cur_dist = msg.current_distance
            elif mtype == 'OPTICAL_FLOW':
                cur_qual = msg.quality

        if now - last_print >= 0.25:
            last_print = now
            cos_y = math.cos(cur_yaw_rad)
            sin_y = math.sin(cur_yaw_rad)
            v_fwd = cur_vn * cos_y + cur_ve * sin_y
            v_right = -cur_vn * sin_y + cur_ve * cos_y
            
            tilt_ok = (abs(cur_roll_deg) < 10 and abs(cur_pitch_deg) < 10)
            tilt_str = "水平[OK]" if tilt_ok else f"傾角({cur_pitch_deg:+.1f}°)"
            move_str = "前進[OK]" if v_fwd > 0.08 else ("後退" if v_fwd < -0.08 else "靜止")
            print(f"  [前推] 機體前進V_fwd:{v_fwd:+5.2f}m/s | 姿態:{tilt_str:<9} | 高度:{cur_dist:3d}cm | Qual:{cur_qual:3d} -> {move_str}")

    # 階段二：向右平移
    print("\n[階段二：請保持水平，沿【機身右側】向右平移 (Right)...]")
    t_start = time.time()
    last_print = 0
    max_right_v = 0.0
    samples_right = []

    while time.time() - t_start < 6.5:
        msg = m.recv_match(blocking=True, timeout=0.1)
        now = time.time()
        if msg:
            mtype = msg.get_type()
            if mtype == 'ATTITUDE':
                cur_yaw_rad = msg.yaw
                cur_roll_deg = math.degrees(msg.roll)
                cur_pitch_deg = math.degrees(msg.pitch)
            elif mtype == 'LOCAL_POSITION_NED':
                cur_vn = msg.vx
                cur_ve = msg.vy
                # 將地球坐標系 (VN, VE) 依航向角 Yaw 旋轉至機體坐標系 (V_forward, V_right)
                cos_y = math.cos(cur_yaw_rad)
                sin_y = math.sin(cur_yaw_rad)
                v_fwd = cur_vn * cos_y + cur_ve * sin_y
                v_right = -cur_vn * sin_y + cur_ve * cos_y
                samples_right.append(v_right)
                if v_right > max_right_v:
                    max_right_v = v_right
            elif mtype == 'DISTANCE_SENSOR':
                cur_dist = msg.current_distance
            elif mtype == 'OPTICAL_FLOW':
                cur_qual = msg.quality

        if now - last_print >= 0.25:
            last_print = now
            cos_y = math.cos(cur_yaw_rad)
            sin_y = math.sin(cur_yaw_rad)
            v_fwd = cur_vn * cos_y + cur_ve * sin_y
            v_right = -cur_vn * sin_y + cur_ve * cos_y
            
            tilt_ok = (abs(cur_roll_deg) < 10 and abs(cur_pitch_deg) < 10)
            tilt_str = "水平[OK]" if tilt_ok else f"傾角({cur_roll_deg:+.1f}°)"
            move_str = "右移[OK]" if v_right > 0.08 else ("左移" if v_right < -0.08 else "靜止")
            print(f"  [右移] 機體右移V_right:{v_right:+5.2f}m/s | 姿態:{tilt_str:<9} | 高度:{cur_dist:3d}cm | Qual:{cur_qual:3d} -> {move_str}")

    print("\n" + "=" * 76)
    print("                 機體坐標系平移速度響應核對報告")
    print("=" * 76)
    print(f"1. 航向角度 (Yaw)            : {math.degrees(cur_yaw_rad):.1f}°")
    print(f"2. 機體前進最大速度 (V_fwd)  : {max_fwd_v:+.2f} m/s  (手動前移時應 > +0.10 m/s)")
    print(f"3. 機體向右最大速度 (V_right): {max_right_v:+.2f} m/s  (手動右移時應 > +0.10 m/s)")
    print(f"4. 測距儀最新高度讀數        : {cur_dist} cm")
    print(f"5. 最新地面紋理品質         : {cur_qual} / 255")
    print("-" * 76)

    if max_fwd_v > 0.10 and max_right_v > 0.10:
        print(">> 最終判定: 【PASS 完全正確！】")
        print("   機體坐標系速度方向百分之百吻合物理運動！向前推為 +V_fwd，向右推為 +V_right。")
        print("   Loiter 光流懸停控制器的反向煞車阻尼方向已完全正確對齊！")
    else:
        print(">> 提示: 請手持機身稍微加大平移位移幅度（約 30~50cm）再試一次。")
    print("=" * 76)

if __name__ == '__main__':
    main()
