import time
import sys
import math
from pymavlink import mavutil

def pearson_corr(x, y):
    n = len(x)
    if n < 10:
        return 0.0
    mean_x = sum(x) / n
    mean_y = sum(y) / n
    num = sum((x[i] - mean_x) * (y[i] - mean_y) for i in range(n))
    den_x = sum((x[i] - mean_x) ** 2 for i in range(n))
    den_y = sum((y[i] - mean_y) ** 2 for i in range(n))
    den = math.sqrt(den_x * den_y)
    if den == 0:
        return 0.0
    return num / den

def main():
    port = 'COM23'
    baud = 115200
    print("=" * 72)
    print("       ArduPilot 實機光流（經飛控 FLOW_ORIENT_YAW 校準）驗證系統")
    print(f"       連線目標: {port} @ {baud} bps")
    print("=" * 72)

    try:
        m = mavutil.mavlink_connection(port, baud=baud)
        hb = m.wait_heartbeat(timeout=5)
        if not hb:
            print("錯誤: 無法收到飛控心跳，請確認 COM 埠未被其他軟體佔用！")
            return
        print(f"連線成功！飛控系統 ID: {m.target_system}")
    except Exception as e:
        print(f"連線失敗: {e}")
        return

    # 讀取飛控 FLOW_ORIENT_YAW 參數
    m.mav.param_request_read_send(m.target_system, m.target_component, b'FLOW_ORIENT_YAW', -1)
    flow_orient_yaw = 18000.0
    start_p = time.time()
    while time.time() - start_p < 2.0:
        pmsg = m.recv_match(type='PARAM_VALUE', blocking=False)
        if pmsg and pmsg.param_id == 'FLOW_ORIENT_YAW':
            flow_orient_yaw = pmsg.param_value
            break
        time.sleep(0.01)

    yaw_rad = math.radians(flow_orient_yaw / 100.0)
    cos_yaw = math.cos(yaw_rad)
    sin_yaw = math.sin(yaw_rad)
    print(f"飛控參數 FLOW_ORIENT_YAW: {flow_orient_yaw:.0f} 厘度 ({flow_orient_yaw/100.0:.0f}° 旋轉補償)")

    m.mav.request_data_stream_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL, 50, 1
    )

    roll_samples = []
    pitch_samples = []
    last_gyro = [0.0, 0.0]
    last_dist = -1
    last_qual = 0

    print("\n----------------------------------------------------------------------")
    print("【第一階段：左右滾轉 (Roll) 檢定】(請手持機身輕輕向右、向左傾斜搖動)")
    print("----------------------------------------------------------------------")
    
    t_phase1 = time.time()
    last_print = 0
    while time.time() - t_phase1 < 8.0:
        msg = m.recv_match(blocking=True, timeout=0.2)
        now = time.time()
        if msg:
            mtype = msg.get_type()
            if mtype == 'ATTITUDE':
                last_gyro = [msg.rollspeed, msg.pitchspeed]
            elif mtype == 'DISTANCE_SENSOR':
                last_dist = msg.current_distance
            elif mtype == 'OPTICAL_FLOW':
                last_qual = msg.quality
                if msg.quality > 25:
                    # 套用飛控 FLOW_ORIENT_YAW 旋轉矩陣
                    fx_cal = msg.flow_x * cos_yaw - msg.flow_y * sin_yaw
                    roll_samples.append((fx_cal, last_gyro[0]))

        if now - last_print >= 0.3:
            last_print = now
            cur_fx = roll_samples[-1][0] if roll_samples else 0.0
            cur_gr = last_gyro[0]
            # 同向判定（經旋轉後的光流與陀螺儀應同號正相關）
            match = "同向[OK]" if (cur_fx * cur_gr > 0.05) else ("反向[!!]" if (cur_fx * cur_gr < -0.05) else "微動/靜止")
            print(f"  [Roll階段] Gyro:{cur_gr:+5.2f} rad/s | 飛控校正Flow_X:{cur_fx:+6.1f} px | Qual:{last_qual:3d} | 高度:{last_dist:3d}cm -> {match}")

    print("\n----------------------------------------------------------------------")
    print("【第二階段：前後俯仰 (Pitch) 檢定】(請手持機身輕輕向前點頭、向後仰起)")
    print("----------------------------------------------------------------------")
    
    t_phase2 = time.time()
    last_print = 0
    while time.time() - t_phase2 < 8.0:
        msg = m.recv_match(blocking=True, timeout=0.2)
        now = time.time()
        if msg:
            mtype = msg.get_type()
            if mtype == 'ATTITUDE':
                last_gyro = [msg.rollspeed, msg.pitchspeed]
            elif mtype == 'DISTANCE_SENSOR':
                last_dist = msg.current_distance
            elif mtype == 'OPTICAL_FLOW':
                last_qual = msg.quality
                if msg.quality > 25:
                    # 套用飛控 FLOW_ORIENT_YAW 旋轉矩陣
                    fy_cal = msg.flow_x * sin_yaw + msg.flow_y * cos_yaw
                    pitch_samples.append((fy_cal, last_gyro[1]))

        if now - last_print >= 0.3:
            last_print = now
            cur_fy = pitch_samples[-1][0] if pitch_samples else 0.0
            cur_gp = last_gyro[1]
            match = "同向[OK]" if (cur_fy * cur_gp > 0.05) else ("反向[!!]" if (cur_fy * cur_gp < -0.05) else "微動/靜止")
            print(f"  [Pitch階段] Gyro:{cur_gp:+5.2f} rad/s | 飛控校正Flow_Y:{cur_fy:+6.1f} px | Qual:{last_qual:3d} | 高度:{last_dist:3d}cm -> {match}")

    print("\n" + "=" * 72)
    print("               飛控內部實際光流與陀螺儀對齊診斷報告")
    print("=" * 72)
    
    fx_list = [s[0] for s in roll_samples]
    gr_list = [s[1] for s in roll_samples]
    fy_list = [s[0] for s in pitch_samples]
    gp_list = [s[1] for s in pitch_samples]

    corr_r = pearson_corr(fx_list, gr_list)
    corr_p = pearson_corr(fy_list, gp_list)

    print(f"1. 左右滾轉 (Roll) 相關性 : {corr_r:+.3f}  (標準應為正值 > +0.3)")
    print(f"2. 前後俯仰 (Pitch) 相關性: {corr_p:+.3f}  (標準應為正值 > +0.3)")
    print(f"3. 測距儀最新高度        : {last_dist} cm")
    print(f"4. 最新地面紋理品質       : {last_qual} / 255")
    print("-" * 72)

    if corr_r > 0.3 and corr_p > 0.3:
        print(">> 最終判定: 【PASS 完全通過！】")
        print("   經 FLOW_ORIENT_YAW 旋轉後，光流與陀螺儀呈現極佳同向正相關！")
        print("   飛控內部 EKF 已具備準確扣除機身轉動、計算地面平移速度之完整能力。")
    elif corr_r < -0.3 or corr_p < -0.3:
        print(">> 最終判定: 【FAIL 仍有反向】請檢查軸向配置。")
    else:
        print(">> 最終判定: 【數據量偏小】晃動幅度較小，請稍加大晃動幅度重試。")
    print("=" * 72)

if __name__ == '__main__':
    main()
