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
    print("=" * 60)
    print("  ArduPilot Optical Flow & Gyro Orientation Validator")
    print(f"  Target: {port} @ {baud} bps")
    print("=" * 60)

    try:
        m = mavutil.mavlink_connection(port, baud=baud)
        hb = m.wait_heartbeat(timeout=5)
        if not hb:
            print("ERROR: No heartbeat received from flight controller.")
            return
        print("Connected to Pixhawk 6C successfully.")
    except Exception as e:
        print(f"Connection failed: {e}")
        return

    m.mav.request_data_stream_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL, 50, 1
    )

    print("\nInstructions:")
    print("Please gently rock/tilt the drone back and forth in Roll and Pitch for 10 seconds.")
    print("Collecting paired (Flow, Gyro) data samples...\n")

    t_start = time.time()
    last_gyro = [0.0, 0.0] # rollspeed, pitchspeed
    paired_samples = []

    while time.time() - t_start < 10.0:
        msg = m.recv_match(blocking=True, timeout=0.5)
        if not msg:
            continue
        mtype = msg.get_type()
        if mtype == 'ATTITUDE':
            last_gyro = [msg.rollspeed, msg.pitchspeed]
        elif mtype == 'OPTICAL_FLOW':
            if msg.quality > 25:
                # Store (flow_x, flow_y, rollspeed, pitchspeed)
                paired_samples.append((msg.flow_x, msg.flow_y, last_gyro[0], last_gyro[1]))

    print(f"Collected {len(paired_samples)} paired samples with valid quality.\n")

    if len(paired_samples) < 50:
        print("WARNING: Insufficient samples collected. Ensure sensor has adequate texture and light.")
        return

    flow_x = [s[0] for s in paired_samples]
    flow_y = [s[1] for s in paired_samples]
    gyro_roll = [s[2] for s in paired_samples]
    gyro_pitch = [s[3] for s in paired_samples]

    corr_roll = pearson_corr(flow_x, gyro_roll)
    corr_pitch = pearson_corr(flow_y, gyro_pitch)
    corr_cross1 = pearson_corr(flow_x, gyro_pitch)
    corr_cross2 = pearson_corr(flow_y, gyro_roll)

    print("Correlation Analysis:")
    print("-" * 50)
    print(f"  Corr(Flow_X, Gyro_Roll)  : {corr_roll:+.3f}")
    print(f"  Corr(Flow_Y, Gyro_Pitch) : {corr_pitch:+.3f}")
    print(f"  Corr(Flow_X, Gyro_Pitch) : {corr_cross1:+.3f} (Cross-axis)")
    print(f"  Corr(Flow_Y, Gyro_Roll)  : {corr_cross2:+.3f} (Cross-axis)")
    print("-" * 50)

    # Orientation verdict
    roll_ok = abs(corr_roll) > 0.3
    pitch_ok = abs(corr_pitch) > 0.3

    print("\nDiagnostic Verdict:")
    if roll_ok and pitch_ok:
        if corr_roll > 0 and corr_pitch > 0:
            print("[PASS] Flow axes are properly aligned with Gyro (Positive correlation).")
        elif corr_roll < 0 and corr_pitch < 0:
            print("[INVERTED] Flow axes are 180 deg inverted relative to Gyro.")
            print("           Check FLOW_ORIENT_YAW parameter (try changing by 18000).")
        else:
            print("[MISMATCH] One axis is inverted while the other is normal.")
    elif abs(corr_cross1) > 0.4 or abs(corr_cross2) > 0.4:
        print("[SWAPPED] Flow X and Y axes appear swapped (90 or 270 deg offset).")
        print("          Check FLOW_ORIENT_YAW parameter.")
    else:
        print("[STATIC/LOW MOTION] Vehicle motion was too small during test.")
        print("                    (Drone was mostly stationary).")

if __name__ == '__main__':
    main()
