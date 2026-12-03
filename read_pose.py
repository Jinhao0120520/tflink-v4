import serial
import json
import time

# ==================== 設定區 ====================
PORT = 'COM7'
BAUD = 115200
# ===============================================

print(f"嘗試開啟序列埠 {PORT}...")
try:
    ser = serial.Serial(PORT, BAUD, timeout=1)
except Exception as e:
    print(f"無法開啟 {PORT}，請確認是否被其他程式佔用。錯誤資訊: {e}")
    exit(1)

print("連線成功，等待接收 ESP32-S3 機端運算的 JSON 座標數據...")

try:
    while True:
        line = ser.readline().decode('utf-8', errors='ignore').strip()
        if line:
            # 檢查是否為 JSON 格式
            if line.startswith('{') and line.endswith('}'):
                try:
                    data = json.loads(line)
                    if data.get("status") == "FOUND":
                        print(f"[已鎖定] ID: {data['id']} | X: {data['tx_cm']:.1f} cm, Y: {data['ty_cm']:.1f} cm, Z: {data['tz_cm']:.1f} cm | "
                              f"Angle X/Y: {data['angle_x']:.1f}, {data['angle_y']:.1f} deg | Center Err: {data['pixel_err']:.1f} px | FPS: {data['fps']:.1f}")
                    else:
                        print(f"[未發現標記] 尋找 ID 27 中... | FPS: {data['fps']:.1f}")
                except json.JSONDecodeError:
                    # 避免列印殘缺的 JSON
                    pass
            else:
                # 輸出調試訊息 (如 Camera init OK!)
                print(f"[ESP32]: {line}")

except KeyboardInterrupt:
    print("使用者中斷程式")

finally:
    ser.close()
    print("已關閉連接。")
