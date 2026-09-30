# ESP32-S3-CAM 韌體

ESP-IDF/FreeRTOS 專案骨架。預設目標為 ESP32-S3，控制 UDP port 為 14560。

## 建置

安裝 ESP-IDF 後，在 ESP-IDF Terminal 中執行：

```text
idf.py set-target esp32s3
idf.py menuconfig
idf.py build
idf.py -p COMx flash monitor
```

## 已建立

- 二進位 CONTROL v1 解碼、CRC-32、範圍與 sequence 驗證
- FreeRTOS 單元素 overwrite queue，永遠只處理最新控制狀態
- 50 Hz Flight Control 任務與 200 ms stale-command 歸零
- Heartbeat、Telemetry、Video 任務分層與優先級
- NVS Config 驗證、Last Known Good 與 Factory Default 回退
- OTA/NVS keys/Storage partition 骨架
- 真實 Emergency Stop 預設編譯停用

## 接板前必做

- 確認 ESP32-S3-CAM 的實際型號、camera GPIO、PSRAM 與 flash 大小
- 接入 Wi-Fi provisioning、加密憑證與 App 認證
- 依量產板 eFuse/HMAC key slot 啟用 NVS Encryption；開發骨架預設關閉且不得儲存密碼
- 接入 MAVLink 2 C library、UART pins 與 H7V2 serial 設定
- 依 ArduPilot 版本驗證 BODY_NED velocity type mask、Guided 模式與 yaw-rate 行為
- 建立 FC heartbeat loss、App heartbeat loss、Wi-Fi loss 的狀態機
- 用 SITL 及拆槳測試 RTL、LAND、Emergency、封包延遲與故障注入

> `CONFIG_DRONE_ENABLE_REAL_EMERGENCY_STOP` 預設為關閉。未完成安全驗證時不要開啟。
