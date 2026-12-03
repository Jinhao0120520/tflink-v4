# SparkNavi Blue2 (`TELEM2`) ↔ XIAO ESP32-S3 Sense 無天線下視 ArUco 精準降落＋室內定位韌體 (`blue_s3_telem2_vision`)

專為接在 **SparkNavi Blue2 `TELEM2` (`SERIAL2`)**、**未接 Wi-Fi 天線**的機載下視 **Seeed Studio XIAO ESP32-S3 Sense（含 OV3660 / OV2640 鏡頭）** 所設計。

## 1. 核心特性

1. **無天線射頻保護（`WiFi_OFF` + `btStop`）**：開機立即徹底關閉 2.4GHz Wi-Fi 與藍牙射頻，避免無天線駐波反射發燙，省下約 120mA 電流，且完全不干擾 `TELEM1` 的 Mission Planner 數傳 S3。
2. **雙尺寸巢狀 ArUco 4x4 追蹤（`320x240` 高幀率純整數管線）**：
   - **外圈 ID 27（預設 `0.390m` = 39.0cm）**：中高度 `0.35m ~ 4.5m` 室內定點與精準降落對齊。
   - **內圈 ID 37（預設 `0.044m` = 4.4cm）**：低空 `< 0.40m` 觸地階段自動無縫接手。
3. **姿態斜距解耦＋虛擬磁力定錨濾波**：
   - 即時讀取飛控 `TELEM2` 傳來的 `ATTITUDE (Roll/Pitch)` 消除機身傾斜造成的假水平位移，並補償鏡頭至重心偏移與反向野值拒收。
4. **雙協定 MAVLink2 輸出至 `TELEM2`（並可經由 `TELEM1` 數傳在 Mission Planner 即時監看）**：
   - `LANDING_TARGET (#149, MAV_FRAME_BODY_FRD)`：供 ArduCopter **Precision Loiter / Precision Land** 使用（已對齊 ArduPilot `angle_x = atan2(+right, down)`、`angle_y = atan2(-fwd, down)` 極性）。
   - `VISION_POSITION_ESTIMATE (#102)`：提供相對地標之 3D 室內座標 `(X, Y, Z, Yaw)`，供 ArduPilot `VISO_TYPE=1` / EKF3 ExternalNav 室內定位使用。
   - `NAMED_VALUE_FLOAT`（`ARU_ID`、`ARU_X`、`ARU_Y`、`ARU_Z`、`ARU_FPS`）：免改 EKF 即可直接在 **Mission Planner → Status 分頁** 即時看到標籤 ID 與三軸距離！
5. **`TELEM2` 腳位與鮑率自動鎖定**：支援 `D6(GPIO43)/D7(GPIO44)` 正反接與 `57600 / 115200 / 921600` 自動偵測並記憶於 NVS。

## 2. 燒錄方式

將電腦 USB-C 線接上 **`TELEM2` 這顆有鏡頭的 S3**（注意不要選到 `COM36` 那顆無鏡頭 `TELEM1` 數傳 S3，例如假設新出現 `COM37`）：

```powershell
powershell -ExecutionPolicy Bypass -File firmware\blue_s3_telem2_vision\flash_telem2_s3.ps1 -Port COM37
```

## 3. SparkNavi Blue2（Mission Planner）搭配參數建議

- **`TELEM2` 通訊**：`SERIAL2_PROTOCOL = 2`（MAVLink2）、`SERIAL2_BAUD = 57`（或 `115` 提速至 115200，S3 會自動跟隨鎖定）。
- **下視精準降落 / 精準懸停（Precision Land / Loiter）**：
  - `PLND_ENABLED = 1`
  - `PLND_TYPE = 1`（Companion Computer / MAVLink `LANDING_TARGET`）
  - `PLND_EST_TYPE = 1`（Kalman Filter）
  - `PLND_OPTIONS = 0`（靜止目標，避免繞圈極限環）
- **若需作為 EKF3 室內視覺位置來源（選用，請先在地面確認 `ARU_X / ARU_Y / ARU_Z` 方向與機頭一致後再開啟）**：
  - `VISO_TYPE = 1`（MAVLink `VISION_POSITION_ESTIMATE`）
