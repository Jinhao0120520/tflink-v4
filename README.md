# TaiwanFly UAV Integrated Flight, Vision, Telemetry & UWB Suite

> **Note: `gemini made`** — Built and verified with Gemini / Antigravity engineering workflow.

本倉庫整合 **SparkNavi Blue2 雙 S3 數傳與下視視覺系統**、**TaiwanFly TFLink V4.0（on-wire `0x03`）全端飛控系統** 與 **ESP32 UWB 室內定位模組**：

---

## 1. SparkNavi Blue2 雙 XIAO ESP32-S3 分工系統（本次新增核心）

- **`TELEM1` 無線雙向 Mission Planner 數傳 (`firmware/blue_s3_mp_telem/`)**：
  - 專為無鏡頭、接外置天線之 Seeed XIAO ESP32-S3 設計。
  - 支援自動偵測鎖定 `D6(GPIO43) / D7(GPIO44)` 正反接與 `57600 / 115200 / 921600` 鮑率（記憶於 NVS 開機秒鎖定）。
  - 支援區網 `WIFI_STA` 與戶外獨立熱點 `BLUE-S3-TELEM`（`192.168.4.1`）自動切換，強制啟用 `WIFI_PS_NONE` 消除休眠延遲，提供 **TCP `5760` / `14550`** 與 **UDP `14550`** 供電腦 Mission Planner 直接雙向調參、讀寫航點與監控遙測。
  - 搭配工具：`scripts/blue_s3_mp_tool.py`、`firmware/blue_s3_mp_telem/flash_com36.ps1`。
- **`TELEM2` 無天線下視 ArUco 精準降落＋室內定位＋有線串流 (`firmware/blue_s3_telem2_vision/`)**：
  - 專為未安裝天線、配備 OV3660 鏡頭之 Seeed XIAO ESP32-S3 Sense 設計，**完全移除 `WiFi` 模組連結並關閉藍牙射頻（`btStop()`）**，杜絕無天線駐波發燙與電源壓降。
  - 純整數高幀率偵測巢狀 **ArUco ID 27（39.0cm）+ ID 37（4.4cm）**，結合飛控 `ATTITUDE` 進行姿態斜距解耦與虛擬磁力定錨濾波。
  - 同步向飛控 `TELEM2` 輸出 `LANDING_TARGET (#149)`、`VISION_POSITION_ESTIMATE (#102)` 與 `NAMED_VALUE_FLOAT (ARU_*)`。
  - 支援 USB-C 有線即時影像與 MAVLink 狀態監看台（`scripts/usb_wired_vision_viewer.py` / `start_telem2_wired_viewer.bat` → `http://127.0.0.1:8088`，離線拔線 3 秒自動停送 JPEG 釋放全算力）。

---

## 2. TaiwanFly TFLink V4.0 全端飛控與視覺地面站

1. **共享協定與黃金測試向量 (`shared/`)**：
   - `shared/fixtures/aircraft_4oo.json`：`4oo.param`（1258 筆參數）核對後之固定機型設定檔。
   - `shared/fixtures/tf_contract_vectors.json`：遵循 MAVLink 2 Payload Zero-Trimming 與 TFLink v0x03 `CRC-16/X25` 之跨語言黃金測試向量。
2. **Android 飛控與視覺地面站 (`android/`)**：
   - 七段離散搖桿量化器（`1/5/10/20/40/50/70%`）、`CenterLatch`（`1105 -> 新手勢推至中央 -> 1580`）、四連點緊急停機控制器、Jetpack Compose 橫向操作主畫面、MAVLink 2 50Hz `ControlScheduler`、Wi-Fi UDP / USB CDC 地面橋傳輸、OV3660 JPEG 重組器與 OpenCV/ArUco 標記辨識。
3. **空中端與地面橋接韌體 (`firmware/air_xiao_s3/`, `firmware/ground_usb_espnow/`, `firmware/espnow_mp_bridge/`)**。
4. **UWB 3D 空間定位與附屬工具 (`uwb_esp32c3/`, `scripts/`)**。

---

## 3. 去中心化微型無人機蜂群 4D 戰術沙盤系統 (Swarm 4D Tactical Sandbox)

- **主工程開發規劃書 (`MEP-01`)**：`docs/SWARM_4D_TACTICAL_SANDBOX_MASTER_PLAN.md`（涵蓋 Phase 0 單機物理閉環至 Phase 4 Unity DOTS 4D 語義沙盤與 ATC 防撞仲裁）。
- **正式研發技術報告 (`TR-2026-TCU-SWARM-01`)**：`docs/TR_2026_SWARM_4D_TACTICAL_SANDBOX.md`（單目純視覺 Minecraft 離散體素建圖、158B ESP-NOW 戰術心跳包、Log 89 診斷與虛擬磁吸定錨）。
- **單目 3D 體素建圖與 SLAM 原型**：`scripts/live_minecraft_voxels.py`、`scripts/phone_voxel_slam_server.py`、`scripts/rtsp_corridor_voxel_slam.py`。

---

## 快速建置與測試指令

```powershell
# 1. 驗證 Python 共享協定與黃金向量
py -3 shared/tests/validate_contracts.py

# 2. 燒錄 SparkNavi Blue2 TELEM1 無線數傳 S3
powershell -ExecutionPolicy Bypass -File firmware\blue_s3_mp_telem\flash_com36.ps1 -Port COM36

# 3. 燒錄 SparkNavi Blue2 TELEM2 無天線下視視覺 S3 並啟動電腦端有線監看台
powershell -ExecutionPolicy Bypass -File firmware\blue_s3_telem2_vision\flash_telem2_s3.ps1 -Port COM35
.\start_telem2_wired_viewer.bat
```

> **安全聲明**：`reference/4oo.param` 目前設定 `FS_GCS_ENABLE=0`、`ARMING_CHECK=0`、`BATT_FS_LOW_ACT=0`、`BATT_FS_CRT_ACT=0`。在完成 `docs/SAFETY_GATE.md` 與 `docs/TEST_PLAN.md` 所列之 `H01..H08` 實機拆槳與地面軸向驗收前，**嚴禁裝槳實飛**。
