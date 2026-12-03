# ESP32-S3 視覺導引韌體備份、逆向解析、MP 數傳與飛控調參完整紀錄總表

- **封存打包時間**：2026-12-02 00:33 (+08:00)
- **涵蓋期間**：2026-11-30 21:05 ～ 2026-12-02 00:33 (+08:00)
- **工作區路徑**：`C:\Users\j1080\Documents\antigravity\splendid-pythagoras`

---

## 一、硬體設備清冊（本次經手之所有 S3 與飛控）

### 1. XIAO ESP32-S3 / Sense 模組清冊
| 編號 | 晶片 MAC / 序號 | 硬體配置 | 曾出現 COM 埠 | 燒錄韌體與角色 |
| :---: | :--- | :--- | :---: | :--- |
| **S3 #1（母片）** | `10:B4:1D:E7:D6:14` | 有 OV3660 鏡頭、8MB Flash / 8MB PSRAM | `COM37` | **原始母片**：完整讀出 8MB Flash 備份（`pipe_bench v3-59-g905c0b8`） |
| **S3 #2（複製片 A）** | `10:B4:1D:E7:D9:1C` | 有 OV3660 鏡頭、8MB Flash / 8MB PSRAM | `COM35` | 已燒錄 `pipe_bench v3-59-g905c0b8`，實測 34.5 FPS 穩定鎖定 Tag `33`、`37` |
| **S3 #3（複製片 B）** | `10:B4:1D:E9:0E:F8` | 有 OV3660 鏡頭、8MB Flash / 8MB PSRAM | `COM9` | 已燒錄 `pipe_bench v3-59-g905c0b8`，實測穩定鎖定 Tag `47`、`37`、`33` 與即時影像串流 |
| **S3 #4（MP 數傳）** | `90:70:69:11:76:C4` | **有外接天線、無鏡頭** | `COM36` | 已燒錄修正版 `blue_s3_mp_telem` 無線數傳韌體（SoftAP `BLUE-S3-TELEM` / TCP `5760` / UDP `14550`） |
| **其他地面橋接器** | `E8:F6:0A:8D:05:C0` | USB 序列橋接器 | `COM40` | 短暫插入偵測後拔除（未更動內容） |

### 2. 飛控（Flight Controller）清冊
| 飛控板型號 | 硬體序號 | 韌體版本 | 曾出現 COM 埠 | MAVLink SYSID |
| :--- | :--- | :--- | :---: | :---: |
| **`sparknavi-blue2`** | `002A0019 30325105 34393533` | `ArduCopter V4.8.0-dev (b20ad8b1)` | `COM38` (SLCAN `COM39`) | `3` |
| **`SDMODELH7V2`** | `00540031 31335111 38353839` | `ArduCopter V4.7.3 (d9c5097c)` | `COM16` | `1` → **`2`** |

---

## 二、視覺辨識韌體 `pipe_bench` 備份與逆向解析規格

### 1. 韌體編譯與驗證身分
- **專案名稱**：`pipe_bench`（主程式原始路徑：`./main/pipe_main.cpp`）
- **Git 版本**：`v3-59-g905c0b8`
- **編譯時間**：`Nov 24 2026 18:14:04`（ESP-IDF `v5.5.3`）
- **ELF SHA-256**：`2baa60d02ba0d269cc4c9d9f3d4b79156ba53fe515b68655dfb826c3b3816f24`
- **App Image Validation Hash**：`43ecc91e7dabbfc65e3f162fa0f4a2dd9dbcb088772f02362d331687b1647851`（Checksum `0xd7` Valid）
- **Detector SHA-256**：`d38c81af4e7d3f65fe57a4cd83ad0fcc806dab5a6c2cafaf4a0cb92271b0a9cc`

### 2. 硬體腳位與通訊規格
- **射頻狀態**：Wi-Fi / Bluetooth 完全未啟用（無天線安全省電模式）
- **飛控 UART 腳位與鮑率**：
  - `GPIO43 (XIAO D6)` = **TX**（接飛控 `TELEM2 RX`）
  - `GPIO44 (XIAO D7)` = **RX**（接飛控 `TELEM2 TX`）
  - 鮑率：**`921600`**（實測時脈除頻 `922190`）
- **MAVLink 身分綁定（重要！）**：
  - S3 發送端身分：`sysid = 2`、`compid = 197` (`MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY`)
  - S3 接收過濾（位址 `0x42009cb7`）：硬編碼檢查飛控來源必須為 **`sysid = 2, compid = 1` (`0x0102`)**，因此搭配之飛控必須設定 **`MAV_SYSID = 2`**（舊版參數名為 `SYSID_THISMAV = 2`）。

### 3. 相機安裝座標轉換矩陣（DROM 位址 `0x3c04bb34`）
- **鏡頭相對重心平移 `t_B_C` (Body FRD)**：`[ +0.110 m (前), 0.000 m (右), +0.040 m (下) ]`
- **相機轉機身旋轉矩陣 `R_B_C`**：
  ```text
  R_B_C = [  0,  1,  0 ]   -> 機頭正前方 (+X_Body) = 原始 320x240 畫面的「正下方 (+v)」
          [ -1,  0,  0 ]   -> 機身正右方 (+Y_Body) = 原始 320x240 畫面的「正左方 (-u)」
          [  0,  0,  1 ]   -> 機腹正下方 (+Z_Body) = 光軸朝下 (+Z_Cam)
  ```
  - **地面手持驗證法則（在原始未旋轉影像中）**：
    - 飛機往前推 → 地面 Tag 在原始畫面**往上跑**
    - 飛機往右移 → 地面 Tag 在原始畫面**往右跑**

### 4. S3 發送給飛控的 MAVLink2 封包清單
1. **`SET_GPS_GLOBAL_ORIGIN (#48)`**：首次鎖定標籤且收到飛控心跳後自動設定 EKF 本地原點。
2. **`ODOMETRY (#331)`**（245 bytes）：
   - `frame_id = 20` (`MAV_FRAME_LOCAL_FRD`)、`child_frame_id = 12` (`MAV_FRAME_BODY_FRD`)、`estimator_type = 2` (`VISION`)
   - 帶完整 3D 位姿 `(x, y, z)`、四元數 `q[4]` 與 `pose_covariance`；速度欄位填 `NaN`（純位姿視覺里程計，供平時 `VISO_TYPE = 1` + `EK3_SRC1_POSXY = 6` 定點使用）。
3. **`LANDING_TARGET (#149)`**：
   - `frame = 12` (`MAV_FRAME_BODY_FRD`)、**`position_valid = 1`**、完整 3D `(x, y, z)` 與 `distance`（直接由標籤實際尺寸 PnP 算出，**不需依賴下視 LiDAR**；僅在飛控進入 `LAND` 模式時由 `PLND` 接手對準降落）。
4. **`COMMAND_LONG (#76)`**：
   - 自動請求飛控串流（`ATTITUDE`、`LOCAL_POSITION_NED`、`DISTANCE_SENSOR`、`EXTENDED_SYS_STATE`、`RC_CHANNELS`）。
   - `MAV_CMD_CONDITION_YAW (115)`（`LANDYAW`）：**僅在飛控 `custom_mode == 9 (LAND)` 且高度 > `0.25m` 時**發送航向對齊。
5. **`NAMED_VALUE_FLOAT (#251)`**（346 bytes）：
   - 輸出 `VS_TRACK`、`VS_STATE`、`VS_FLAGS`、`VS_Q`、`VS_TTE`、`VS_MARGIN`、`VS_DET`、`VS_PADJ`、`VS_PADF`、`VS_PADT`、`VS_BG`、`VS_ZB`、`VS_HGD`、`VS_OFS`、`VS_TX`、`VS_TY`、`VS_TZ` 供 Mission Planner 即時監看。

### 5. S3 USB-C 即時影像串流協定
- 對 S3 USB 序列埠寫入 4 bytes 指令 **`P3SN`**（不需換行），S3 將於下一幀回傳：
  `IMG <frame_seq> 320 240 76800 <adler32_checksum>\n` 後緊接 `76,800` bytes 8-bit 灰階影像。
- 可直接執行本封存內附之 `02_Tools_and_Firmware_Source/pipe_bench_usb_viewer.py`，瀏覽器開啟 `http://127.0.0.1:8088` 即時觀看 640x480 放大畫面、綠色標籤框與 3D 座標。

---

## 三、飛控參數變更明細

### A. `SDMODELH7V2`（`COM16`，室內無 LiDAR 主力機）
| 參數名稱 | 原始值 | 最終確認值 | 用途說明 |
| :--- | :---: | :---: | :--- |
| **`SERIAL2_PROTOCOL`** | `2` | **`2`** | `TELEM2` 啟用 MAVLink2 |
| **`SERIAL2_BAUD`** | `115` | **`921`** | `TELEM2` 鮑率設為 `921600` 對齊視覺 S3 |
| **`MAV_SYSID`** | `1` | **`2`** | 對齊視覺 S3 硬編碼之 `sysid = 2` |
| **`VISO_TYPE`** | `1` | **`1`** | 平時常駐啟用 MAVLink 視覺定位 |
| **`EK3_SRC1_POSXY`** | `0` | **`6` (`ExternalNav`)** | 平時預設使用 S3 視覺水平座標 `(X, Y)` |
| **`EK3_SRC1_VELXY`** | `0` | **`0` (`None`)** | 對應 S3 純位姿 `ODOMETRY` 且無 LiDAR |
| **`EK3_SRC1_POSZ`** | `1` | **`1` (`Baro`)** | 無 LiDAR 架構，垂直高度使用氣壓計 |
| **`EK3_SRC1_VELZ`** | `0` | **`0` (`None`)** | 預設不變 |
| **`EK3_SRC1_YAW`** | `1` | **`6` (`ExternalNav`)** | 航向鎖定標籤座標系，避免室內磁場干擾造成座標軸歪斜 |
| **`RNGFND1_TYPE`** | `0` | **`0`** | 關閉未接之測距儀，避免 PreArm 阻擋 |
| **`PLND_ENABLED`** | `1` | **`1`** | 啟用精準降落（僅 `LAND` 模式生效控制） |
| **`PLND_TYPE`** | `1` | **`1`** | MAVLink `LANDING_TARGET` 模式 |
| **`PLND_EST_TYPE`** | `0` | **`0`** | 直接使用 S3 濾波後之 3D 座標 |
| **`RC6_OPTION`** | `0` | **`18` (`Land`)** | `RC6` 第 1/2 段正常飛行，**撥到第 3 段（`>1800`）切入 `LAND` 自動對準標籤降落** |
| **`RC7_OPTION`** | `31` | **`31` (`Motor E-Stop`)** | 原有緊急停槳開關保持不變（解鎖前須維持低位 `965`） |

### B. `sparknavi-blue2`（`COM38`）
- 確認並寫入儲存 **`SERIAL1_PROTOCOL = 2`**（TELEM1 MAVLink2 @ `115200`）、**`SERIAL2_PROTOCOL = 2`**（TELEM2 MAVLink2 @ `921600`），`BRD_SER1_RTSCTS = 0`、`BRD_SER2_RTSCTS = 0`。

---

## 四、常用指令速查

```powershell
# 1. 將視覺辨識韌體 (pipe_bench) 燒錄至任一顆新的 XIAO ESP32-S3 Sense
.\backups\s3_10b41de7d614_20261130\restore_s3_flash.ps1 -Port COM9

# 2. 啟動視覺 S3 USB-C 即時影像與 ArUco 3D 監看台 (http://127.0.0.1:8088)
py -3 .\scripts\pipe_bench_usb_viewer.py --http-port 8088

# 3. 編譯並燒錄有天線無鏡頭 MP 數傳 S3 (blue_s3_mp_telem)
powershell -ExecutionPolicy Bypass -File .\firmware\blue_s3_mp_telem\flash_com36.ps1 -Port COM36

# 4. 設定 MP 數傳 S3 的區網 Wi-Fi 帳號密碼
py -3 .\scripts\blue_s3_mp_tool.py --port COM36 --set-wifi L1002 "正確WiFi密碼"
```
