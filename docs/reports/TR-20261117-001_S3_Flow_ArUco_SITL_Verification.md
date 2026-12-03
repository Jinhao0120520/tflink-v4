# 技術報告：ESP32-S3 機載光流與 ArUco 視覺定位之 SITL 閉環驗證及實飛評估

---

## 前置：封面

| 項目 | 內容 |
|---|---|
| **報告名稱** | ESP32-S3 機載光流與 ArUco 視覺定位之 SITL 閉環驗證及實飛評估 |
| **報告編號** | `TR-20261117-001` |
| **作者** | （待填） |
| **單位** | （待填） |
| **日期** | 2026-11-17（整理日期：2026-11-19） |
| **版本** | V1.0 |

---

## 摘要（Abstract）

本報告針對 Seeed Studio XIAO ESP32-S3 Sense（搭載 OV3660 影像感測器）作為無人機機載視覺光流（`OPTICAL_FLOW`）與 ArUco 標記定位（`LANDING_TARGET` / `DISTANCE_SENSOR`）模組之可行性，進行真實飛行紀錄（DataFlash LOG 與 S3 同步紀錄）回放與 ArduCopter 4.7.2 軟體在環（SITL）閉環驗證，並一併彙整現有朝下精準降落與朝前 ArUco 定位架構之幾何轉換與感測器限制。

實驗使用實飛錄製之 `pixhawk-log-096.BIN`（ArduCopter 4.6.1）與 `postflight-s3-flightlog.csv`（2,991 筆飛行期間記錄，含 106 筆有效光流），透過 `tools/sitl_log_replay.py` 於 `Copter-4.7.2` SITL（2.0 m 高度、2.0 m/s 風速、60 秒視窗）進行測試。結果顯示：控制鏈本身在 20 Hz 乾淨參考流下可穩定定點（水平 RMS `0.089 m`、最大誤差 `0.161 m`，PASS）；但代入實飛 LOG 的有效/失效時序後，最佳 60 秒視窗（有效率 `31.0%`、最大缺口 `8.600 s`）與失明 60 秒視窗（有效率 `0.35%`、最大缺口 `59.982 s`）水平誤差分別達 `2.316 m` 與 `2.231 m`，雙雙觸發 EKF failsafe `LAND`（FAIL）。此外，研究確認 ArduCopter 4.6.1 後端會忽略高精度浮點 `flow_rate_x/y`，故於韌體實作 `< 4.7.2` 阻擋防呆。結論指出：**目前 S3 光流尚不可取代原光流感測器，亦不可進入實飛階段**；下一階段須先通過「拆槳、有線」地面採集門檻（有效率 `≥ 95%`、`≥ 20 Hz`、最大缺口 `≤ 0.25 s`）並補齊可靠向下測距感測器。

---

## 目錄及圖表目錄

### 章節目錄
- 1. 緒論（Introduction）
- 2. 技術原理與文獻分析
- 3. 系統架構與設計方法
- 4. 實驗設備與測試方法
- 5. 測試結果（Results）
- 6. 結果分析與討論（Discussion）
- 7. 結論與建議
- 參考文獻（References）
- 附錄（Appendices）

### 表目錄
- 表 1：ArduCopter SITL 固定驗收門檻
- 表 2：60 秒 SITL 閉環回放測試結果比較
- 表 3：靜態光流與 ArUco SITL 基準測試摘要（對照組）
- 表 4：朝下與朝前 ArUco 定位座標與感測器配置比較

---

## 1. 緒論（Introduction）

### 1.1 研究背景
在無 GPS 或室內環境下，小型多旋翼無人機依賴向下光流感測器提供水平速度阻尼（`VELXY`），並搭配視覺標記（如 ArUco）進行定點修正與精準降落。本專案嘗試評估以低成本、輕量化的 Seeed Studio XIAO ESP32-S3 Sense 雙核心架構同時執行光流運算與 ArUco 偵測，並透過 MAVLink 注入 Pixhawk 飛控。

### 1.2 問題定義
先前在離線演算法測試中，S3 光流與 ArUco 已通過靜態、曝光變化、雜訊與旋轉階梯影像測試；然而演算法單幀通過並不等同於飛控閉環穩定。實飛紀錄 `pixhawk-log-096.BIN` 顯示飛行期間 S3 光流存在大量無效區間與掉幀，且 ArduCopter 4.6.1 與 4.7.2 對 MAVLink `OPTICAL_FLOW` 欄位支援存在差異，需在**不進行高風險實飛**的前提下完成閉環驗證。

### 1.3 技術需求與目標
1. 以真實實飛 LOG 的有效/失效時序驅動 ArduCopter SITL 閉環模擬，量化觀測缺口對 EKF3 定點與抗風能力的影響。
2. 實作並驗證飛控韌體版本防呆機制，確保不相容之飛控版本不會接收錯誤或被忽略的光流封包。
3. 釐清單鏡頭朝下（光流 + 地面 ArUco）與朝前（牆面/前方 ArUco）之物理限制與座標轉換需求。

---

## 2. 技術原理與文獻分析

### 2.1 光流尺度與測距依賴原理
單目視覺光流僅能觀測像平面上的角速度（rad/s）。飛控 EKF3 將角速度換算為機體水平線速度（m/s）時，必須乘以可靠之對地距離（Rangefinder）。依據 ArduPilot 官方光流設定規範，無可靠對地測距時僅依賴氣壓計與 IMU 無法在長缺口期間維持抗風定點。

### 2.2 ArduPilot MAVLink `OPTICAL_FLOW` 版本差異
依據 ArduPilot PR #30663 與 Copter 4.7.2 發行說明：
- **ArduCopter 4.6.1**：MAVLink 光流後端僅讀取舊版整數欄位 `flow_x` / `flow_y`，會忽略高精度浮點擴充欄位 `flow_rate_x` / `flow_rate_y`。
- **ArduCopter 4.7.2 及以上**：後端正式支援並融合高精度浮點 `flow_rate_x` / `flow_rate_y`。

### 2.3 ArUco 3D 位姿解算與方向極性
- **ESP32-S3 端 Homography PnP**：`aruco_pose.c` 利用 ArUco 四角點解 $8 \times 8$ Homography 矩陣，求解相機座標系三維位置 `(camera_x_m, camera_y_m, camera_z_m)` 與偏航誤差，並限制有效距離為 `0.10 ~ 20.0 m`。
- **Android 端 `solvePnP`**：TFLink V4.0 於 `CameraCalibration.kt` 採用 OpenCV `Calib3d.solvePnP(..., SOLVEPNP_IPPE_SQUARE)`，強制檢查有效 `CameraCalibration` 與正值 `markerSizeMeters`，未標定時回傳 `null` 不偽造距離。
- **極性與磁力線虛擬錨定**：`DECISION_LOG.md`（DEC-009 / DEC-010）指出 ArduPilot `AC_PrecLand_Companion` 對 `angle_y` 套用負號，且啟用 `PLND_OPTIONS=1` 會造成移動目標假速度引發極限環繞圈；而在 `aruco27_anchor_autoland.py` 中則透過重心力臂補償 `d_cam_cog = [0, -0.05, 0] m`、傾斜投影解耦、反向野值拒收（`cos_theta < 0`）與零旋度徑向吸引＋切向阻尼消除繞圈。

---

## 3. 系統架構與設計方法

### 3.1 ESP32-S3 雙核視覺管線
依據 `DUAL-CORE-VISION-TWIN.zh-TW.md`：
- **Core 1（Priority 9）**：擷取 `320 × 240` QVGA 灰階影像並每幀計算 $5 \times 4$ 區塊亮度正規化 SAD 光流，經離群剔除與三幀時間中位數濾波後透過 TX mutex 送出 `OPTICAL_FLOW`。
- **Core 0（Priority 8）**：每 3 幀複製影像至 PSRAM 雙緩衝槽執行 ArUco（`DICT_4X4_50` ID 27 / 37）偵測，超過 `250 ms` 或未通過 IMU 穩定門即丟棄。

### 3.2 Fail-Closed 與飛控版本門檻設計
於 `esp32s3/main/mavlink_bridge.c` 加入版本防呆：
1. 開機時向飛控請求 `AUTOPILOT_VERSION`。
2. 若尚未取得版本、或版本低於 `4.7.2`（包含實機之 `4.6.1`），**嚴格禁止傳送 S3 `OPTICAL_FLOW`**。
3. 不將 rad/s 強行轉換塞入舊版整數 `flow_x/flow_y` 欄位。
4. 實飛採集維持被動模式（`S3_PASSIVE_FLIGHT_LOGGER=1`），不輸出任何 RC override 或航向控制命令。

### 3.3 朝下與朝前 ArUco 定位之架構差異
- **單鏡頭物理限制**：若鏡頭朝前觀看牆面 ArUco，同一顆鏡頭無法同時觀測地面紋理提供對地光流，必須保留獨立向下光流模組（如原機 `FLOW_TYPE=5`）與向下測距。
- **外參映射**：朝下鏡頭 `+Z_cam` 對應機體 `+Z_body`（向下）；朝前鏡頭 `+Z_cam` 應對應機體 `+X_body`（向前），且不適用 `LANDING_TARGET`（預設目標在機腹下方），須改用 `SET_POSITION_TARGET_LOCAL_NED` 或相對距離/方位導引。

---

## 4. 實驗設備與測試方法

### 4.1 設備與軟體規格
- **機載硬體**：Seeed Studio XIAO ESP32-S3 Sense（OV3660）、Pixhawk 飛控、原機光流感測器（`FLOW_TYPE=5`, `FLOW_ORIENT_YAW=18000`）。
- **輸入實飛證據**：
  - `pixhawk-log-096.BIN`（SHA-256：`1D649DC1436E90E91BE831A2CD4F1228C5567ABA1B9B21D5D9600301B1A9FEC0`，ArduCopter 4.6.1）
  - `postflight-s3-flightlog.csv`（SHA-256：`B247DB73C1C934359F3CB964A4E88CF7171BF23A372B90537C519E12C77A57DA`，2,991 筆中含 106 筆有效光流）
- **模擬與編譯環境**：ArduCopter `Copter-4.7.2` SITL（commit `fb77356`）、`tools/sitl_log_replay.py`、ESP-IDF 5.5.4。

### 4.2 測試程序與固定驗收門檻
所有 60 秒 SITL 案例皆於 **2.0 m 高度、2.0 m/s 風速**下執行，並使用理想對地距離（代表系統效能上限）。回放器維持 fail-closed，無效或陳舊資料不予重播。

**表 1：ArduCopter SITL 固定驗收門檻**

| 驗收指標 | 門檻要求 |
|---|---|
| 水平位置 RMS 誤差 | `≤ 0.20 m` |
| 水平位置最大誤差 | `≤ 0.50 m` |
| 水平速度 RMS 誤差 | `≤ 0.20 m/s` |
| 高度平均誤差 / 高度跨度 | `≤ 0.30 m` / `≤ 0.50 m` |
| 航向最大偏差 | `≤ 10°` |
| 安全與控制隔離 | 不得發送 RC override 或 S3 航向命令；LAND 後須解除武裝 |

---

## 5. 測試結果（Results）

### 5.1 60 秒 SITL 閉環 LOG 回放結果

**表 2：60 秒 SITL 閉環回放測試結果比較**

| 測試案例 | 有效光流筆數 | 最大有效缺口 | 水平位置 RMS | 水平最大誤差 | 水平速度 RMS | 判定結果 |
|---|---:|---:|---:|---:|---:|---|
| 乾淨 60 s 參考基準 | `1200 / 1200`（20 Hz） | `0.05 s` | `0.089 m` | `0.161 m` | `0.023 m/s` | **PASS** |
| LOG 最佳 60 s（43.119 s 起） | `95 / 306`（31.0%） | `8.600 s` | `2.316 m` | `2.406 m` | `0.115 m/s` | **FAIL（EKF 自動 LAND）** |
| LOG 失明 60 s（110.800 s 起） | `1 / 284`（0.35%） | `59.982 s` | `2.231 m` | `2.320 m` | `0.112 m/s` | **FAIL（EKF 自動 LAND）** |

> 註：兩個 FAIL 案例經 DataFlash 與 STATUSTEXT 確認皆未重播陳舊資料、無 RC override 與航向命令，觸發 EKF failsafe `LAND` 接地後皆正確執行 `Disarming motors`。

### 5.2 對照組：靜態／離線 SITL 與軟體驗證結果

**表 3：靜態光流與 ArUco SITL 基準測試摘要（`SITL-STATIC-VISION-VERIFICATION.zh-TW.md`）**

| 測試項目 | 測試條件 | 實測數據 | 狀態 |
|---|---|---|---|
| 靜態壓力測試 | 90 幀曝光變化/雜訊/局部遮擋 | `90 / 90` 幀未產生假位移 | PASS |
| 2 m 定點測試 | 20 秒、100 筆樣本 | 水平 RMS `0.0351 m`、最大 `0.0426 m` | PASS |
| Precision Loiter | 60 秒、刻意丟棄 12 筆封包 | 水平 RMS `0.0334 m`、LAND 末端誤差 `0 m` | PASS |

### 5.3 韌體編譯與主機回歸測試
- **Windows Host Tests**：全數通過（含 4.6.1 阻擋 / 4.7.2 放行、被動 TX 防火牆、IMU 穩定門、離群與旋轉檢定、動態 ArUco 與目標丟失策略）。
- **ESP-IDF 5.5.4 編譯**：被動版（SHA-256 `10C4E1C4...B0C452D9`）與主動驗證版（SHA-256 `B7C7354B...7A862AA`，僅編譯未燒錄）皆編譯通過。

---

## 6. 結果分析與討論（Discussion）

### 6.1 控制鏈與觀測連續性之區分
乾淨基準測試（RMS `0.089 m`）證明 `Copter-4.7.2` EKF3 與光流控制鏈在穩定 20 Hz 輸入下表現良好；反之，實飛 LOG 失敗的根本原因並非雜訊大小，而是**長達 `8.600 s` 與 `59.982 s` 的觀測中斷**。當光流中斷數秒且無額外水平位置源時，僅靠 IMU 與氣壓計無法抵抗 2.0 m/s 風場漂移，EKF3 依安全機制轉入 failsafe `LAND`。

### 6.2 實體硬體與環境限制
1. **計算尖峰與掉幀**：`VALIDATION_STATUS.md` 顯示在快速移動測試中曾出現 `255.7 ms` 的計算尖峰（超過 `250 ms` 過期門檻），導致連續性降至 `91.0% ~ 93.3%`。
2. **缺少獨立向下測距**：本次 SITL 使用理想對地距離屬偏樂觀結果；實機目前缺少可靠獨立向下 Rangefinder，無法單獨支撐 S3 光流尺度換算。
3. **缺少原始逐幀影像**：實飛僅保存統計/特徵 CSV，無法離線重跑像素特徵提取，須改以拆槳有線地面錄影補足。
4. **朝前 ArUco 定位現況**：目前工作區內無朝前 ArUco 實測標定內參與距離誤差數據，且若改為朝前安裝，需配置獨立向下光流。

**表 4：朝下與朝前 ArUco 定位座標與感測器配置比較**

| 比較項目 | 朝下 ArUco（現有已測架構） | 朝前 ArUco（待採集與驗證） |
|---|---|---|
| 相機光軸 `+Z_cam` 對應 | 機體下方 `+Z_body` | 機體前方 `+X_body` |
| 與對地光流共構性 | 可共用單顆向下鏡頭 | **不可共用**，須另配獨立向下光流 |
| MAVLink 導引介面 | `LANDING_TARGET` + `DISTANCE_SENSOR` | `SET_POSITION_TARGET_LOCAL_NED` 或視覺里程計 |
| 目前驗證狀態 | 離線/SITL 已測；實機辨識待測 | 僅具幾何與軟體框架，尚無實測數據 |

---

## 7. 結論與建議

### 7.1 技術結論
1. **S3 光流目前不具備取代原光流感測器之條件（狀態：`FAIL`）**，嚴禁直接進入實飛或以實飛重複驗證。
2. `ArduCopter < 4.7.2` 版本防呆、被動記錄防火牆與 EKF failsafe 停槳機制已驗證有效。

### 7.2 後續建議與放行門檻
1. **拆槳、有線地面影像採集**：在無起飛風險下以移動地板圖案與有線錄影收集真實曝光、模糊與震動影像，直到同一 60 秒視窗同時達成：
   - 有效光流 `≥ 95%`、實際輸出 `≥ 20 Hz`
   - 最大有效缺口 `≤ 0.25 s`
   - S3 對參考流殘差 RMS 每軸 `≤ 0.03 rad/s`
   - source age 第 95 百分位 `≤ 50 ms`
2. **補齊硬體與飛控條件**：加裝可靠向下測距感測器（或保留原含測距之光流模組），並確認飛控相容 `ArduCopter 4.7.2+` 後，重新通過同一套 60 秒 SITL 閉環驗證，始得進行低高度繫留測試。
3. **朝前 ArUco 獨立驗證**：若需推展朝前 ArUco 定位，應獨立完成前向鏡頭內參標定與 1~8 m 靜態/斜視誤差測試，並維持獨立向下光流定點。

---

## 參考文獻（References）

1. ArduPilot Documentation, *Optical Flow Sensor Testing and Setup*, https://ardupilot.org/copter/docs/common-optical-flow-sensor-setup.html
2. ArduPilot GitHub, *PR #30663 (MAVLink Optical Flow float flow_rate_x/y backend support)*, https://github.com/ArduPilot/ardupilot/pull/30663
3. ArduPilot GitHub, *Copter 4.7.2 Release (commit `fb77356`)*, https://github.com/ArduPilot/ardupilot/releases
4. Espressif Systems, *ESP-IDF FreeRTOS & `esp32-camera` Documentation*, https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/system/freertos.html

---

## 附錄（Appendices）

- **附錄 A（驗證報告原文與狀態門檻）**：
  - [SITL-LOG-REPLAY-VERIFICATION.zh-TW.md](file:///C:/Users/j1080/Documents/New%20project/DroneControl/esp32s3/SITL-LOG-REPLAY-VERIFICATION.zh-TW.md)
  - [SITL-STATIC-VISION-VERIFICATION.zh-TW.md](file:///C:/Users/j1080/Documents/New%20project/DroneControl/esp32s3/SITL-STATIC-VISION-VERIFICATION.zh-TW.md)
  - [VALIDATION_STATUS.md](file:///C:/Users/j1080/Documents/New%20project/DroneControl/esp32s3/VALIDATION_STATUS.md)
  - [DUAL-CORE-VISION-TWIN.zh-TW.md](file:///C:/Users/j1080/Documents/New%20project/DroneControl/esp32s3/DUAL-CORE-VISION-TWIN.zh-TW.md)
- **附錄 B（關鍵原始碼與測試檔案）**：
  - 版本防呆與 MAVLink 橋接：[mavlink_bridge.c](file:///C:/Users/j1080/Documents/New%20project/DroneControl/esp32s3/main/mavlink_bridge.c#L23)
  - S3 ArUco 位姿解算：[aruco_pose.c](file:///C:/Users/j1080/Documents/New%20project/DroneControl/esp32s3/main/aruco_pose.c)
  - Android OpenCV `solvePnP` 介面：[CameraCalibration.kt](file:///C:/Users/j1080/Documents/antigravity/splendid-pythagoras/android/app/src/main/java/tw/taiwanfly/tflink/vision/CameraCalibration.kt)
  - 虛擬磁力錨定控制與單元測試：[aruco27_anchor_autoland.py](file:///C:/Users/j1080/Documents/antigravity/splendid-pythagoras/scripts/aruco27_anchor_autoland.py)、[test_virtual_anchor.py](file:///C:/Users/j1080/Documents/antigravity/splendid-pythagoras/test/test_virtual_anchor.py)
- **附錄 C（SITL 原始輸出 JSON 與 Log 路徑）**：
  - `build/flight-runs/20261117-011945-compass-fix-validation/pixhawk-log-096.BIN`
  - `build/flight-runs/20261117-011945-compass-fix-validation/postflight-s3-flightlog.csv`
  - `build/sitl-log-replay/v472-reference-60s.json`、`v472-s3-best-60s.json`、`v472-s3-blackout-60s.json`
