# 實驗室技術紀錄（`gemini made`）

紀錄編號： `LAB-20261117-001`  
紀錄名稱： S3 光流實飛 LOG 回放與 ArduCopter 4.7.2 SITL 閉環控制驗證  
執行日期： 2026-11-17  
執行人員： （待填）  
專案名稱： DroneControl（ESP32-S3 光流與精準降落整合）  
紀錄版本： V1.0  

---

## 1. 目的

使用實飛期間錄製的飛控與 S3 同步 LOG，於 ArduCopter 4.7.2 SITL 進行閉環回放驗證，評估目前 S3 光流模組在真實掉幀、中斷與延遲條件下是否具備控制穩定性，並確認飛控版本相容性與失效保護機制。

- **技術目標**：
  - 以真實實飛 LOG 的有效/失效時序驅動 SITL 閉環模擬，驗證 S3 光流在 2.0 m/s 風場下的定點維持能力。
  - 確認飛控版本不相容（ArduCopter 4.6.1 忽略浮點 `flow_rate_x/y`）之防護機制。
- **預期成果**：
  - 釐清目前 S3 光流能否取代原光流感測器，並產出可重現的量化數據與下一階段放行門檻。
- **驗證項目**：
  - 乾淨基準 60 秒控制鏈測試（20 Hz）
  - 實飛 LOG 最佳 60 秒視窗回放測試
  - 實飛 LOG 失明 60 秒視窗回放測試
  - 飛控版本防呆（< 4.7.2 阻擋、≥ 4.7.2 放行）、完整 host tests 與 ESP-IDF 編譯驗證

---

## 2. 設備與環境

- **硬體設備與規格**：
  - 空中視覺模組：Seeed Studio XIAO ESP32-S3 Sense（OV3660 鏡頭）
  - 飛控與原感測器（實飛 LOG 來源）：Pixhawk 飛控、原機光流感測器（`FLOW_TYPE=5`、`FLOW_ORIENT_YAW=18000`）
- **軟體及韌體版本**：
  - 實飛 LOG 飛控版本：ArduCopter 4.6.1
  - SITL 模擬器：官方 `Copter-4.7.2`（commit `fb77356`）
  - S3 韌體編譯環境：ESP-IDF 5.5.4
  - 回放工具：`tools/sitl_log_replay.py`
- **系統配置**：
  - S3 實飛資料採集採用被動記錄模式（`S3_PASSIVE_FLIGHT_LOGGER=1`），未發送主動控制指令；本次驗證未連接或修改實機參數、原光流、Wi-Fi 或飛控韌體。
- **實驗環境**：
  - ArduCopter 4.7.2 SITL 閉環模擬環境，高度 `2.0 m`、風速 `2.0 m/s`、測試長度 `60 s`，模擬器使用理想對地距離（偏樂觀條件）。
- **主要設定參數**：
  - **固定驗收門檻（事前鎖定）**：水平位置 RMS `≤ 0.20 m`、水平位置最大誤差 `≤ 0.50 m`、水平速度 RMS `≤ 0.20 m/s`、高度平均誤差 `≤ 0.30 m`、高度跨度 `≤ 0.50 m`、航向最大偏差 `≤ 10°`、不得發送 RC override 或 S3 航向命令、LAND 後須解除武裝。
  - **SITL 同步設定**：乾淨參考流於 SITL 內設 `FLOW_OPTIONS=1` 以消除模擬器時間差假速度（非實機參數修改）。

---

## 3. 方法與過程

1. **輸入證據校驗與解析**：讀取實飛 `pixhawk-log-096.BIN`（2,991 筆飛行期間 S3 記錄，其中 106 筆有效光流）與 `postflight-s3-flightlog.csv`，確認時間序列與有效/缺口區間。
2. **SITL 60 秒閉環回放測試**：透過 `tools/sitl_log_replay.py` 在 `Copter-4.7.2` SITL 分別執行「乾淨基準」、「LOG 最佳 60 s 視窗（43.119 s 起）」與「LOG 失明 60 s 視窗（110.800 s 起）」。回放器維持 fail-closed，嚴格不重播無效或陳舊資料。
3. **版本防呆實作與回歸測試**：於 `esp32s3/main/mavlink_bridge.c` 加入開機請求 `AUTOPILOT_VERSION` 與 `< 4.7.2` 阻擋門檻，執行完整 Windows host tests，並編譯 ESP-IDF 5.5.4 被動版與主動驗證版映像（主動版僅編譯、未燒錄）。

---

## 4. 結果與紀錄

| 測試項目 | 測試條件 | 實際結果 | 備註 |
|---|---|---|---|
| 測試 1：乾淨基準 60 s | 20 Hz 連續流、2 m 高度、2 m/s 風 | 有效 `1200/1200`，最大缺口 `0.05 s`，水平 RMS `0.089 m`（最大 `0.161 m`），速度 RMS `0.023 m/s` | **PASS**（證明控制鏈本身正常） |
| 測試 2：LOG 最佳 60 s | 43.119 s 起、2 m 高度、2 m/s 風 | 有效 `95/306`（`31.0%`），最大缺口 `8.600 s`，水平 RMS `2.316 m`（最大 `2.406 m`），速度 RMS `0.115 m/s` | **FAIL**（觸發 EKF failsafe LAND，接地後 `Disarming motors`） |
| 測試 3：LOG 失明 60 s | 110.800 s 起、2 m 高度、2 m/s 風 | 有效 `1/284`（`0.35%`），最大缺口 `59.982 s`，水平 RMS `2.231 m`（最大 `2.320 m`），速度 RMS `0.112 m/s` | **FAIL**（觸發 EKF failsafe LAND，接地後 `Disarming motors`） |
| 測試 4：軟體回歸與編譯 | Windows host tests ＋ ESP-IDF 5.5.4 | Host tests 全數通過；被動版與主動驗證版皆編譯通過 | 主動驗證版僅編譯未燒錄；已將 `VALIDATION_STATUS.md` 標為 FAIL |

**相關資料：**

- **數據及 Log**：
  - `build/flight-runs/20261117-011945-compass-fix-validation/pixhawk-log-096.BIN`（SHA-256：`1D649DC1...B1A9FEC0`）
  - `build/flight-runs/20261117-011945-compass-fix-validation/postflight-s3-flightlog.csv`（SHA-256：`B247DB73...C77A57DA`）
  - SITL 輸出 JSON：`v472-reference-60s.json`、`v472-s3-best-60s.json`、`v472-s3-blackout-60s.json`
- **編譯產物 SHA-256**：被動版 `10C4E1C4...B0C452D9` / 主動驗證版 `B7C7354B...7A862AA`

---

## 5. 問題與分析

- **發現問題**：
  1. S3 實飛 LOG 回放於 SITL 兩組視窗皆無法維持定點，漂移逾 `2.2 m` 並觸發 EKF 自動 `LAND`。
  2. 實飛飛控 `ArduCopter 4.6.1` 會直接忽略 S3 送出的浮點 `OPTICAL_FLOW.flow_rate_x/y`。
  3. 回放器舊報表誤判 `disarmed_after_land=false`。
- **可能原因**：
  1. 非平滑濾波可補救的雜訊問題，而是**觀測長時間中斷**（最佳視窗缺口 `8.60 s`、失明視窗 `59.982 s`）；僅靠 IMU／氣壓計無法在風場中維持水平位置。
  2. ArduPilot 直到 `PR #30663`（Copter `4.7.2`）才讓 MAVLink 光流後端使用浮點 `flow_rate_x/y`；4.6.1 僅讀舊整數 `flow_x/flow_y`。
  3. 舊報表邏輯僅計算「腳本主動發起 LAND」，未計入 EKF failsafe 觸發的自動降落停槳。
- **已採取的處理方式**：
  1. 在 `mavlink_bridge.c` 實作飛控版本防呆：未取得版本或 `< 4.7.2` 一律阻擋 S3 `OPTICAL_FLOW` 傳送。
  2. 修正 `tools/sitl_log_replay.py` 的解除武裝偵測邏輯，改為計入任何飛行後 `armed -> disarmed` 狀態轉換。
  3. 更新 `VALIDATION_STATUS.md` 為 `FAIL`，明確禁止實飛。
- **尚未解決的問題**：
  1. S3 實體相機在真實運動與光線下的光流有效率與連續性仍未達標（高速移動計算峰值曾達 `255.7 ms` 超過 `250 ms` 門檻）。
  2. 目前實機配置缺少可靠的獨立向下測距感測器（Rangefinder）。
  3. 實機未留存原始每幀影像，無法離線重跑像素特徵提取。

---

## 6. 結論與後續工作

- **技術驗證結果**：**不通過（FAIL）**。目前 S3 光流**不能取代原光流感測器，不可進行實飛**，也不需再以實飛重複證明。
- **後續改善或測試項目**：
  1. 執行「**拆槳、有線**」地面影像採集，直到同一 60 秒視窗同時滿足：有效光流 `≥ 95%`、輸出 `≥ 20 Hz`、最大有效缺口 `≤ 0.25 s`、殘差 RMS 每軸 `≤ 0.03 rad/s`、source age P95 `≤ 50 ms`。
  2. 補齊可靠向下測距感測器並確認相容 `ArduCopter 4.7.2+` 後，重跑同一套 60 秒 SITL 閉環驗證。
