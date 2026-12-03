# TFLink V4.0 — 飛行安全閘門與實機限制聲明 (`SAFETY_GATE.md`)

> **[!CAUTION]**
> **嚴禁在未完成 `H01..H08` 實機拆槳與 SITL 驗收前裝槳飛行！**
> 軟體單元測試與模擬測試通過（`P00..P09`）僅證明協定與控制狀態機符合規格書，**不等於實機已具備失控保護或獲准帶槳飛行**。

## 1. `reference/4oo.param` 已知高風險參數（禁止靜默修改或隱瞞）

經核對 `reference/4oo.param`（共 1,258 筆參數），目前飛控設定存在以下安全限制：

1. **`FS_GCS_ENABLE = 0`**：
   - **地面站失聯保護（GCS Failsafe）目前已停用**。
   - 嚴禁在 App UI 或文件中宣稱「斷線會自動返航 (RTL) 或自動降落」。
2. **`ARMING_CHECK = 0`**：
   - **飛控內建 Pre-Arm 安全檢查目前已停用**。
   - App 端的模式與低油門檢查僅為操作介面守衛，不能替代飛控 EKF、羅盤、GPS 與硬體感測器健康檢查。
3. **`BATT_FS_LOW_ACT = 0`、`BATT_FS_CRT_ACT = 0`**：
   - **低電量與極低電量自動保護動作皆為 0（無自動降落或返航動作）**。
   - 操作者必須全程監看頂部狀態列之 `Vbat` 電壓告警。
4. **`RC_OVERRIDE_TIME = 3`、`FS_THR_ENABLE = 1` (`FS_THR_VALUE = 975`)**：
   - 當僅透過 MAVLink `RC_CHANNELS_OVERRIDE` 控制且未安裝傳統 RC 接收機時，若無線控制中斷超過 300ms，空中端 XIAO S3 會停止重播舊 RC；飛控在 3 秒後逾時解除覆寫，其後續行為必須先在 SITL (`H05`) 與拆槳台架實測確認。

---

## 2. 硬體與韌體安全不變量（Locked Safety Invariants）

1. **油門鎖扣（CenterLatch）**：
   - `ARM` 前與 `ARM` 成功後（`ARMED_LOW`）固定輸出 `CH3 = 1105 μs`。
   - 必須在 `ARMED_LOW` 確認後，由操作者以**新的底部觸控手勢**推至中央有效帶（`±5%`），才鎖定中央回彈 `1580 μs`。
2. **四連點緊急停機（`停機`）**：
   - 點擊 1～3 下絕不發出任何停機封包；第 4 下有效連點才發出 `MAV_CMD_COMPONENT_ARM_DISARM (400, param1=0, param2=21196)` 強制停機。
   - 強制停機會使空中多旋翼瞬間失去動力墜落，僅供緊急事故處置或拆槳測試使用。
3. **ESP32-S3 無線休眠與 USB PHY 隔離**：
   - 空中端與地面橋啟動 Wi-Fi 後皆強制執行 `esp_wifi_set_ps(WIFI_PS_NONE)`，防止 Modem Sleep 造成控制延遲抖動。
   - 地面橋因 `TinyUSB CDC-ACM` 獨佔 ESP32-S3 唯一實體 USB PHY（`GPIO19/20`），嚴禁啟用 `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG`。
4. **視覺辨識隔離**：
   - OpenCV / ArUco 僅供 UI 疊圖與視覺狀態顯示，**嚴禁直接觸發 `ARM`、`LAND` 或 `RC_CHANNELS_OVERRIDE`**。
