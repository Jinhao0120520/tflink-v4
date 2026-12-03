# TFLink V4.0 — 自動化測試矩陣與 P00..P09 驗收報告 (`TEST_PLAN.md`)

> 本文件記錄 TFLink V4.0 `P00..P09` 全階段單元測試、整合壓力測試與硬體閘門（`H01..H08`）執行狀態。未在實體飛控/XIAO/ArduCopter SITL 執行的硬體項目一律標示為 **`Pending`（HardwarePending）**，絕不以模擬器綠勾替代實機飛行核准。

## 1. 可重現執行指令

```powershell
# 1. Python 共享協定與黃金向量驗證 (P00, P03, P07)
py -3 shared/tests/validate_contracts.py

# 2. C 韌體模組嚴格編譯檢查 (xtensa-esp32s3-elf-gcc -Wall -Wextra -Werror) 與 RV32IM 宿主單元測試 (P00, P04, P05, P06, P07, P09)
py -3 shared/tests/run_c_tests.py

# 3. Android Kotlin 領域邏輯、MAVLink 2、TFLink v0x03、USB CDC、Video/ArUco 單元與整合測試 + APK 建置 (P00..P09)
cd android
.\gradlew.bat testDebugUnitTest assembleDebug --no-daemon
```

---

## 2. 軟體自動化測試矩陣結果（`Q*`, `P*`, `F*`, `A*`, `M*`, `T*`, `V*`）

| 測試 ID | 驗證內容 | 實作測試位置 | 狀態 |
|---|---|---|---|
| `T00` | `aircraft_4oo.json` 與 `tf_contract_vectors.json` 資產一致性 | `validate_contracts.py` / `TfContractVectorsTest.kt` | **PASS** |
| `Q01` | 七級距距離邊界 `0, 0.049, 0.05, 0.179, 0.18, 0.30, 0.42, 0.54, 0.70, 0.85, 1.0` | `DomainControlLogicTest.kt` | **PASS** |
| `Q02` | 連續跨 `1->20->70` 再內收，僅空間遲滯（`1% R`）、零時間延遲 | `DomainControlLogicTest.kt` | **PASS** |
| `Q03` | 左搖桿鎖定 Yaw 後垂直偏移不影響 CH3 | `DomainControlLogicTest.kt` | **PASS** |
| `Q04` | 右搖桿 45° 對角線 40% 級距向量化輸出各約 `28.284%` | `DomainControlLogicTest.kt` | **PASS** |
| `Q05` | 左右搖桿雙指多點觸控 `pointerId` 完全隔離 | `DomainControlLogicTest.kt` | **PASS** |
| `P01` | `4oo` Roll/Pitch/Yaw 中立值 `1511 / 1505 / 1515` | `DomainControlLogicTest.kt` | **PASS** |
| `P02` | 全部 15 個離散油門級距完全吻合黃金向量表 | `validate_contracts.py` / `DomainControlLogicTest.kt` | **PASS** |
| `P03` | `-70% / 0% / +70%` 映射為 `1105 / 1580 / 1822` | `DomainControlLogicTest.kt` | **PASS** |
| `F01` | `DISARMED -> ARMING -> ARMED_LOW` 全程保持 `CH3=1105` | `DomainControlLogicTest.kt` | **PASS** |
| `F02` | ARM 前已按住的油門手勢在 ARM 後不得直接觸發 `CenterLatch` | `DomainControlLogicTest.kt` | **PASS** |
| `F03` | `ARMED_LOW` 由底部推至 `-20%` 未過中央即放手回 `1105` | `DomainControlLogicTest.kt` | **PASS** |
| `F04` | `ARMED_LOW` 新手勢由底部推至中央放手鎖定 `1580`（即使 `ON_GROUND`） | `DomainControlLogicTest.kt` | **PASS** |
| `F05` | `CENTER_LATCHED` 向上推 `+20%` 輸出 `CH3=1649` (`CLIMB_REQUEST`) | `DomainControlLogicTest.kt` | **PASS** |
| `F06` | FC `disarmed` 確認後清除 `CenterLatch` 並回 `1105` | `DomainControlLogicTest.kt` | **PASS** |
| `F07` | 飛行中 `Activity.onPause` 絕不把 `CH3` 降為 `1105`，維持 `1580` 安全中立 | `DomainControlLogicTest.kt` | **PASS** |
| `F08` | 非定高模式（如 `STABILIZE`）拒絕定高起飛假設 | `DomainControlLogicTest.kt` | **PASS** |
| `F09` | `LANDING` 維持 `CH3=1580` 並保留 Roll/Pitch/Yaw 微調；空中切回 `ALT_HOLD`/`LOITER` 經 FC 確認直接回 `FLYING(1580)` | `DomainControlLogicTest.kt` | **PASS** |
| `A01` | 停機按鈕連點 `1/2/3` 下發出 `0` 筆 `EMERGENCY_STOP` | `DomainControlLogicTest.kt` | **PASS** |
| `A02` | 第 4 次有效連點產生唯一 `action_id` 並置頂發送 `EMERGENCY_STOP` | `DomainControlLogicTest.kt` | **PASS** |
| `A03` | 連點間隔逾時（`>650ms` 或總跨度 `>2000ms`）自動歸零計數 | `DomainControlLogicTest.kt` | **PASS** |
| `A04` | Emergency 觸發後遲到的舊 `ARM` 遭 Air 端拒絕，絕不寫入 UART | `c_contract_test.c` | **PASS** |
| `A05` | Emergency 發出後在收到 `HEARTBEAT armed=false` 前僅顯示待確認 | `DomainControlLogicTest.kt` | **PASS** |
| `M01` | 模式切換請求連續 5 個週期發送 `MODE_EVENT`，每包附當週期最新 RC | `DomainControlLogicTest.kt` / `EndToEndProtocolAndVisionTest.kt` | **PASS** |
| `M02` | 相同 `action_id` 的 `MODE_EVENT` 在 Air 端去重模式命令，但每包 RC 皆更新最新槽 | `c_contract_test.c` / `EndToEndProtocolAndVisionTest.kt` | **PASS** |
| `M03` | `uart_tx_worker` 原子寫入完整 MAVLink frame，絕不交錯位元組 | `c_contract_test.c` | **PASS** |
| `T01` | 控制 UDP 模擬 ~33% 掉包下最新 RC 仍推進，不重播舊 RC | `EndToEndProtocolAndVisionTest.kt` | **PASS** |
| `T02` | `u32` 序號亂序與重複丟棄，並正確處理 `0xFFFFFFFF -> 0` 回繞 | `c_contract_test.c` / `TfContractVectorsTest.kt` | **PASS** |
| `T03` | 錯誤 session / CRC / version / flags / length 皆拒絕且 `0` UART bytes 輸出 | `c_contract_test.c` / `TfContractVectorsTest.kt` | **PASS** |
| `T04` | Ground USB CDC `1B+1B+partial` 拆包與多幀併包正確重組 | `c_contract_test.c` / `TfContractVectorsTest.kt` | **PASS** |
| `T05` | 控制權互斥：僅已授權 `session_id` 與選中控制通道有效，同時允許被動 Wi-Fi 視訊 | `c_contract_test.c` / `EndToEndProtocolAndVisionTest.kt` | **PASS** |
| `T06` | 控制中斷超過 `300ms` 後 Air 端過期清除 RC 槽，不重播舊非零 RC、不自動 force disarm | `c_contract_test.c` | **PASS** |
| `T07` | `TELEMETRY_RAW` 任意切塊、雜訊與壞 CRC 下 `MavlinkStreamParser` 自動重同步恢復完整訊息 | `EndToEndProtocolAndVisionTest.kt` | **PASS** |
| `V01` | OV3660 無 PSRAM 或 sensor PID 錯誤時僅停用相機，UART 與控制完全正常 | `c_contract_test.c` | **PASS** |
| `V02` | JPEG 3 分片亂序到達（`2 -> 0 -> 1`）正確重組原始 JPEG | `EndToEndProtocolAndVisionTest.kt` | **PASS** |
| `V03` | 重複分片忽略、缺片逾時（`200ms`）與最多 2 幀上限，無記憶體洩漏 | `EndToEndProtocolAndVisionTest.kt` | **PASS** |
| `V04` | Session 切換隔離，絕不混用不同 session 的 JPEG 分片 | `EndToEndProtocolAndVisionTest.kt` | **PASS** |
| `V05` | 視訊高負載與控制擁塞時主動丟棄舊幀，50Hz `ControlScheduler` 不阻塞 | `c_contract_test.c` / `EndToEndProtocolAndVisionTest.kt` | **PASS** |
| `V06` | ArUco 2D 標記於正視與 `90°/180°/270°` 旋轉下正確辨識 ID、四角與中心 | `EndToEndProtocolAndVisionTest.kt` | **PASS** |
| `V07` | 標記消失時立即清空 `activeMarkers` 並標記 stale | `EndToEndProtocolAndVisionTest.kt` | **PASS** |
| `V08` | `OverlayCoordinateTransformer` 支援 `FIT`/`CROP`、旋轉與鏡像像素對齊 | `EndToEndProtocolAndVisionTest.kt` | **PASS** |
| `V09` | 未提供真實 `CameraCalibration` 與 `markerSizeMeters` 時絕不輸出公尺距離 | `EndToEndProtocolAndVisionTest.kt` | **PASS** |
| `V10` | 視覺辨識發生 Exception 時自動隔離並顯示錯誤，不影響視訊與 50Hz RC | `EndToEndProtocolAndVisionTest.kt` | **PASS** |

---

## 3. 實機與 SITL 硬體閘門清單（`H01..H08`）

| 測試 ID | 設備要求 | 驗收條件 | 當前狀態 |
|---|---|---|---|
| `H01` | 拆槳 XIAO ESP32-S3 Sense + FC | 邏輯分析儀/示波器確認 `D6=GPIO43 TX -> FC RX`、`D7=GPIO44 RX <- FC TX`、`57600 8N1`、無混入 console log | **Pending** (`HardwarePending`) |
| `H02` | 拆槳 FC RC Input | Mission Planner / MAVLink `RC_CHANNELS` 實測確認 `CH1..4` 實際 PWM、`CH5/CH7` 維持 `65535` 不覆寫 | **Pending** (`HardwarePending`) |
| `H03` | ArduCopter V4.6.3 SITL | 驗證 `ARM` 低油門 `1105`、新手勢 `CenterLatch -> 1580`、`ALT_HOLD`/`LOITER` 死區行為 | **Pending** (`HardwarePending`) |
| `H04` | ArduCopter V4.6.3 SITL | 驗證 `LAND` 模式下 `CH3=1580` 中立下降率與 `LAND_REPOSITION=1` 微調及空中復飛 | **Pending** (`HardwarePending`) |
| `H05` | ArduCopter SITL + 斷鏈注入 | 實測驗證 `RC_OVERRIDE_TIME=3s` 與 `FS_GCS_ENABLE=0` 下斷鏈之飛控真實反應 | **Pending** (`HardwarePending`) |
| `H06` | XIAO Sense OV3660 實機 | 驗證 OV3660 sensor PID `0x3660`、PSRAM、QVGA/VGA JPEG 長時間穩定傳輸 | **Pending** (`HardwarePending`) |
| `H07` | 全負載實機台架 | 同時開啟 50Hz 控制 + OV3660 UDP 視訊 + ArUco 辨識，量測實機 UART 佇列與無線掉包率 | **Pending** (`HardwarePending`) |
| `H08` | 拆槳實機台架 | 驗證「停機」四連點僅在第 4 下送出 `MAV_CMD_COMPONENT_ARM_DISARM (400, param2=21196)` 並立即停轉 | **Pending** (`HardwarePending`) |
