# TaiwanFly / TFLink V4.0 — Codex 可執行工程開發書

> **交付目標**：這不是功能構想文件；是讓 Codex 依工作包逐步產生 Android App、空中 XIAO ESP32-S3 Sense 韌體、USB ESP-NOW 地面橋接器、共享協定、測試與操作說明的唯一工程規範。對未經驗證的飛行安全行為，不得以推測代替 SITL 或拆槳測試。
>
> **版號**：文件 V4.0 / TFLink on-wire `0x03`，2026-10-14。**本文件是規格及開發指令，不代表 APK、韌體或實機飛行已完成。**
>
> **優先次序**：本文件的「已確認要求」 > `4oo.param` 實值 > 飛控／晶片官方協定 > 必要的安全及相容修正 > 非強制建議。若文件與真實硬體/韌體實測不符，停止該階段並產生 issue，不可以讓 Codex 靜默自行更改操控體驗。

## 0. Codex 使用規則與交付定義

### 0.1 強制實作 (MUST)

1. 完整橫向操作 UI：頂部 `Mode / 高度 / Speed / Vbat / GPS數量 / 資料速度 / 延遲 / 設定`；中央 `訊息(20%) / OV3660 影像+OpenCV/ArUco(55%) / 地圖(25%)`；底部 `左搖桿 / LAND / 停機 / ARM / 右搖桿`。比例為初始 layout weight，不是絕對 dp。
2. 左搖桿單軸（Throttle 或 Yaw）；右搖桿 Roll/Pitch 雙軸，支援雙手多點觸控。搖桿推動距離自動切換 `1/5/10/20/40/50/70%` 七階，不能另外變成手動檔位。
3. Android 直接完成 RC PWM 換算與 MAVLink 2 編解碼。S3 **不解析 GPS、高度、模式等飛行欄位，不運行 OpenCV/ArUco，不做 RC 映射**；S3 僅必要 TFLink 外框、通訊、OV3660 JPEG、最新 RC 儲存槽、動作事件與最小安全守衛。
4. `4oo.param` 固定航空器設定檔；`RC3_MIN=1105`；使用者指定的定高中央回彈 `1580μs`。ARM 成功後不可自己把 1105 提至 1580，必須使用者主動由底部推至中央才啟用中心回彈；啟用後即使尚未離地，放手仍輸出 1580（僅相容定高模式）。
5. `LAND` 正常降落；`停機` **四次連點**後才產生緊急馬達停止；`ARM` 正常解鎖。1～3 下絕不發停機命令。
6. UDP 及 ESP-NOW 雙通道，後者必經 Android USB-C 地面 ESP32-S3 橋接。一般 RC 無應用層逐包 ACK、不回放歷史非零控制；模式請求依需求在**連續五次控制週期**發出。
7. XIAO Sense 外接 UART：**D6=GPIO43 TX → 飛控 RX；D7=GPIO44 RX ← 飛控 TX；GND 共地**。OV3660 以 XIAO Sense 原廠相機排線接腳；影像由 S3 擷取 JPEG，手機執行辨識。
8. 無模式/安全確認前不能讓 App 直接把影像辨識輸出成飛行控制命令；失聯不可盲目輸出 CH3=1105；不能聲稱現有 `FS_GCS_ENABLE=0` 已具備 GCS 失聯保護。
9. Codex 每個 PR/工作包必須附：實作範圍、測試命令、測試結果、風險/未驗證事項。禁止交付空函式、假連線、假延遲或以 TODO 假裝完成功能。

### 0.2 規格狀態標示

- **LOCKED**：使用者已確認，Codex 不得擅改（七級距、畫面位置、四連點、起飛中位鎖定、S3 最小負擔）。
- **BASELINE**：本書已指定可實作的首版協定或配置；修改須同時修改契約、測試向量及端對端版本檢查。
- **GATE**：涉及實機安全/硬體行為，需先獲實測證據，否則僅可完成模擬／拆槳測試。
- **FUTURE**：保留接口不實作，例如自動 ArUco 降落、UWB 群飛、GPS 追蹤導航、自動網路切換演算法。

### 0.3 完成交付物

```
TFLink/
  README.md                         # 目標、如何啟動各子專案
  docs/TFLink_V4.0_Codex_Engineering_Book.md
  docs/PROTOCOL.md
  docs/BOARD_XIAO_SENSE.md
  docs/AIRCRAFT_4OO.md
  docs/TEST_PLAN.md
  docs/SAFETY_GATE.md
  shared/fixtures/                   # PWM 與封包 golden vectors
  android/                          # Gradle Kotlin Android Studio 專案
  firmware/air_xiao_s3/             # ESP-IDF project
  firmware/ground_usb_espnow/       # ESP-IDF project
  tools/                             # host-side protocol/serial/UDP mock tools
  scripts/                           # build/test/lint scripts
  .github/workflows/                 # Android + host unit tests, ESP-IDF 可編譯檢查
```

> 每個專案可獨立編譯；最先開發共享契約及純演算法；在硬體和飛行安全閘門通過前，只做 Android 模擬、SITL、拆槳測試。不得一次要求 Codex 在同個任務同時完成全部程式。

---

## 1. 已核對實機 `4oo.param`（1258 筆）

### 1.1 RC 與模式

| Key | 值 | 工程解釋 |
|---|---:|---|
| `RC1_MIN/TRIM/MAX/DZ` | 1107 / 1511 / 1925 / 20 | Roll |
| `RC2_MIN/TRIM/MAX/DZ` | 1105 / 1505 / 1925 / 20 | Pitch |
| `RC3_MIN/TRIM/MAX/DZ` | 1105 / 1105 / 1925 / 30 | Throttle；TRIM 不是定高模式回中值 |
| `RC4_MIN/TRIM/MAX/DZ` | 1105 / 1515 / 1925 / 20 | Yaw |
| `RCMAP_ROLL/PITCH/THROTTLE/YAW` | 1 / 2 / 3 / 4 | 四軸順序 |
| `THR_DZ` | 100 | AltHold/Loiter 油門死區 |
| `MOT_THST_HOVER` | 0.125 | **飛控內部推力估計**，不是 RC PWM |
| `MOT_SPIN_ARM/MIN` | 0.04 / 0.07 | 影響 ARM 後馬達可能轉動，App「0%」不等於電機 0 轉速 |
| `RC_OPTIONS` | 32 | 解鎖前須滿足低油門條件 |
| `ARMING_RUDDER` | 2 | 方向舵解鎖／解除鎖定選項，未 ARM 狀態應避免意外極端 Yaw |
| `FLTMODE1..6` | 0,0,2,2,5,5 | Stabilize/AltHold/Loiter |
| `FLTMODE_CH` | 5 | 不覆寫 CH5 |
| `RC7_OPTION` | 31 | 原飛控 RC7 馬達緊急停止，不覆寫 CH7 |

### 1.2 MAVLink 與安全

| Key | 值 | 工程解釋 |
|---|---:|---|
| `SYSID_THISMAV` | 1 | 目標 FC SYSID |
| `SYSID_MYGCS` | 255 | 初始手機地面站 MAVLink SYSID |
| `SYSID_ENFORCE` | 0 | 尚未啟用 FC SYSID 強制限制；不可等同於無線安全 |
| `SERIAL0_PROTOCOL/BAUD` | 2 / 115 | MAVLink 2，115200 |
| `SERIAL2_PROTOCOL/BAUD` | 2 / 57 | MAVLink 2，57600；**需實體確認 TELEM 接腳是否 SERIAL2** |
| `SERIAL3_PROTOCOL/BAUD` | 23 / 230 | RCIN，230400，不能當成 FC MAVLink UART |
| `RC_OVERRIDE_TIME` | 3 | 覆寫有效逾時秒數，不等於自動降落 |
| `RC_FS_TIMEOUT` | 1 | 飛控 RC 失聯相關時間參數 |
| `FS_THR_ENABLE / FS_THR_VALUE` | 1 / 975 | 遙控失聯參數與門檻；不能推定只用 MAVLink RC 就一定觸發 |
| `FS_GCS_ENABLE / TIMEOUT` | 0 / 5 | **GCS Failsafe 停用** |
| `FS_OPTIONS` | 16 | 會影響部分失聯下的手動控制行為 |
| `ARMING_CHECK` | 0 | 一般解鎖前檢查停用，實飛前須另外處理 |
| `BATT_FS_LOW_ACT/CRT_ACT` | 0 / 0 | 兩種電池事件目前沒有自動動作 |
| `LAND_SPEED` | 50 | 50 cm/s 的低高度降落速度設定 |
| `LAND_REPOSITION` | 1 | LAND 仍允許一定程度位置修正 |

> **已知飛控韌體候選線索**：工作區內含 `arducopter_4.6.3_SDMODELH7V2.apj`（硬體目標 `SDMODELH7V2`、韌體 `ArduCopter V4.6.3`），可作為 SITL 與參數行為對照基準；但實機仍須於 `GATE` 階段透過 `AUTOPILOT_VERSION` / `STATUSTEXT` 及實體 `SERIAL2` 接腳量測做最終確認。

### 1.3 4 個不能混淆的油門值

- `1105 μs` = 操作者尚未通過中央鎖定的最低油門（ARM 前/後待起飛）。
- `1515 μs` = RC3 MIN/MAX 的數學中點；**不是**使用者指定的 App 回彈值。
- `1580 μs` = 使用者確認的 App 定高回彈值；不代表真實馬達輸出的物理懸停推力。
- `MOT_THST_HOVER=0.125` = ArduPilot 內部推力估計值，不可換成 RC3 PWM。

官方 AltHold 說明 `THR_DZ=100` 約等於 40%～60% 油門位置；線性以 1105～1925 換算約 `1433～1597 μs`，屬**軟體預估測試帶**，不能取代該版 ArduPilot 與實際 RC 解碼驗證。`1580` 落在此預估區間，`+5%=1597` 在上緣，`+10%=1615` 超過上緣。大於死區表示「要求爬升」，不是保證升空。

---

## 2. 固定硬體接腳、電氣及啟動

### 2.1 Seeed XIAO ESP32S3 Sense 外接 UART

| XIAO Pin | 真 GPIO | XIAO 功能 | 連接飛控 |
|---|---:|---|---|
| D6 | 43 | UART TX | 飛控 RX |
| D7 | 44 | UART RX | 飛控 TX |
| GND | — | 訊號地 | 飛控 GND |

使用 `UART_NUM_1`, `57600,8N1`（若連接 FC SERIAL2），禁止輸出調試文字至該 UART；空中端 XIAO Sense 因不使用 TinyUSB CDC，可用內建 USB Serial/JTAG 作除錯輸出（注意：地面橋因啟用 TinyUSB CDC 獨佔唯一 USB PHY，不可用 USB Serial/JTAG，見 §12.2）。先驗證 3.3V 邏輯電平／供電供應、飛控實際 SERIAL2 連接埠。**尚未確認的實體 TELEM 接頭不得宣稱已接妥。**

### 2.2 OV3660 原廠相機排線

| Camera | GPIO | Camera | GPIO |
|---|---:|---|---:|
| XCLK | 10 | SIOD (SDA) | 40 |
| SIOC (SCL) | 39 | PCLK | 13 |
| VSYNC | 38 | HREF | 47 |
| D0/Y2 | 15 | D1/Y3 | 17 |
| D2/Y4 | 18 | D3/Y5 | 16 |
| D4/Y6 | 14 | D5/Y7 | 12 |
| D6/Y8 | 11 | D7/Y9 | 48 |
| PWDN | -1 | RESET | -1 |

相機 `D6/Y8` 是內部資料線，和 XIAO 外部 `D6=GPIO43` 完全不同。上述攝影機集合不含 GPIO43/44。必須在板子啟動時驗證 OV3660 sensor PID、PSRAM、攝影機傳輸並正確處理初始化失敗。

### 2.3 固定韌體設定（程式預期）

```c
#pragma once
#define BOARD_NAME "SEEED_XIAO_ESP32S3_SENSE"
#define FC_UART_PORT UART_NUM_1
#define FC_UART_TX_GPIO 43
#define FC_UART_RX_GPIO 44
#define FC_UART_BAUD 57600
#define CAM_PIN_PWDN -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK 10
#define CAM_PIN_SIOD 40
#define CAM_PIN_SIOC 39
#define CAM_PIN_D0 15
#define CAM_PIN_D1 17
#define CAM_PIN_D2 18
#define CAM_PIN_D3 16
#define CAM_PIN_D4 14
#define CAM_PIN_D5 12
#define CAM_PIN_D6 11
#define CAM_PIN_D7 48
#define CAM_PIN_VSYNC 38
#define CAM_PIN_HREF 47
#define CAM_PIN_PCLK 13
```

ESP-IDF `uart_set_pin(port, tx_gpio, rx_gpio, rts_gpio, cts_gpio)`，不可交換 TX/RX。若 GPIO43/44 經板子啟動時預設 UART0 作 log，必須讓 console 使用 USB Serial/JTAG，避免飛控收到 boot log；在連上飛控前使用邏輯分析儀或 USB-TTL 模擬驗證 UART1 輸出完全是合法 MAVLink frame。

---

## 3. 系統資料流與不變量

### 3.1 控制鏈路

```
Android Compose touch
  -> per-pointer InputRepository
  -> Quantizer7 + axis controller
  -> FlightStateMachine + ThrottleMapper
  -> RcSnapshot[latest]
  -> ControlScheduler(50 Hz 起測)
  -> MAVLink 2 RC_CHANNELS_OVERRIDE
  -> TFLink v0x03 frame
     -> UDP / USB-CDC -> Ground ESP-NOW
  -> Air XIAO: verify TFLink outer frame / session / seq
  -> single latest RC slot (no FIFO backlog)
  -> UART_TX_WORKER -> FC
```

### 3.2 一次性事件

```
UI LAND / ARM / mode / 4-tap stop
  -> ActionController (validate state, assign action_id)
  -> MAVLink COMMAND_LONG
  -> TFLink MODE_EVENT / ACTION_EVENT / EMERGENCY_STOP
  -> dedicated bounded event slot/queue
  -> UART_TX_WORKER atomic MAVLink frame write
  -> FC HEARTBEAT / COMMAND_ACK / STATUSTEXT
  -> Android updates confirmed state
```

### 3.3 遙測

```
FC UART_RX -> Air XIAO raw bytes -> TFLink TELEMETRY_RAW
 -> UDP / ESP-NOW bridge -> Android MAVLink streaming decoder
 -> TelemetryRepository -> StateFlow -> top bar, map, messages
```

### 3.4 影像

```
OV3660 -> esp32-camera JPEG frame -> UDP fragment VIDEO_FRAME_CHUNK
 -> Android VideoFrameAssembler -> JPEG decode -> VideoSurface
                                      -> OpenCV latest-frame -> ArUco -> Overlay
```

### 3.5 全系統不變量

- 同一時刻只有一個有效的**控制** session；telemetry/video 仍可獨立返回；模式／操作事件不與普通 RC 共用最新單槽。
- UART TX 僅一個 writer，一個完整 MAVLink frame 不能被不同訊息的位元組穿插；UART RX 為獨立全雙工任務。
- Android 畫面更新不控制 RC 發送節奏；低優先影像與 OpenCV 不同步阻塞控制。
- 普通 RC 使用最新值；沒有控制封包也不能一直重播最後一筆；不能在失聯時盲目發最低油門。
- 不允許未經飛控確認的模式切換/ARM 結果使 UI 顯示成功；收到 COMMAND_ACK ACCEPTED 仍須以 HEARTBEAT（armed/mode）確認實際狀態。
- 已四連點停機後必須保持 emergency latch，不自動重新連線恢復 ARM。

---

## 4. Android UI 規格：完全遵照草圖

### 4.1 主畫面

- `Activity` 固定飛行主畫面橫向；從 Android window inset 取得有效 viewport，不在被裁切的導航列/瀏海下放重要搖桿。
- 頂部單行：`Mode | Altitude | Speed | Vbat | GPS satellites | Data rate | Latency | Settings ⚙`。
- 中央三欄權重 `0.20/0.55/0.25`，左為可滾動文字訊息；中為 VideoAnalysisContainer；右為地圖，GPS valid 才保持機體位置中心，無網路/圖資切網格。
- 底部：左搖桿、LAND、停機、ARM、右搖桿；左右搖桿按壓區應獨立且可同時 touch，不可讓地圖手勢覆蓋右搖桿。
- 顯示實際模式與 ARM、Link、CenterLatch、七級距；異常狀態可見但不阻礙緊急停止四連點。
- 地圖使用手機可用網際網路，控制 UDP 需綁定指定 Wi-Fi `Network` 的 `SocketFactory` 或 datagram socket network；不可因 SoftAP 沒有 internet 就把飛控控制走行動網路。
- 遙測 stale 顯示 `--`/灰化；數據速率從應用層計算；`Latency` 在沒有實際 ping/echo 或同步時不把 `now-lastTelemetry` 偽裝成 RTT，明確可顯示 `Age`。

### 4.2 左搖桿觸控

- 正常飛行中握柄中心，向上為 Throttle 正級距、向下為負級距、左右為 Yaw；採一次觸控單軸鎖定。
- 首次超出 deadzone，以 `abs(dx)` 與 `abs(dy)` 取主軸並鎖定至放開；只用鎖定軸投影距離計算級距，另一軸強制 0。
- ARM 前/ARM 後但尚未觸發 CenterLatch，油門握柄**視覺上在底部**；起飛動作只認可從油門底部有效觸控區開始、且在 ARM 成功後新 `pointerDown` 的一次掃桿，不能沿用 ARM 前按住的手勢。
- ARMED_LOW 期間也允許使用者透過不同手勢選 Yaw 單軸，但須避免未 ARM 狀態觸發方向舵解鎖/解除鎖定組合。底部油門手勢和水平 Yaw 手勢的 hit region 必須不重疊，功能單元測試覆蓋。
- 起飛掃桿進中心 `±5%` 的**有效中央帶**之後 `centerLatched=true`，握柄回彈中心從最低改到 1580。該次拖曳可繼續向上推；到中央前放開回 1105，到中央後放開回 1580（不依賴已離地）。
- ACTION_CANCEL、畫面失焦、pointer 遺失都視為釋放該手勢；空中失焦不等於直接降最低油門，交給 FlightSafetyGuard。

### 4.3 右搖桿觸控

- Roll/Pitch 同時操作；記錄獨立 pointer ID。
- `r = min(hypot(dx,dy)/R, 1)` 判斷七級距；若 `r>0`，將標量輸出向量化：`axisX = level * dx/hypot(dx,dy)`，`axisY = level * dy/hypot(dx,dy)`。使用相同 `sign convention` 所對應的前後/左右控制方向。
- 放開與取消皆立即恢復 Roll/Pitch 中立 PWM（1511/1505）；不累加多個 pointer 的位置。

### 4.4 七級距（LOCKED）

| 中心距離 | Level 絕對值 |
|---|---:|
| [0,5%) | 0 |
| [5,18%) | 1% |
| [18,30%) | 5% |
| [30,42%) | 10% |
| [42,54%) | 20% |
| [54,70%) | 40% |
| [70,85%) | 50% |
| [85,100%] | 70% |

跨門檻採建議 `1% R` 空間遲滯（**無時間等待**），Haptic 只有 level 改變才觸發，震動與動畫不得延遲 ControlScheduler。對角線 40% 分別約 28.284%，不要錯算兩軸各 40%。

---

## 5. PWM 精確換算與 test vectors

### 5.1 一般三軸

`p = signed level ∈ [-0.70, 0.70]`；

```
if p == 0: pwm = trim
if p > 0:  pwm = trim + round_half_up(p * (max - trim))
if p < 0:  pwm = trim - round_half_up(abs(p) * (trim - min))
```

結果 `clamp(min,max)`，量化前先套用右搖桿向量分量，單軸正負方向需要在 SITL 的 RC Input 頁驗證，**不可只看畫面箭頭就宣稱 Pitch 反向正確**。

### 5.2 油門：兩段不對稱七級距

```
LOW = 1105
CENTER = 1580          # 使用者實測操作回彈值
MAX = 1925
L in {0,1,5,10,20,40,50,70}  # 百分比整數
if negative: pwm = round_half_up(CENTER - (L / 70) * (CENTER - LOW))
if zero:     pwm = CENTER
if positive: pwm = round_half_up(CENTER + (L / 100) * (MAX - CENTER))
```

使用十進位或整數分數運算以避開 JVM 浮點四捨五入差異；單位 μs。ARM 前與 ARMED_LOW 不調用 center mapper，而直接 CH3=1105。

| Level | PWM | Level | PWM |
|---:|---:|---:|---:|
| -70% | 1105 | +1% | 1583 |
| -50% | 1241 | +5% | 1597 |
| -40% | 1309 | +10% | 1615 |
| -20% | 1444 | +20% | 1649 |
| -10% | 1512 | +40% | 1718 |
| -5% | 1546 | +50% | 1753 |
| -1% | 1573 | +70% | 1822 |
| 0% | **1580** | — | — |

**重要**：離散級距本身不能同時保證「每個微小移動都產生連續 PWM 變化」，V4 實作必須按本表階梯輸出，不改成線性滑動油門。`1580` 的回彈行為只在已核准的高度控制模式使用。

### 5.3 飛控輸入死區和觀察點

`THR_DZ=100`：依 ArduPilot 官方 AltHold 文件，油門中心附近約 40%～60% 是不要求升降的區間，以本機行程線性換算約 `1433..1597`。實際**起飛**還取決於模式、EKF/GPS、馬達推力、ARM、地面檢測和實機安全條件，不得宣稱達 +10% 就必起飛。

---

## 6. 飛行與油門狀態機（可實作契約）

### 6.1 狀態集合

`DISCONNECTED, DISARMED, ARMING, ARMED_LOW, CENTER_APPROACH, CENTER_LATCHED, CLIMB_REQUEST, FLYING, LANDING, LINK_LOST, EMERGENCY_LOCK`。

### 6.2 事件集合

```
TelemetryHeartbeat(mode, armed, time)
TelemetryLandedState(state, time)
TelemetryStale
ArmPressed
ArmAccepted / ArmRejected / ArmTimeout
TakeoffTouchDown(pointer, start_zone)
TakeoffTouchMove(position)
TakeoffTouchUp / TakeoffTouchCancel
LandPressed
ModePressed(mode)
EmergencyTap
LinkLost
LinkRestored
DisarmedConfirmed
```

### 6.3 轉移規則（不得偷做自動行為）

| 當前 | 事件/守衛 | 新狀態 | CH3 行為 |
|---|---|---|---|
| DISARMED | 校準有效、FC 新鮮且模式為受支援定高模式、ARM pressed | ARMING | 1105 |
| ARMING | FC HEARTBEAT armed=true | ARMED_LOW | 1105 |
| ARMING | REJECTED/timeout | DISARMED 或錯誤顯示 | 1105 |
| ARMED_LOW | ARM 成功後新的底部觸控，垂直軸 | CENTER_APPROACH | 起飛負向曲線 |
| CENTER_APPROACH | 位置進入中央有效帶 | CENTER_LATCHED | 1580；永久鎖住回彈（直到 disarm） |
| CENTER_APPROACH | touch up/cancel 未過中央 | ARMED_LOW | 1105 |
| CENTER_LATCHED | 向上超過中央死區 | CLIMB_REQUEST | 正向七級距 |
| CLIMB_REQUEST | 放手 | CENTER_LATCHED / FLYING（依 FC） | 1580 |
| 任一正常已 ARM 狀態 | FC `landed_state=IN_AIR` 且資料新鮮 | FLYING | 中央規則保留 |
| 已 ARM | LAND 實際確認 | LANDING | 經驗證降落策略（預設維持 1580 中立覆寫並允許 Roll/Pitch/Yaw 微調），**非普通起飛曲線** |
| LANDING | 操作者切回 ALT_HOLD/LOITER 且 FC HEARTBEAT 確認（未觸地 disarmed） | CENTER_LATCHED / FLYING | 立即恢復 1580 中位回彈（不需重掃底部） |
| 任意 | 確認 FC disarmed | DISARMED | 1105、clear latch |
| 任意 | 四次有效 emergency tap | EMERGENCY_LOCK | 停一般 RC、強制停機事件優先 |
| 任意可控制 | 有效控制中斷 | LINK_LOST | 不重播舊 RC；不盲目輸出 1105 |

### 6.4 重要守衛

- **模式守衛**：本書中央油門控制只預期 `ALT_HOLD` 與 `LOITER`，不是「所有 GPS 相關模式」。如非相容模式，不得自動以 1580 宣稱安全維持高度。SITL 首版應限制開始 ARM + 起飛流程僅在支援模式。
- **觸控守衛**：先 ARM 再 `pointerUp`，再新的 `pointerDown`；原先已按住的 Y 位置不能直接當作起飛動作。新 touch 從底部指定 ROI 開始才為起飛手勢。已在正向區時點按，不能跳過中央掃桿。
- **CenterLatch 守衛**：未走過中心前 release→1105；已走過中心後 release→1580，**不需要等實際離地**。定高模式回彈已鎖住時，也可正常控制 Yaw 單軸。
- **已離地回報缺失**：不憑 GPS 高度猜測飛機正在空中。可維持已鎖中心的手動控制，但顯示 `LandedState unknown`，禁止據此啟動自動操作。
- **模式於空中突變**：若切入不相容模式，App 顯示高優先警告，停止用定高中位假設決策。不得自動把 CH3 跳到 1105 或從 1580 跳到任意新值；使用經 SITL 驗證的接管策略。若尚未建立策略，此情況為實飛阻擋項目。
- **LAND 與復飛（Go-Around）守衛**：只能在 FC `HEARTBEAT` 真正確認進入 `LAND` 模式後才切到 `LANDING`（不能單靠「按下 LAND」切換）。因 `4oo.param` 設定 `LAND_REPOSITION=1`，`LANDING` 期間右搖桿（CH1 Roll / CH2 Pitch）與左搖桿水平（CH4 Yaw）仍保持有效輸出供避障修正。**特別注意無硬體 RC 接收機時的 `CH3=0 (release)` 陷阱**：若實機未接傳統遙控接收機，送出 `CH3=0` 會使飛控退回讀取無訊號的硬體 `RCIN` 而觸發 `FS_THR` 失控保護；因此在純 MAVLink 控制下，`LANDING` 預設維持 `CH3=1580`（位於死區內，由 ArduCopter `ModeLand` 依 `LAND_SPEED=50` 自動控制下降率，同時維持 `RC_OVERRIDE_TIME=3s` 有效），並在 SITL `H04` 驗證確認。若降落途中操作者按回 `ALT_HOLD` 或 `LOITER` 並獲 FC 確認，狀態機直接回到 `CENTER_LATCHED / FLYING`（`CH3=1580`），禁止要求在空中重新由 `1105` 掃桿。
- **失聯**：不將 UI inactivity、網路中斷、FC telemetry stale 當成完全相同事件；分開記錄 `inputLost`、`controlLinkLost`、`fcTelemetryStale`。

### 6.5 Kotlin 核心介面（Codex 要求實作，不准空殼）

```kotlin
data class RcFrame(val rollUs: Int, val pitchUs: Int, val throttleUs: Int, val yawUs: Int)
data class FlightObservation(
    val armed: Boolean?, val mode: FlightMode?, val landed: LandedState?,
    val receivedAtElapsedMs: Long, val isFresh: Boolean
)
sealed interface PilotEvent
interface Clock { fun elapsedMs(): Long }
interface FlightStateMachine {
    val state: StateFlow<FlightPhase>
    fun reduce(event: PilotEvent, observation: FlightObservation): FlightDecision
}
interface ThrottleMapper {
    fun map(phase: FlightPhase, signedLevelPercent: Int): Int
}
interface ControlRepository {
    fun snapshot(): ControlSnapshot // immutable and atomic
    fun submitJoystick(input: JoystickInput)
}
```

`FlightDecision` 同時輸出新 state、目前安全的 `RcFrame` 或 `release/hold` 決策、必要的事件、可顯示原因。禁止在 StateFlow 的 Collector 裡附帶不受控制的 ARM 網路 side-effect；由單一 CommandDispatcher 根據一次性事件派送。

---
## 7. LAND、ARM、四連點緊急停機的可靠事件管線

### 7.1 ARM

- App 發送 `COMMAND_LONG` 的 `MAV_CMD_COMPONENT_ARM_DISARM(400)`：`param1=1, param2=0`。不允許 force arm。
- 發送前持續輸出 CH3=1105，依 `RC_OPTIONS=32` 進行低油門守衛。`ARMING_CHECK=0` 是現有飛控弱點，**不能把 App 的 UI 驗證當作等同 FC 全部 pre-arm checks**。
- ARM 發出後 UI 顯示「解鎖中」；收到 `COMMAND_ACK` 僅標記接受與否，仍要看到新鮮 `HEARTBEAT.base_mode & MAV_MODE_FLAG_SAFETY_ARMED` 才顯示「已解鎖」。逾時/拒絕可重試必須由操作者重新明確發起，不擅自無限重傳。

### 7.2 模式／LAND

- 總共有**五個** App ControlScheduler 週期，各送一個含 `MAV_CMD_DO_SET_MODE(176)`（`COMMAND_LONG` 參數固定為 `param1=1.0f [MAV_MODE_FLAG_CUSTOM_MODE_ENABLED]`, `param2=custom_mode`, `param3..7=0.0f`）以及該週期**最新 RC** 的 MODE_EVENT，五次同一 action_id，每包不同的 TFLink `seq`。
- MODE_EVENT 的模式 command 在 S3 若已經成功完成該 action_id 的 UART write，可去除後續重複 command；但**每一包的 RC 子訊息都必須照最新序號更新最新槽**，不可被 action_id 去重連帶刪掉。也可在性能允許時轉送五次等冗餘模式指令，這是實作選項；兩種策略不得改變「App 五包／有最新 RC／UI 依 FC 實際模式確認」的行為。選定策略需在同一份測試契約中固定。
- ArduCopter 常見 mode custom value：`STABILIZE=0`、`ALT_HOLD=2`、`LOITER=5`、`LAND=9`；必須根據目標 Copter 版本 SITL 實際回報核對，不以文件數值替代 runtime 確認。
- LAND 必須先顯示「切換中」，FC 進 LAND 才開始 `LANDING`；如 §6.4 所述，在無硬體 RC 接收機備援的條件下，不可盲目送 `CH3=0 (release)` 導致飛控落入 `FS_THR`，預設維持 `CH3=1580` 死區中立並於 SITL `H04` 實測確認。

### 7.3 停機：四連點，沒有普通停機捷徑

- 底部文字固定 `停機`；四次**有效 click**，不是長按、雙擊加確認或「點到第 3 下」就觸發。
- 點擊 1、2、3：僅更新 UI 計數及警示樣式；**絕對沒有**停機 MAVLink 或 TFLink EVENT。未完成有效節奏時清計數。
- 時間門檻起始**測試值**：相鄰不超過 650ms、四次總跨度不超過 2s。這些不是使用者確認的硬性規格，建置時做成可配置參數並用 UI／單元測試驗證；若正式確認須經修訂文件。
- 第 4 下：App 立即建立不重複 `action_id`，編碼 `MAV_CMD_COMPONENT_ARM_DISARM` `param1=0,param2=21196`（force disarm），建立最高優先 `EMERGENCY_STOP`；在正常控制週期之外優先送出，建議在五個發送機會中冗餘送同 event ID（測試可配置；不是一般 RC 逐包 ACK／重試）。
- **先向 S3 送出停機事件並確認寫入發送流程，再取消普通 RC 生產**。不得先 destroy Transport/Socket 導致緊急 command 無法送出。發出時立即呈現「停機指令已送出／等待飛控確認」，**只有 FC HEARTBEAT armed=false 才顯示「確認停機」**。
- **緊急事件冗餘與鎖定相容**：EmergencyLatch 一旦觸發就拒絕普通 RC/ARM/MODE，但**仍允許同一 `(session_id, action_id)` 緊急停機事件在首次 UART 完整轉送成功之前提供後續送出機會**；只有當 `uart_tx_worker` 回報完整寫入後，才標記 `forwarded` 並丟棄同 ID 重複命令。否則「一收到就鎖定」會把尚未真正寫入 UART 的緊急指令也阻擋。
- 空中 S3 接有效緊急包：緊急事件排最高優先、丟棄待發普通 RC、拒絕後續積壓的舊 ARM／MODE、EmergencyLatch 生效、**保留 UART 遙測回傳**。禁止自動清除鎖定；必須經 disarmed + 操作者人工復原流程。
- **風險**：強制解除鎖定會使飛行中的多旋翼直接失去動力，可能墜落；僅可在 SITL 或拆槳台架測試通訊執行，再制定實機操作安全規程。

### 7.4 各端命令區分

| 動作 | App | Air S3 | FC | 確認方式 |
|---|---|---|---|---|
| ARM | 一次 action event、CH3=1105 | 轉送，不做校準 | COMMAND 400/param1=1 | HEARTBEAT armed=true |
| LOITER/ALTHOLD | 五 MODE_EVENT，附最新 RC | 不把 MODE 去重套在 RC 上 | COMMAND mode | HEARTBEAT.custom_mode |
| LAND | 五 MODE_EVENT，附最新 RC | 同上 | mode LAND | HEARTBEAT mode、landed state |
| 停機 1～3 taps | UI 進度 | 無動作 | 無動作 | UI 計數 |
| 停機 4 taps | 緊急事件，鎖定 | 優先 UART 寫入、鎖定 | force disarm | HEARTBEAT armed=false |

---

## 8. MAVLink 2 控制與解析的固定契約

### 8.1 識別碼與有效值

- GCS App source: `system_id=255` 初始；component ID 使用 GCS 角色適當固定值（推薦 `MAV_COMP_ID_MISSIONPLANNER=190`，如果函式庫不同要整組契約核對）。
- FC target system=1，component 以實際 HEARTBEAT 確認（常見 autopilot 1）。
- `RC_CHANNELS_OVERRIDE` CH1 Roll、CH2 Pitch、CH3 Throttle、CH4 Yaw；**CH5、CH7 都不覆寫**；CH6、CH8 也不覆寫。
- `chan1..chan8: UINT16_MAX(65535)=ignore`；`0=release to radio`；一般 RC 的 CH5～8 永遠 65535；CH1～4 用實際 PWM。`chan9..chan18` 的 ignore/release 語義不同，**全部 0（或生成器的有效 ignore 值）**，不得一律用 CH1..8 的 release 值；V4 不操作 CH9..18。
- **MAVLink 2 Payload Zero-Trimming（尾端零位元組截斷）強制規則**：依 MAVLink 2 官方序列化規範，發送端（Encoder）在填入 header `len` 與計算 X.25 CRC（含 `CRC_EXTRA`）前，**必須截斷序列化 payload 尾端所有連續的 `0x00` 位元組（但至少保留首個位元組，最小長度為 1）**。例如：
  - `RC_CHANNELS_OVERRIDE (msg_id=70, CRC_EXTRA=124)`：當 `chan9..18=0` 且 `target_component=1` 時，尾端 20 個 `0x00` 擴充位元組被截斷，`payload_len = 18 (0x12)`，完整 MAVLink 2 frame 長度為 `30 bytes`。
  - `COMMAND_LONG (msg_id=76, CRC_EXTRA=152)`：當 `target_system=1, target_component=1, confirmation=0` 時，尾端第 33 個 byte（`confirmation=0x00`）被截斷，`payload_len = 32 (0x20)`，完整 MAVLink 2 frame 長度為 `44 bytes`。
  - 接收端（Decoder）收到 `payload_len < 結構完整長度` 的 MAVLink 2 封包時，必須先在尾端補 `0x00`（Zero-extension）至完整結構長度後再解碼欄位。這確保正式 MAVLink 2 產生器與 `shared/fixtures/tf_contract_vectors.json` 完全 bit-exact 一致。
- App 建立 MAVLink 2 frame，包含正確 magic、payload len、sequence、CRC extra；不要自己造一個只有 RC 8 bytes 的假 MAVLink 內容。使用正式 MAVLink XML 產生碼或經驗證函式庫。
- Heartbeat: App 約 1Hz 發送正確 GCS `HEARTBEAT`；這與搖桿頻率不同。S3 **不替失聯 App 補發 GCS heartbeat**。App 不必等 RC 每包 ACK；解析 COMMAND_ACK 是一次性操作的回報途徑。

### 8.2 最小 MAVLink 資料清單

| 訊息 | App 解析用途 | stale 的表現 |
|---|---|---|
| HEARTBEAT | FC mode、Armed、在線 | 不能宣稱已連線/已切模式 |
| COMMAND_ACK | ARM、Mode、LAND 等命令結果 | 顯示尚未確認/超時 |
| RC_CHANNELS | 實際 RC 對應，地面驗證 | 驗證通道視圖停止更新 |
| EXTENDED_SYS_STATE | LandedState | 未提供時顯示 Unknown |
| GLOBAL_POSITION_INT | 機體相對高度、經緯度 | 地圖標記為 stale |
| GPS_RAW_INT | 衛星與 fix | 不把 last good count 當即時值 |
| VFR_HUD | speed | 舊值灰化 |
| SYS_STATUS / BATTERY_STATUS | Voltage/remaining | `--` |
| STATUSTEXT | 警告與錯誤 | 訊息佇列記錄時間 |
| AUTOPILOT_VERSION | 飛控韌體版本（如可取得） | 支援能力未確認 |

`RC_CHANNELS` 是測試/除錯資料，並非每台 FC 預設回傳；由 App 請求必要 telemetry，限制頻率避免淹沒 UART。

### 8.3 MAVLink 處理原則

- 接收是 Byte Stream，可能一次讀到半個 frame、多個 frame、雜訊或 CRC 錯誤；App decoder 必須增量處理、可重新同步、記錄 parse failures。
- 使用每個 `HEARTBEAT` 來源的 system/component 交叉確認 FC，不把其他地面站 HEARTBEAT 誤判成 FC。
- `GLOBAL_POSITION_INT.relative_alt` 為 mm，換算 m 時除 1000；GPS lat/lon 為 degE7；電池單位依訊息定義轉換，負值／未知 sentinel 不亂填 0。
- 無法直接得到真正 RTT 時只顯示 `Telemetry age`；若要呈現「延遲」必須建立明確探測與時鐘語義的診斷流，不能拿 App 和 S3 各自的未同步 monotonic timestamp 相減。

### 8.4 57600 UART 頻寬預算（務必量測）

- 8N1 57600 bit/s ≈ **5760 Byte/s（單一方向）** 原始理論上限，UART 是全雙工，TX/RX 各有此物理限制。
- MAVLink 2 RC frame 約 30～50 bytes（依 extensions／簽章）。50Hz 約 1500～2500 Bytes/s，留給 App 其他命令與 FC TX 遙測的可用空間有限，還須算各通路自身協定與 queue 延遲。
- 控制 50Hz 是**起測目標**，不承諾實際固定延遲；`ControlScheduler` 需記錄 schedule drift，UART writer 記錄 queued age。不得在 S3 再加入第二個固定 20Hz RC 編碼迴圈。
- 若超過測得性能預算，先降低**影像**負載，再調整非必要 telemetry；任何改動已鎖定的 RC 發送頻率／操控語義前需報告測試結果並核准。

---

## 9. TFLink on-wire protocol v0x03：精確位元組契約

**所有網路位元組資料均採二進位；非 JSON、非字串串接；只需 TFLink 外框的有限解析在 S3。** 定義唯一的 Kotlin/C/Python 交叉 golden vectors。

### 9.1 outer frame layout

| byte offset | 欄位 | 型別/長度 | 格式 |
|---:|---|---:|---|
| 0..1 | magic | 2 byte | ASCII `TF` = `54 46` |
| 2 | version | u8 | 固定 `0x03` |
| 3 | msg_type | u8 | 如 0x01/0x02 |
| 4 | flags | u8 | V4 初始 **0**；非 0 如不支援則 reject |
| 5 | sender_id | u8 | `1=App`, `2=Air`, `3=Ground diagnostic`（地面橋轉送不篡改 App sender） |
| 6..7 | payload_len | u16 LE | 不含 header/CRC |
| 8..11 | seq | u32 LE | 各 `(session,sender,type)` 獨立單調遞增 |
| 12..15 | session_id | u32 LE | 已授權的控制工作階段識別，**不是加密鑑別本身** |
| 16..19 | sender_mono_ms | u32 LE | 發送方單調時鐘 32-bit wrap，僅診斷用 |
| 20..(20+N-1) | payload | N bytes | 依 type |
| 20+N .. 21+N | crc16_x25 | u16 LE | CRC 覆蓋前 20+N bytes，不含 CRC 本身 |

完整 frame `length = 22 + payload_len`。控制 ESP-NOW `length<=250`，即 `payload_len<=228`。**網路接收：先驗長度/版本/類型、再配置記憶體／讀 payload；不得依未經驗證的 length 無界配置。**

CRC-16/X25 `init=0xFFFF, refin=true, refout=true, poly=0x1021 (reflected 0x8408), xorout=0xFFFF`；測試字串 `"123456789" -> 0x906E`。CRC **沒有**認證或防重播能力。

**CRC 實作警告**：上述 `xorout=0xFFFF` 只屬於 TFLink **外框**的 CRC-16/X25。MAVLink2 訊息的 X.25 accumulator 是 `init=0xFFFF`、加入 `CRC_EXTRA` 並以其協定的原始 remainder 寫入 checksum（**不能再照 TFLink 的 xorout 規則把 MAVLink checksum 反相**）。兩種 CRC 使用不同完成規則；shared golden vectors 分開驗證。

### 9.2 Type 列表

| 類型值 | 名稱 | 範圍 | Payload |
|---|---|---|---|
| `0x01` | RC_DATA | App→Air | **1 個**完整 MAVLink2 `RC_CHANNELS_OVERRIDE` frame |
| `0x02` | MODE_EVENT | App→Air | `action_id:u32` + `cmd_len:u16` + `rc_len:u16` + `cmd_frame` + `rc_frame` |
| `0x03` | ACTION_EVENT | App→Air | `action_id:u32` + `cmd_frame`（完整 COMMAND_LONG，ARM 等） |
| `0x04` | EMERGENCY_STOP | App→Air | `action_id:u32` + `cmd_frame`（force DISARM） |
| `0x10` | TELEMETRY_RAW | Air→App | 從 UART 連續讀取的原始 byte slice，不加自訂 MAVLink 解析 |
| `0x20` | VIDEO_FRAME_CHUNK | Air→App Wi-Fi UDP | 見 §14 的視訊分段 header + JPEG slice |

`MODE_EVENT`、`ACTION_EVENT`、`EMERGENCY_STOP` 的 `action_id` 必須與当前控制 session 一起形成操作識別；u32 little-endian；`action_id` 自增（遇 session restart 不可沿用舊 session），並紀錄生成時間與有效期。`cmd_len`/`rc_len` 是 payload 內部長度（完整 MAVLink frame），不能誤用 MAVLink payload length。

### 9.3 MODE_EVENT 精確 offsets（相對 TFLink payload 開始）

```
0..3  action_id       u32 LE
4..5  cmd_len         u16 LE
6..7  rc_len          u16 LE
8..   cmd_frame       cmd_len bytes
8+cmd_len..         rc_frame (rc_len bytes)
```

驗證 `payload_len == 8 + cmd_len + rc_len` 且 `cmd_len>0 && rc_len>0`，兩個完整 MAVLink frames 可由 App/host tests 合法產生。S3 若只檢查 TFLink 外框，至少校驗此 `length`，再將 cmd、rc 分別完整寫入（S3 不必解析 MAVLink 字段）。

### 9.4 序號、時鐘及控制權

- `seq` 在 **相同 `(session_id, sender_id, msg_type)`** 內獨立單調遞增；視頻 `seq`、遙測 `seq` 不應打亂 RC 的防重播比較。每個 `(session_id, sender_id, msg_type)` 首次收到合法封包時初始化 `last_seq = seq`；後續封包須同時滿足 `int32_t(new_seq - last_seq) > 0` 且 `uint32_t(new_seq - last_seq) <= MAX_SEQ_JUMP`（建議預設 `65536`），以正確支援 u32 回捲並拒絕過大跳號與重播；精確 compare helper 寫入共享測試。
- 不能直接把 Android 及 ESP32 自己的 `sender_mono_ms` 互減判定時效（時鐘未同步）；Air 收到有效 RC 時記錄**本機** `received_at_mono_ms`，使用本機經過時間決定是否超時。
- 初始建議 `link_stale_ms=300`（待 SITL 驗證），控制過時後不得繼續送上一次的非零 RC；飛控 `RC_OVERRIDE_TIME=3s` 只表示 FC 覆寫逾時，**不是**可接受的全套安全接管方案。
- 重新上線應更換 session，先完成裝置授權與 FC 狀態重讀；Air 不接受舊 session 的普通事件。`session_id` 只是 routing/anti mix 的識別，強制控制必須依 Wi-Fi/ESP-NOW 的真實授權/加密約束與防重播策略。
- 應分開維護「控制權（`ControlTransport`）」與「單向影像接收（`VideoTransport`）」：同一已授權 App 可在 USB ESP-NOW 與 Wi-Fi UDP 控制通道間切換，**同一時刻只有目前被選中的單一 `ControlTransport` 可發送控制指令**；但當控制走 USB ESP-NOW 時，若手機 Wi-Fi 同時連線至空中 SoftAP，允許 `VideoTransport`（UDP `17303`）被動接收 JPEG 影像分片，不視為雙重控制衝突。

### 9.5 封包有效性檢查順序（Air）

1. Datagram / USB frame `size >= 22`。
2. Magic、Version=3、msg_type 白名單、flags=0。
3. Payload length 與實收長度精確一致；若 ESP-NOW 路徑 max 250。
4. CRC16/X25 正確。
5. Source transport 已授權、Sender ID 與 session 合法；拒絕非控制來源的 RC/Action。
6. Seq 對該 `(session,sender,type)` 是新值；模數防 wrap。
7. Type-specific 長度與命令事件 expiry/lockout 檢查。
8. 將 RC 更新 latest slot，事件放 bounded slot/queue，Emergency 置頂；不可在 Wi-Fi callback 內阻塞 UART。

`CRC fail, length fail, stale seq, wrong session, unpaired source` 計數獨立暴露於診斷，不用飛行 UI 的「Latency」誤展示為 RTT。

### 9.6 USB CDC framing（Android ↔ 地面橋）

使用 `u16 LE total_TFLink_frame_length` + 恰好 N bytes TFLink frame；N 需 `22..250`（地面 ESP-NOW 只接控制/遙測，視頻不經此模式）。USB 接收狀態機 `READ_LEN_0 -> READ_LEN_1 -> READ_PAYLOAD_N -> CHECK -> EMIT`；處理 half read、two frames in one read、zero read、disconnection/reconnect、非法 length reset；超時清除半包。禁止 `read()` 誤當恰好讀完整封包，禁止使用換行分隔二進位。

### 9.7 若跨 Wi-Fi 同時有影像

影像的 `0x20` 可超過 250 bytes（例如完整 UDP datagram 大小 1200）但**只走 UDP video port**；`0x01..0x04/0x10` 維持 ESP-NOW 相容大小。不可把影像封包意外交給 ground USB/ESP-NOW transport。每一個 type 的 `max_payload_size` 在 codec 中顯式配置。

---

## 10. 訊息生命週期、佇列與競爭條件

### 10.1 S3 UART writer 要求

- 只有 `uart_tx_task` 能調用 `uart_write_bytes`；其他任務投遞 **完整 MAVLink frame 的單位**，不能將 command、RC 以裸位元組任意 interleave。
- 發送策略：`Emergency` 最高，`Action/Mode` 次之，`Latest RC` 再次；**永遠在目前完整 UART frame 寫完的邊界**才切換種類。UART 不可以在 message 中途搶佔。
- RC 使用單一 `(bytes,len,seq,received_at)` 原子替換儲存槽，已有更舊未發 RC 時直接覆蓋；若 UART 正在輸出 RC，不中途截斷。
- Mode/Action 為 bounded 小佇列（首版推薦 8 條），隊列滿應回報 local fault 並禁止宣稱命令送達。不得無界排隊危險舊 ARM。
- ACTION_EVENT 應以 `(session_id,action_id,type)` 控制冪等：第一次在完整 UART write 後才標為 `forwarded`；若此前因 UART 錯誤尚未轉送，後續有效冗餘事件可作為再次傳送機會。沒有飛控 ACK 不能聲稱 FC 已執行。
- `MODE_EVENT` 的 action command 可依工作政策去重/保持 5 次 FC 轉送，但**RC 子訊息永遠獨立更新**。首次 UART 送 mode 完整訊息後，哪怕後續 packet 被認為 duplicate，仍更新最新 RC。模式操作不得連續封鎖 RC 超過一個可量測的有界排程窗口。
- `EMERGENCY_STOP` 要鎖定命令收發路徑：清掉普通 RC 與待執行 ARM（含已在事件佇列中尚未被送出的），先確保緊急 command 完整寫入，再關閉普通 UART TX 發送；UART RX 繼續上報 FC disarmed 結果。

### 10.2 不可發生的死鎖與順序問題

- `wifi_callback` 等待 `UART drain`：**禁止**。
- Android 控制 coroutine 等待 OpenCV JPEG `Mat` mutex：**禁止**。
- 觸控 UI component 自行重試 UART/UDP：**禁止**。
- 同一 MODE_EVENT 被當成「最新 RC」，覆蓋掉 ACTION 佇列：**禁止**。
- Emergency 後普通 `ARM` 因 USB/ESP-NOW 延遲到達才轉 UART：**禁止**。
- 重連後最後非零 `RC` 被「恢復 session」重新送出：**禁止**。
- 每次 telemetry fragment 都重置 MAVLink 解析器：**禁止**；必須保持串流 parser state。
- 影像片段集滿後未釋放 old frame buffer，耗盡 PSRAM：**禁止**。

### 10.3 建議有界策略（BASELINE，可量測調整）

| 工作 | 緩衝上限 | 滿載策略 |
|---|---|---|
| Latest RC | 1 complete frame | newer replaces older |
| ActionQueue | 8 complete actions | reject newer non-emergency + log fault |
| EmergencySlot | 1 | preempts stale RC/action |
| Telemetry UART bytes | 4KiB ring 起測 | 按訊息段轉送；溢位計數，App parser 可重同步 |
| JPEG ready frame | 1 完整影格 | drop older untransmitted frame |
| Android Vision input | 1 latest frame | drop older, no backpressure on ControlScheduler |
| Android video reassembly | max 2 frames | timeout/drop incomplete |

上限是工程初始值，不是使用者原稿要求；Codex 應將它們放 `config` 並撰寫擁塞壓力測試。

---
## 11. Android App：專案、Gradle、檔案級 API 規格

### 11.1 Repo/package tree（建立實際可編譯檔案）

```
android/
  settings.gradle.kts
  build.gradle.kts
  gradle/libs.versions.toml
  gradle/wrapper/...
  app/build.gradle.kts
  app/src/main/AndroidManifest.xml
  app/src/main/java/tw/taiwanfly/tflink/
    TFLinkApplication.kt
    MainActivity.kt
    navigation/AppNavigation.kt
    ui/flight/{FlightScreen,FlightViewModel,FlightUiState,FlightUiAction}.kt
    ui/components/{TelemetryBar,MessagePanel,LeftJoystick,RightJoystick,JoystickLevelIndicator,FlightActionBar}.kt
    ui/video/{VideoAnalysisContainer,VideoSurface,ArucoOverlay,VisionStatusBar}.kt
    ui/map/{DroneMapPanel,GridMapFallback,MapProvider}.kt
    ui/settings/{SettingsScreen,ConnectionSettings,AircraftSettings,JoystickCalibrationScreen,VisionSettingsScreen}.kt
    domain/input/{PointerTracker,JoystickQuantizer7,AxisLockController,DualAxisController,InputRepository}.kt
    domain/flight/{FlightStateMachineImpl,ThrottleMapperImpl,CenterLatch,EmergencyStopController,ActionDispatcher}.kt
    domain/aircraft/{AircraftProfile,AircraftProfiles,RcCalibration,AircraftProfileRepository}.kt
    protocol/mavlink/{MavlinkCodec,MavlinkStreamParser,RcOverrideFactory,CommandFactory,TelemetryMapper}.kt
    protocol/tflink/{TfFrame,TfFrameCodec,CrcX25,SequenceManager,ActionIdGenerator}.kt
    transport/{TfTransport,UdpTransport,UsbCdcTransport,TransportManager,TransportState}.kt
    service/{FlightLinkService,ControlScheduler,TelemetryService,LinkHealthMonitor}.kt
    video/{VideoChunkDecoder,VideoFrameAssembler,JpegDecoder,VideoRepository}.kt
    vision/{OpenCvRuntime,ArucoEngine,MarkerObservation,CameraCalibration,MarkerPoseEstimator,VisionRepository}.kt
    data/{TelemetryRepository,SettingsRepository,FlightLogRepository}.kt
    diagnostics/{LinkCounters,FrameCounters,ClockSource}.kt
  app/src/test/java/...                    # pure Kotlin/JVM tests
  app/src/androidTest/java/...             # Compose/USB/Android integration
  app/src/main/assets/aircraft_4oo.json
```

用單一 Gradle `:app` 模組起步，package 分層即可；不要一開始拆十幾個 gradle modules。選定的 Kotlin/Compose/AGP/Android SDK/OpenCV/MAVLink 版本要在 version catalog **固定並能成功 `assembleDebug`**，不要虛構尚不存在的 Maven artifact。若 Maven 無所需 `ArucoDetector`，以可重現的 SDK AAR 或 NDK build 安裝，而不是提供 `TODO dependency`。

### 11.2 AndroidManifest 與權限

- `INTERNET`, `ACCESS_NETWORK_STATE`, `ACCESS_WIFI_STATE`，依實際 SDK/OS 需要的 Wi-Fi 權限；`android.hardware.usb.host` feature（允許無 USB 的 Wi-Fi 機種安裝時需合理 `required=false`）。
- USB Host attach filter/permission request；**不能**未授權直接存取 USB device。
- 若使用長時間連線服務，依目標 API 將 `FlightLinkService` 配置為適合的 foreground service 類型（如 connectedDevice）與對應 OS 權限、通知、生命週期；Android 版本限制需以選定 SDK 的官方規則測試。
- Wi-Fi UDP SoftAP 網路選擇使用 ConnectivityManager；必要時 requestNetwork + bind individual socket，不能隨意把整個 process bind to Wi-Fi 然後使地圖無法載入。
- 錄影不是本版必要，若沒有本機相機或錄音功能，不要為了 OV3660 遠端影像請求 Android `CAMERA`/`RECORD_AUDIO` 權限。

### 11.3 App 頂層依賴方向

```
ui -> domain -> protocol types -> transport interface
service -> domain + protocol + transport
vision -> video.frame API + VisionRepository
video -> transport(video only) -> video decoder
telemetry -> mavlink stream parser -> TelemetryRepository
```

- Domain pure Kotlin，**不得**直接 import `android.view.*`、Socket 或 Compose types；UI 把 `PointerInputChange` 轉成 domain 的標準化 `JoystickInput`。
- 依賴反轉：`ControlScheduler` 注入 `Clock`, `Transport`, `MavlinkCodec`, `TfFrameCodec`, `ControlRepository`，可使用 fake clock／fake transport 單元測試。
- `FlightViewModel` 只能 dispatch intent、combine Repository StateFlows；不在 Compose recomposition 中作網路 side effects。
- `VisionRepository` 可供 UI overlay 訂閱，**不可**被 FlightStateMachine 直接當成自動飛行感測器。

### 11.4 核心型別（具體例子）

```kotlin
enum class TfType(val id: Int) {
    RC_DATA(0x01), MODE_EVENT(0x02), ACTION_EVENT(0x03),
    EMERGENCY_STOP(0x04), TELEMETRY_RAW(0x10), VIDEO_FRAME_CHUNK(0x20)
}
data class TfFrame(
    val version: UByte = 3u,
    val type: TfType,
    val flags: UByte = 0u,
    val senderId: UByte,
    val payload: ByteArray,
    val sequence: UInt,
    val sessionId: UInt,
    val senderMonoMs: UInt
)
data class RcCalibration(val min: Int, val trim: Int, val max: Int, val dz: Int)
data class AircraftProfile(
    val id: String,
    val rc1: RcCalibration, val rc2: RcCalibration,
    val rc3: RcCalibration, val rc4: RcCalibration,
    val throttleCenterUs: Int,
    val targetSystem: Int, val gcsSystem: Int,
    val preferredUartBaud: Int
)
interface TfTransport {
    val state: StateFlow<TransportState>
    suspend fun open(): Result<Unit>
    suspend fun sendControlFrame(bytes: ByteArray): Result<Unit>
    fun incomingFrames(): Flow<ByteArray>
    suspend fun close()
}
```

`ByteArray` 的底層內容如會在後續 coroutine 修改，應複製成 immutable snapshot，避免 Data Race；`Flow` 結束後不能意外重啟已失效的 session。

### 11.5 FlightLinkService 與 ControlScheduler

- `FlightLinkService` 掌管 socket／USB、FC telemetry parser、session、發送與接收任務；`Activity` 只連線/訂閱，不持有 socket。
- ControlScheduler 初始 `50Hz`，使用 `SystemClock.elapsedRealtimeNanos()` 或可測 `Clock` 做 fixed-deadline ticking，記錄 `scheduler_lateness_ms`、實際 sender rate；不依賴 UI FPS、`delay(20)` 無條件相加造成漂移。
- 每 tick 以單一原子 `ControlSnapshot` + 最新 `FlightObservation` 產生 RC 值；生成 MAVLink 完整 frame；用 TFLink `RC_DATA` 封裝；若前一普通 RC 尚未實際投遞到 transport，採**替換舊 RC**而非無界排隊。
- `ActionDispatcher` 同時接受 ARM/LAND/MODE/Emergency event；Mode 事件在 5 個控制週期送出、**每次附最新 RC**，不禁止一般控制繼續；Emergency 可插隊，但不要求透過 UI thread 等待網路。
- Transport callback 只能回報資料已交給 OS/橋接層；`send()` 成功不等於飛控已執行。App UI 需實際 HEARTBEAT/ACK 才顯示成功。
- 背景失去前台操作焦點時，touch state 失效，飛行中不得直接輸出 minimum throttle；透過 `LinkHealthMonitor`/必要 failsafe policy 控制，不讓 flight screen 消失時 RC 還保留上次強度。

### 11.6 UI 指標/常見陷阱

- Compose `pointerInput` 管兩個 joystick id；多指按鍵（停機四連點）不能被左搖桿 pointer owner 混淆。
- 使用 DrawScope 畫桿頭與百分比，Touch event 直接換成 normalized `[-1,1]`；有效半徑由實際 layout size 計算，不將不同手機 px 固定成 R。
- CenterLatch 使**底部握柄切為中央回彈**；要有明確 UI 狀態 `MINIMUM`/`CENTERED`，並在 DISARM 後重置；不能把 App 開始時握柄畫在中央但 RC 實際送 1105 且不顯示說明。
- 地圖 map tile 將提供 fallback `GridMapFallback`，不必等地圖 SDK 整合才開始做控制測試。
- 影像 UI 使用固定 `VideoAnalysisContainer`，OpenCV loading/error 不影響 VideoSurface 或 ControlScheduler。

---

## 12. Android USB-C ESP-NOW 地面橋接器

### 12.1 實體與通訊角色

地面使用另一片 ESP32-S3 或相容支援原生 USB Device 的 ESP32-S3 板；**不是** Android 手機原生 ESP-NOW。地面韌體接收 Android USB CDC 二進位 frame，轉 ESP-NOW unicast；收到空中控制回傳則寫回 USB。Bridge **不**產生 MAVLink、PWM、GPS、ArUco。空中 XIAO 可以同時提供 Wi-Fi AP/ESP-NOW（共享 RF channel），但在實測前不能宣稱兩者獨立雙通道備援。

### 12.2 USB 子系統建議

- **ESP32-S3 單一實體 USB PHY 硬體限制（必讀）**：ESP32-S3 晶片內部雖有 `USB-OTG (TinyUSB)` 與 `USB-Serial-JTAG` 兩個控制器，但**僅有一組共用實體 USB PHY（`GPIO19 D-` / `GPIO20 D+`）**。地面橋一旦啟用 `TinyUSB CDC-ACM` 作為 Android USB Device，內建 `USB Serial/JTAG` 即被硬體切斷；因此地面橋 `sdkconfig.defaults` 必須設定 `CONFIG_ESP_CONSOLE_UART_DEFAULT=y`（將除錯 log 導向硬體 `UART0`）或 `CONFIG_ESP_CONSOLE_NONE=y`，**嚴禁同時啟用 `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG`**，否則會導致 USB 無法列舉或把 console 文字混入 TFLink 二進位流。
- Android 實作 USB Host device enumeration、VID/PID 掃描（不把裝置類別寫死成單一 VID/PID）、runtime 權限、endpoint interface/baud 或 CDC control request、拔插恢復。
- Binary framing：兩個 LE 長度位元組 + 完整 TFLink frame；Bridge 不隨意改 `sender_id`、`seq`、`action_id`、CRC（若改變 header 必須合法重新算，但本版不需要）。
- Air/ground 一致指定 ESP-NOW peer MAC/channel/security key；初始化前確認 Wi-Fi channel 與 XIAO SoftAP 共同運作條件，且地面與空中端啟動 Wi-Fi 後**必須呼叫 `esp_wifi_set_ps(WIFI_PS_NONE)` 關閉省電休眠**；`esp_now_send()` callback 成功**不等於** MAVLink/FC 已執行。

### 12.3 Ground 檔案規劃

```
firmware/ground_usb_espnow/
  CMakeLists.txt
  sdkconfig.defaults
  main/{app_main.c,board_config.h}
  components/usb_bridge/{usb_cdc_device.c,usb_frame_codec.c}
  components/espnow_link/{espnow_peer.c,espnow_bridge.c}
  components/tflink/{frame_validator.c,crc_x25.c}
  components/diag/{bridge_counters.c}
```

轉送路徑：USB RX callback → bounded worker queue → validate TFLink → ESP-NOW send；ESP-NOW RX callback → bounded worker queue → USB CDC framed TX。隊列滿時普通 RC 只保留最新；其他事件獨立轉送不靜默消失，並記錄 drops。

---

## 13. 空中 XIAO ESP32-S3 Sense ESP-IDF 韌體細節

### 13.1 目錄

```
firmware/air_xiao_s3/
  CMakeLists.txt
  sdkconfig.defaults
  main/{app_main.c,board_pins.h,device_config.h}
  components/tflink/{tf_frame.c,tf_frame.h,crc_x25.c,sequence_guard.c,session_guard.c}
  components/routing/{control_slot.c,event_queue.c,uart_tx_worker.c,uart_rx_worker.c}
  components/wireless/{wifi_ap.c,udp_server.c,espnow_peer.c,link_manager.c}
  components/camera/{ov3660_init.c,jpeg_capture.c,video_udp_sender.c}
  components/safety/{link_stale_guard.c,emergency_latch.c}
  components/diagnostics/{counters.c,usb_console.c}
  test/host/{crc_test.c,frame_test.c,seq_test.c,queue_test.c}
```

### 13.2 `app_main` 初始化順序

1. NVS/必要 persistent config init；載入已配置的 Wi-Fi credentials／ESP-NOW peer key（不要寫死示範密碼到 Git）。
2. USB console/ESP-IDF logging route init；可在不連飛控時先看 boot logs。
3. UART1(GPIO43 TX, GPIO44 RX, 57600 8N1) driver install；UART RX/TX rings 建立。
4. Wi-Fi stack init、AP 啟動，**立即呼叫 `esp_wifi_set_ps(WIFI_PS_NONE)` 強制停用 Modem Sleep**，取得 SoftAP IP（初值 `192.168.4.1`）。
5. ESP-NOW init（peer, shared channel/security）、control UDP socket bind `17301`，telemetry `17302`；通道授權/選擇初始為 DISCONNECTED。
6. 啟動 `uart_tx_worker`、`uart_rx_worker`、`link_guard` 與輕量無線接收 worker；不需要 MAVLink 高階 parser。
7. 檢測 PSRAM；使用 `esp32-camera` 初始化 OV3660，成功才啟動 camera capture/video send；失敗只停 camera，**不得停止 UART/Control**。
8. 記錄啟動狀態 `UART_READY`, `AP_READY`, `CAMERA_READY`，診斷回傳給 App（可自定獨立 Diagnostic type，但若改協定必須顯式版本化；V4 先以 debug console 調查）。

### 13.3 ESP-IDF UART

```c
uart_config_t cfg = {
  .baud_rate = 57600,
  .data_bits = UART_DATA_8_BITS,
  .parity = UART_PARITY_DISABLE,
  .stop_bits = UART_STOP_BITS_1,
  .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
  .source_clk = UART_SCLK_DEFAULT,
};
ESP_ERROR_CHECK(uart_param_config(UART_NUM_1, &cfg));
ESP_ERROR_CHECK(uart_set_pin(UART_NUM_1, 43, 44, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
ESP_ERROR_CHECK(uart_driver_install(UART_NUM_1, 4096, 2048, 0, NULL, 0));
```

`ESP_ERROR_CHECK()` 遇到失敗會 abort，可在原型使用，正式韌體要改為錯誤返回與明確 fail-safe 啟動狀態（不能在 UART 初始化失敗後仍接受控制宣告成功）。UART TX 交由一個專用任務，UART RX 不與 TX 爭同一 user-level queue。

### 13.4 Task / priority（僅相對順序，數字依 ESP-IDF 實際調整）

| Task | 職責 | 佇列 | 優先 |
|---|---|---|---|
| WirelessRx | 收 UDP/ESP-NOW（短回呼轉 bounded worker） | 固定長度 | 高 |
| UartTxWorker | Emergency/Action/latest RC 原子完整寫入 | 1 RC + 8 Action + 1 Emergency | 高 |
| UartRxWorker | 原始 FC bytes → telemetry fragments | bounded ring | 中高 |
| LinkHealth | 記錄本機接收時間、超時、session 等 | 無 | 中高 |
| CameraCapture | OV3660 JPEG 擷取 | 1 ready image | 低 |
| VideoUdpTx | 分段傳送、節流、丟舊幀 | 1 frame + bounded chunks | 低 |

不在無線 callback 內呼叫 `uart_wait_tx_done`；不允許 PSRAM large allocation 在控制 RX callback；依 Espressif Wi-Fi task 限制安排佇列與 core affinity 後以實測調優。

### 13.5 Wi-Fi + ESP-NOW

- XIAO 一個 2.4GHz Wi-Fi RF，SoftAP 和 ESP-NOW 共享 channel，兩者同時傳輸需互相節流，並非兩組獨立備援 RF。
- **強制關閉射頻休眠**：ESP32-S3 在 SoftAP / ESP-NOW 共存時，若保留預設 `WIFI_PS_MIN_MODEM`，會在 Beacon 週期間休眠造成 50～120ms 延遲抖動並誤觸 `link_stale_ms=300`；空中端與地面橋皆須設定 `esp_wifi_set_ps(WIFI_PS_NONE)`。
- 若影像 UDP 高流量導致 RC 接收 delay 或 UART TX queue age 超出測試基線：**優先丟影像**，不得以「camera priority低」但實際 UDP driver 仍塞滿 send queue。
- Wi-Fi AP 使用密碼與實際授權策略；ESP-NOW 配對與 LMK 加密，禁止將示範鍵寫入公開 repo；對來自未知 source 的 ARM/Emergency 不得放行。
- ESP-NOW datagram v1.0 compatibility 為 250 bytes；確認 ESP-IDF 實際底層收發版本，不能假設任何大小都能經地面橋直接轉到空中。

### 13.6 Error recovery

| 錯誤 | Air 動作 | App 顯示 |
|---|---|---|
| 錯 magic/version/CRC | 丟棄、計數 | packet parse error counter |
| session/source 不合法 | 拒收命令，不改控制狀態 | unauthorized/not connected |
| seq stale/replay | 丟棄 RC；不執行舊 action | dropped stale packet |
| UART 無法寫入 | 不宣稱送達；保持 error 狀態，停止接受新的危險 action；無界積壓禁止 | FC communication fault |
| UART RX 破損 | 原始 bytes 透傳 + 計數，App parser resync | telemetry stale |
| OV3660 init failed | 停攝影，控制繼續 | camera error |
| UDP image send fail | 丟幀，控制繼續 | video disconnected |
| Link timeout | 不重播最新非零 RC，依經測試策略釋放／停止覆寫 | link lost / FC status uncertain |
| watchdog/reset | 清 RC/事件、重新授權 session，不在重啟後重播 NVS 存的最後操作 | disconnected + explicit reconnect |

---

## 14. OV3660 JPEG UDP 分段協定與 App 重組

### 14.1 Camera driver

- Espressif `esp32-camera`，Sensor OV3660；DVP GPIO 見 §2.2。檢測 PSRAM，使用 `PIXFORMAT_JPEG`、`FRAMESIZE_QVGA` 起測、再 VGA（640x480），品質建議 14 起測、frame buffer count 1 起測、抓取模式保守，不承諾固定 FPS。
- 影像失敗/重試限定在 camera tasks，不重啟整個 RF 控制鏈路； `esp_camera_fb_get()` 與 `esp_camera_fb_return()` 必須成對，每條錯誤路徑返回資源，沒有 frame 時不 crash。
- Camera capture 與 Wi-Fi send 競爭 PSRAM/CPU：限制 pending JPEG frame 一個；上一張送不完、已到新幀，丟棄舊幀（在狀態安全的 buffer ownership 交換完成後），不無限累積。

### 14.2 Video UDP 協定

傳輸 `TFLink type 0x20`，以獨立 port `17303` 給 Android；初始保守 `MAX_UDP_DATAGRAM=1200` **含 TFLink header+CRC**。Video payload header 固定 16B：

| offset (inside video payload) | Field | size | 說明 |
|---|---|---:|---|
| 0 | frame_id | u32 LE | 每完成/產生新 JPEG frame 單調增加 |
| 4 | chunk_index | u16 LE | 0-based |
| 6 | chunk_count | u16 LE | 總片數，至少 1 |
| 8 | jpeg_total_length | u32 LE | JPEG 完整位元組數 |
| 12 | capture_mono_ms | u32 LE | S3 捕獲時間，診斷用 |
| 16 | jpeg_chunk_bytes | variable | 本片 JPEG 切片 |

以 1200 的總長限制，Video JPEG slice 上限 `1200 - 22(TFLink外框) - 16(Video內頭) = 1162 bytes`。所有片同一 `frame_id`, `chunk_count`, `jpeg_total_length`；必須驗證每片滿足 index<count 和 length 有限；同樣需要全外框 CRC。

### 14.3 Reassembler 確定規則

- 同時最多追蹤 2 個 frame IDs；最大單張 JPEG bytes/片數由 App 設定明確上限（保守起測 512KiB/1024片，實際按 OV3660 VGA JPEG 量測調整）；防惡意 `jpeg_total_length` 配置大量 RAM。
- 片段可亂序、重複；相同 `(frame_id, chunk_index)` 只保留一次；接收第一片後開始 local monotonic timeout（初始 200ms 或按 FPS 量測調整），過期整張丟棄，**不**逐片 ACK、不向飛機要求舊幀重傳。
- 重組完需恰好 `jpeg_total_length`，檢查 JPEG SOI/EOI 格式基本有效，再交解碼器；壞 JPEG 被丟棄與計數。
- 網路掉幀可造成畫面跳幀，但必須**不能阻塞**搖桿及 MAVLink 傳輸。
- 影像與遙測各自有不同 data repository，`video fps` 與 `aruco fps` 不混成控制封包率。

### 14.4 回傳頻寬策略

- 首版 Wi-Fi video only；ESP-NOW control 模式若沒有同時 Wi-Fi 影像路由，容器顯示「影像未連線」而控制繼續。
- Video frame FPS 應採 rate limit 與發送 budget（初始可 5–10fps 實測），若 control RX lag、UART queue age 或 Wi-Fi 擁塞達警戒則 drop new camera frame / suspend video sender；停止 camera 不影響 MAVLink/RC。
- 不使用 WebSocket；無影像逐包 ACK。若未來採 H.264/RTSP，不在 V4.0 偷改成其他協定。

---

## 15. Android OpenCV + ArUco 影像容器與 2D/3D 辨識

### 15.1 唯一 UI 容器

`VideoAnalysisContainer` 置中段中欄 55%。內三層：VideoSurface（原始 JPEG 解碼影像）、ArucoOverlay（Marker 四角/ID/中心，與影像裁切正確對齊）、VisionStatusBar（video FPS、ArUco FPS、最近ID、處理延遲與 stale）。OpenCV 初始化失敗仍可看原始影像。

### 15.2 Java/Kotlin API

- Android 載入包含 `org.opencv.objdetect.ArucoDetector` 的 OpenCV Android 版本；初始化回報成功/失敗，不在每幀反覆載入 library。
- 提供影像輸入抽象 `VideoFrameProvider`, `JpegDecoder`, `VisionProcessor`；Vision task 使用 `Dispatchers.Default` 或限定數目專用 worker，不和 ControlScheduler 共用 blocking mutex。
- `detectMarkers(Mat input, corners, ids, rejectedCandidates)`，視 OpenCV 實際 Java API 簽章與版本調整，**以可編譯產物為準**；字典第一階段可測 `DICT_4X4_50`，正式必須與印製 Marker 一致。
- `MarkerObservation(id, corner0..3, center, frameId, imageWidth, imageHeight, captureAgeMs, valid)`；畫面 `center=(四角平均)`，2D 結果不要標示成公尺。
- 沒有有效 marker 立即輸出 `empty detections`、清除舊 overlay；不得把上幀 marker ID 當仍可見。受資源限制每次取**最新影格**，不排隊追逐舊的 Marker。

### 15.3 overlay 像素坐標轉換

應依 decoder 圖片的 `imageWidth/Height` 以及 Compose 容器 `viewWidth/Height` 計算變換：

- Fit：`scale=min(viewW/imgW,viewH/imgH)`, `offsetX=(viewW-imgW*scale)/2`, `offsetY=...`。
- Crop：`scale=max(...)`，裁切 offset 可能為負；使用相同 scale 與 offset 套每個 corner。
- 若有旋轉/鏡像，**先**明確套 `rotation/mirror` 矩陣，再套 fit/crop；否則框線位置會錯。
- 多 Marker 時各以自己的 id、corners 分別畫，無 marker 或 stale 移除。

### 15.4 相機內參與 3D

- `CameraCalibration(cameraMatrix3x3,distCoeffs,imageWidth,imageHeight,profileId)`，對 **實際 OV3660 + 鏡頭 + 解析度/裁切模式** 分別標定；沒有內參不輸出真實 3D 距離。
- `MarkerPoseEstimator` 需 `markerSizeMeters`、已知 Marker 四個 object points、cameraMatrix/distCoeffs，再用 `solvePnP` 等求 rvec/tvec；結果加入 reprojection error 和 freshness flags。
- 必須區分相機坐標、marker 坐標、機體坐標、導航坐標；未量測攝影機相對機體安裝姿態，不可把 camera tvec 直接當航點或飛控方向指令。
- **V4.0 不讓 ArUco 直接產生 ARM、LAND、RC、AUTO 任務**；定位控制是未來版本獨立立項。

### 15.5 Vision 測試素材與可靠性

- 建立實際列印/影像合成測試 Marker，包含正視、旋轉、透視、部分遮擋、模糊、不同光照。
- 驗證 Marker ID、角點、縮放後 Overlay、stale marker 清除、OpenCV 初始化失敗容錯。
- Vision 長時間負載測試需要量測 Android 控制 scheduler drift 及 MAVLink 送出時間，不只看 FPS。

---
## 16. 控制權、加密與防重播（不增加每包交握）

### 16.1 為何需要最低安全措施

CRC-X25 只能檢查傳輸損壞；`sender_id=1`、`session_id` 都可被未授權來源偽造。尤其 TFLink 可送 ARM/force DISARM，不得只靠 CRC 和四連點 UI 當作無線設備的驗證方式。**四連點只防止合法操作者誤按，不能抵禦惡意注入**。

### 16.2 本版最低限制

1. XIAO SoftAP 使用非示範密碼、符合可用硬體/韌體支援的 Wi-Fi 安全設定，配對憑證不可寫入公開 Git。App 對飛控 UDP `Network` 明確綁定。
2. ESP-NOW unicast peer 配對與支援的加密 LMK/PMK（依 ESP-IDF 實際可用版本），拒絕未知 MAC；注意 broadcast 不是加密控制通道。
3. 地面 USB CDC 裝置由 Android 使用者授權並驗證裝置型態/識別；不能收到任意 USB 字節就直接導向飛控。
4. App 每次開始控制需建立新的 session，Air 只接受目前已授權 session；切換控制 transport 時先解除舊路控制資格。
5. 每個 type 獨立 seq，拒絕重放／重複／舊 session；ACTION/Emergency 再使用 action_id 去重。Air 啟動後不承認 NVS 恢復的「前次 ARM」。
6. 不在正常 RC 流加入應用層 ACK 或往返 handshake。初始化的人工配對/解鎖與**每個控制封包都需等待 ACK**是不同概念，後者仍禁止。

### 16.3 超出本版的安全擴充

若未來需要跨不可信 Wi-Fi/公共網路，應設計端到端訊息驗證 (例如成熟 AEAD/HMAC 協定與金鑰輪替、MAVLink2 signing)，而不是自行把 CRC 稱為「加密」。首版限使用**已配對、受保護的近距離鏈路**並完成控制來源拒絕測試；沒有達成最低限制不可參與實機飛行驗收。

---

## 17. 失聯、模式、電池與實機安全閘門

### 17.1 分開的故障種類

| 故障 | App | Air XIAO | FC 假設 |
|---|---|---|---|
| 使用者手指鬆開 | 依目前 FlightPhase 回中（1580/1105/三軸 trim） | 正常轉送 | 正常控制 |
| Android Activity 失焦 | 標記 pilot input invalid，禁止沿用非零觸控 | 接收到新 RC 才更新槽 | 必須有已驗證策略 |
| 控制 transport 斷線 | 標記 link lost，不排隊重放 | 本機 300ms 起測過時即不再重播最後 RC | RC_OVERRIDE_TIME=3 秒；是否進 failsafe **未驗證** |
| telemetry RX 消失但 App UDP 還在 | 明確區分 FC stale vs network | 原始 UART bytes 檢查 | 不得繼續顯示上次 ARM/mode 為最新 |
| App crash/reboot | 失去控制權 | 清 slot/timeout，不能自行造 GCS HEARTBEAT | 實飛前須有可驗證備援/失聯動作 |
| S3 reboot | App 顯示 disconnected | 不回放舊操作，重配 session | 必須驗證 FC 最終動作 |
| GPS/EKF 異常 | 高優先警告，限制假設的 Loiter 維持 | 不介入導航運算 | FC 依實際 failsafe |
| 電池告警 | 顯示實際 BATT_STATUS | 不算電池 | 現有 BATT_FS_*=0，需另行審查 |

### 17.2 現有飛控不代表已安全

`FS_GCS_ENABLE=0`、`ARMING_CHECK=0`、`BATT_FS_LOW_ACT=0`、`BATT_FS_CRT_ACT=0`；因此禁止 Codex 在 UI 寫「自動返航保護已啟用」。即使 `FS_THR_ENABLE=1` 或 `RC_OVERRIDE_TIME=3`，也無法單獨保證只有 MAVLink RC 覆寫的通訊失效一定觸發所期望的 mode。須在 SITL 記錄 RC/GCS failsafe 觸發條件與 ACTION，並在拆槳實機測試驗證。

### 17.3 正常失聯策略（僅工程框架）

- App 能正常關閉控制時，可發送 MAVLink 規範的 CH1～CH4 release（0）並監控回報；**這是有控制鏈路的正常收尾，不是通信消失時必能做到的策略**。
- App 猝死或控制鏈無訊號時 Air 必須停止重播 last RC；若不在 Air 解 MAVLink，就不要臨時在 S3 自行生成「中立/最低油門」MAVLink。FC 可依 `RC_OVERRIDE_TIME` 逾時，但**接下來究竟會做什麼**需獨立 SITL/實機測試。
- 在飛行中若按 HOME/切 App/黑屏，絕對不能自動把正在飛行的 CH3 當成「UI release => 1105」；回到控制權時先取得新 telemetry/flight phase。
- emergency force disarm 不是失聯 fallback，不得在 link stale 時自動觸發四連點停機等效指令。

### 17.4 進入實機帶槳飛行前的硬閘門 GATE

1. 核對具體 ArduPilot Copter firmware version、SERIAL2 實體 TELEM 接頭、供電電平、XIAO camera sensor PID。
2. 在 SITL 以 `4oo` 校準配置驗證：ARM 最低油門、CenterLatch、+level deadzone、LAND（CH3 release behavior）、Mode5x、無線斷包/停止心跳/RC override timeout。
3. 拆槳台架確認 CH1..CH4 真實 RC Input、GPIO UART TX/RX、ARM/force DISARM 收發、RC7 不被 override。
4. 明確規畫並獨立測試失聯、GPS/Loiter 不可用、電池異常的飛控 failsafe 與備援遙控接管方式；任何必要參數修訂須明確經操作者批准，V4 Codex **不得自動將 4oo.param 寫回飛控**。
5. 同時開啟相機+ArUco 進行連續壓力測試，確認不造成控制受阻；離線驗證無安全閘門的功能不等於已獲實飛批准。

---

## 18. 開發環境、build 指令與可重現性

### 18.1 SDK / 版本固定策略

- Android Studio/Android Gradle Plugin/Kotlin/Compose BOM/OpenCV/MAVLink 依當期可用穩定版本選擇；確定可編譯後全部 pin 在版本檔案。不得捏造 artifact coordinate。
- ESP-IDF 使用經 Seeed XIAO Sense、esp32-camera、ESP-NOW 共同測試的版本，`idf.py --version`/`sdkconfig.defaults`/IDF component lock 寫進 repo；不同地面與空中韌體若是不同 IDF 版本需在 README 解釋。
- Python host 測試統一 `python3 -m pytest` 或 stdlib unittest（Windows 環境相容 `py -3`），且所有 Python 檔案 I/O 強制指定 `encoding="utf-8"`（防止 Windows `cp950` 預設編碼異常），測試環境版本化且 CI 可重跑。
- MAVLink generated sources 指向已鎖定 common.xml / dialect revision；正常 App/S3 不可各用不同 custom MAVLink 定義但又都標示 2.0。

### 18.2 建議開發命令（由 Codex 於實際 repo 確認）

```bash
# Android
cd android
./gradlew testDebugUnitTest
./gradlew lintDebug
./gradlew assembleDebug

# ESP-IDF air (需先 source 正確 IDF export.sh)
cd firmware/air_xiao_s3
idf.py set-target esp32s3
idf.py build

# ESP-IDF ground
cd firmware/ground_usb_espnow
idf.py set-target esp32s3
idf.py build

# Shared host fixtures (Linux/macOS 用 python3；Windows PowerShell 可用 py -3)
cd shared
python3 -m unittest discover -s tests -p "*validate*.py" -v
```

實際 Gradle task 名稱、camera component 引用、USB Native toolchain 依建立的專案核對，不得在 CI 任務不存在時回報「測試成功」。對硬體無法在雲端執行的項目須以 `HardwarePending` 明確標註。

---

## 19. 自動測試矩陣（Codex 必須把編號寫入測試名稱）

### 19.1 純數學與狀態

| ID | 輸入/情境 | 預期 |
|---|---|---|
| `Q01` | 距離 0,0.049,0.05,0.179,0.18,0.30,0.42,0.54,0.70,0.85,1.0 | 各級距邊界正確 |
| `Q02` | 連續跨 1→20→70，再內收 | 無時間延遲，遲滯只空間 |
| `Q03` | 左 Yaw 已鎖 + touch 往上偏移 | CH3 不跟著變 |
| `Q04` | 右搖桿 45°、40% | Roll/Pitch 各約 28.284% 總量 40% |
| `Q05` | 雙指一個左一個右 | pointerId 隔離 |
| `P01` | 4oo Roll/Pitch/Yaw trims | 1511/1505/1515 |
| `P02` | 全 15 油門級距 | 精確 matches fixtures |
| `P03` | -70/0/+70 輸入 | 1105/1580/1822 |
| `F01` | DISARMED → ARMING → armed | CH3 在整個流程保持 1105 |
| `F02` | ARM 之前已按住油門，之後 armed | 不能直接跳到 CenterLatch |
| `F03` | ARMED_LOW 由底部到 -20 然後 release | 回 1105 |
| `F04` | ARMED_LOW 由底部到中央然後 release | **1580**，即使 landed |
| `F05` | CENTER_LATCHED 再上推 +20 | CH3=1649 |
| `F06` | disarmed confirmed | 清 latch，回 1105 |
| `F07` | 飛行中 Activity pause | 不自動輸出 CH3=1105，進安全策略 |
| `F08` | 模式不是 AltHold/Loiter | 不得執行定高起飛假設 |
| `F09` | LANDING 中微調 Roll/Pitch/Yaw，或按回 AltHold/Loiter 獲 FC 確認復飛 | Roll/Pitch/Yaw 正常輸出；復飛後直接回 CENTER_LATCHED/FLYING (CH3=1580)，不需重掃底部 |

### 19.2 四連點、模式與通訊

| ID | 情境 | 預期 |
|---|---|---|
| `A01` | 停機 1/2/3 taps | **0** EMERGENCY_STOP packets |
| `A02` | 第 4 次有效 tap | 唯一 emergency action_id，優先發送 |
| `A03` | tap 超時 | counter reset，0 emergency |
| `A04` | emergency 後舊 ARM 在 UDP late arrival | Air 拒絕，不轉 UART |
| `A05` | emergency 發送後 FC armed 回報仍 true | UI 顯示指令已送/待確認，非停機成功 |
| `M01` | mode request | 連續 5 次模式封包、各自附最新 RC |
| `M02` | mode action_id 相同、RC 每次不同 | Air MODE 可去重但 RC 每包更新 |
| `M03` | UART worker 同時有 Emergency、Mode、RC | 完整 MAVLink frame 不被交錯 |
| `T01` | 控制 UDP packet loss 30%（模擬） | 最新 RC 仍前進，不重送老 RC |
| `T02` | seq out-of-order and duplicate | 舊 seq 丟棄，uint32 wrap 正確 |
| `T03` | wrong session/CRC/version | 0 UART bytes 發出 |
| `T04` | USB read split 1+1+partial / merged multiple frames | 正確重組幀、無跨幀汙染 |
| `T05` | Android 與 ESP-NOW 同送不同控制 session | 僅授權 session 有效 |
| `T06` | 失去控制 300ms（測試值） | S3 不重發先前非零 RC；不自動 force DISARM |
| `T07` | TELEMETRY_RAW 亂切 frame | App MAVLink streaming parser 能恢復完整訊息 |

### 19.3 OV3660 / OpenCV

| ID | 情境 | 預期 |
|---|---|---|
| `V01` | Camera PSRAM unavailable/OV3660 init fail | 控制仍正常，camera error |
| `V02` | JPEG 3 chunks out-of-order | App 正確組合原始 JPEG |
| `V03` | JPEG 缺 chunk／重複 chunk | 丟 incomplete、保留最新，沒有無界記憶體增長 |
| `V04` | FrameId wrap 或重啟 | 不混合兩個 session 的 JPEG chunks |
| `V05` | 影像壓力 10fps→更高（模擬） | ControlScheduler 不阻塞，影像可降級 |
| `V06` | Marker 正視與旋轉 | 正確 ID/四角/中心 |
| `V07` | Marker 消失 | 清 overlay/stale，不把舊結果當有效 |
| `V08` | 影片 fit/crop/旋轉 | Overlay 坐標與 marker 一致 |
| `V09` | 未提供 CameraCalibration/markerSize | 不顯示精確公尺值 |
| `V10` | ArUco 發生 Exception | 視訊與 RC 可繼續，vision error visible |

### 19.4 實機閘門測試

| ID | 設備 | 通過證據 |
|---|---|---|
| `H01` | 拆槳 XIAO+FC | UART1 TX43 RX44 方向、baud、未混入 console bytes |
| `H02` | 拆槳 FC RC Input | CH1/2/3/4 真實值、CH5/7 未覆寫 |
| `H03` | SITL | ARM low; user center latch; AltHold/Loiter deadzone |
| `H04` | SITL | LAND + CH3 release 的實際反應 |
| `H05` | SITL + broken links | FC 最終 failsafe、RC_OVERRIDE_TIME、GCS heartbeat 行為 |
| `H06` | XIAO OV3660 | camera PID/JPEG/PSRAM/長時間穩定 |
| `H07` | Full load | UART stats、無線 drops、control sched jitter、video fps |
| `H08` | 拆槳 | 緊急停止四連點只在第4次送 MAVLink force disarm |

所有 `H*` **沒有證據就仍是 Pending**，不能由 Codex 生成綠勾代替硬體驗證。

---

## 20. 階段里程碑、依賴關係與交付規則

| 階段 | 交付 PR | 前置依賴 | 驗收門檻 | Codex 不得做 |
|---|---|---|---|---|
| `P00` | Repo、README、shared contracts、4oo profile、golden vectors | 此書 | Host fixtures pass | 假造飛控測試 |
| `P01` | Kotlin pure domain：quantizer、兩搖桿、PWM、state machine | P00 | Q*,P*,F* | UI 直接發 UDP |
| `P02` | Compose 主畫面、mock telemetry、FakeVideo/FakeMap | P01 | UI instrumented + dual touch | 直接接真機飛行 |
| `P03` | MAVLink encode/parse、SITL adapter、ControlScheduler | P01+P00 | M*/部分 H03 | 將 COMMAND_ACK 當飛行狀態 |
| `P04` | Air XIAO UART1 + outer TFLink codec + single UART worker | P00 | Host C tests + H01 | 在 UART 中夾 log |
| `P05` | Wi-Fi UDP App↔XIAO↔SITL/FC telemetry/RC | P03+P04 | T*/M* | 丟掉最新 RC 只保留舊事件 |
| `P06` | USB CDC 地面 Bridge + ESP-NOW | P05 | T04/T05 + hardware tests | 把 ESP-NOW 當手機原生能力 |
| `P07` | OV3660 capture + UDP video fragmentation + Android video | P04+P05 | V01..V05 | 影像擠壓 RC |
| `P08` | OpenCV 2D ArUco Overlay、Calibration/PnP 預留 | P07 | V06..V10 | ArUco 自動發起 LAND/RC |
| `P09` | 安全、壓力、失聯、SITL/拆槳全測試與操作文件 | P06+P08 | H01..H08 | 未通過 GATE 即帶槳實飛 |

### 20.1 Codex 每個工作包必要回覆模板

```
[Completed] 實作檔案與主要 API
[Contract] 是否變動 on-wire/4oo/七級距/接腳（原則上 NO）
[Build] 執行的實際指令與 exit status
[Tests] 通過的編號 + 真實結果（未跑不得寫 pass）
[Hardware] 尚待在 XIAO/FC/SITL 驗證項目
[Risks] 安全/耗電/記憶體/未完成限制
[Next] 下一個允許開始的依賴階段
```

Codex 若發現文件與官方協定或跑出的測試互相矛盾，應先新增 `docs/DECISION_LOG.md` 候選修訂項、提出最小修正，而非直接修改已鎖定原稿行為。

---

## 21. 官方資料與對照來源

- Seeed XIAO ESP32-S3 Sense pinout（D6 GPIO43、D7 GPIO44）：https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/
- Seeed XIAO Sense camera board GPIO：https://wiki.seeedstudio.com/xiao_esp32s3_sense_camera/
- Espressif camera driver／OV3660／PSRAM：https://github.com/espressif/esp32-camera
- Espressif ESP-NOW API/Coexistence：https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/network/esp_now.html
- ArduPilot Copter AltHold/THR_DZ：https://ardupilot.org/copter/docs/altholdmode.html
- ArduPilot MAVLink RC input/override：https://ardupilot.org/dev/docs/mavlink-rcinput.html
- ArduPilot MAVLink ARM/DISARM（含 21196）：https://ardupilot.org/dev/docs/mavlink-arming-and-disarming.html
- MAVLink `RC_CHANNELS_OVERRIDE`：https://mavlink.io/en/messages/common.html#RC_CHANNELS_OVERRIDE
- ArduPilot GCS failsafe：https://ardupilot.org/copter/docs/gcs-failsafe.html
- Android USB Host：https://developer.android.com/develop/connectivity/usb/host
- Android architecture：https://developer.android.com/topic/architecture
- OpenCV ArucoDetector：https://docs.opencv.org/4.x/javadoc/org/opencv/objdetect/ArucoDetector.html

參照網站是實作 API 的查證來源，不能依文件引用推論硬體驗收已完成。

---

## 22. 完成定義（Definition of Done）與明確待辦

**軟體 DoD**：`P00..P08` 的程式碼、Build、單元/整合/模擬測試、標準輸出、失敗處理、README、固定介面全部存在且可重現。`P09` 包含的純軟體安全案例須有實際測試報告，硬體項必須附實際設備證據。

**尚未驗證／絕不得由 Codex 臆測**：飛控具體廠牌與 TELEM UART 接頭是否是 SERIAL2；OV3660 模組 sensor ID 和可運作 FPS；底部起飛到 CenterLatch 的飛行模式正確性；1580 在目標 Copter 版是否真的滿足定高死區；模式切換到 Stabilize 時的安全接管；`FS_GCS_ENABLE=0` 下失聯實際反應；備援接管；電池與 EKF failsafe；相機標定內參。

**後續非本版**：ArUco 自動降落、UWB 與 ISAC 定位、編隊/蜂群避障、自動最佳無線通道選擇。可以預留資料接口，但不要在 V4 同時開發未核定的新功能。

### 22.1 最終不可變的操作摘要

1. ARM 前 1105。
2. ARM 完成依然 1105，必須使用者**新手勢**由油門底部推至中央。
3. 到中央首次鎖定後放手為 **1580**；不要求先離地。
4. 推過定高模式上方 deadzone 才提出上升要求（不保證物理起飛）。
5. 七級距自動隨位移變化；左單軸，右雙軸。
6. LAND 正常降落；停機四連點才 force DISARM；ARM 正常解鎖。
7. 手機 MAVLink/OpenCV/ArUco；XIAO UART+UDP+ESP-NOW+OV3660 擷取，不做飛行運算。
8. D6 GPIO43 TX → FC RX、D7 GPIO44 RX ← FC TX；鏡頭 OV3660 相機引腳固定且不與 UART 衝突。
9. RC 不逐包 ACK、過時不重播、控制優先於遙測優先於影像。
10. 實機飛行安全及 Failsafe **尚未**核准，完成 SITL/拆槳/失聯接管驗證後才能進下一步。
