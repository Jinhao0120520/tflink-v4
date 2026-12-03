# SparkNavi Blue2 (`TELEM1`) ↔ XIAO ESP32-S3 無線數傳韌體 (`blue_s3_mp_telem`)

專為 **SparkNavi Blue2 (BLUE 飛控)** 與 **Seeed Studio XIAO ESP32-S3（無鏡頭純數傳版）** 設計的低延遲雙向 MAVLink 1/2 無線數傳橋接器，供電腦 **Mission Planner** 直接連線調參、讀取遙測、上傳航點與發送飛控指令。

## 1. 硬體接線（BLUE `TELEM1` ↔ XIAO ESP32-S3）

SparkNavi Blue2 的 **`TELEM1`（對應 ArduPilot `SERIAL1`，預設 `MAVLink2 @ 57600`）** 為標準 6-Pin JST-GH：

| BLUE `TELEM1` 腳位 | 訊號 | 連接至 XIAO ESP32-S3 | 說明 |
|---:|---|---|---|
| Pin 1 | `+5V` | `5V` | 由飛控供電給 S3（桌上同時插雙 USB 時可先只共地，或正常接 5V） |
| Pin 2 | `TELEM1 TX` (3.3V) | **`D7` (`GPIO44`, RX)** | 飛控傳送 → S3 接收 |
| Pin 3 | `TELEM1 RX` (3.3V) | **`D6` (`GPIO43`, TX)** | S3 傳送 → 飛控接收 |
| Pin 4 | `CTS` | 懸空不接 | 三線制 UART（若飛控 `BRD_SER1_RTSCTS` 卡住可設為 `0`） |
| Pin 5 | `RTS` | 懸空不接 | 三線制 UART |
| Pin 6 | `GND` | **`GND`** | **務必共地** |

> **防呆自動鎖定**：韌體預設以 `D6(TX=43) / D7(RX=44) @ 57600` 啟動；若未收到合法 MAVLink 封包，會被動輪詢 `57600 / 115200 / 921600` 及 `TX/RX 反接腳位`，一旦驗證通過 MAVLink CRC 立即鎖定（未鎖定前絕不向飛控送出雜訊）。

## 2. Mission Planner 連線方式

韌體同時啟用 `WIFI_PS_NONE`（關閉 Wi-Fi 省電休眠，消除 Beacon 延遲抖動），提供兩種連線路徑：

### 方式 A：透過區網 Wi-Fi（預設 SSID `L1002`）
1. 首次設定 `L1002` 密碼（寫入 S3 內部 NVS，不寫死於原始碼）：
   - **USB 指令設定**（S3 插在電腦 `COM36` 時）：
     ```powershell
     & "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" scripts/blue_s3_mp_tool.py --port COM36 --set-wifi L1002 "您的WiFi密碼"
     ```
   - **網頁設定**：手機或電腦連上 S3 熱點 `BLUE-S3-TELEM`（密碼 `blues38888`），瀏覽器開啟 `http://192.168.4.1` 輸入密碼儲存。
2. S3 連上 `L1002` 後會取得區網 IP（亦支援 `blue-s3.local`）：
   - **Mission Planner TCP（最推薦，下載千筆參數最快）**：右上角選 **`TCP`** → 點擊 **Connect** → Host 輸入 **`blue-s3.local`**（或 S3 的區網 IP）→ Port 輸入 **`5760`**。
   - **Mission Planner UDP（免填 IP）**：右上角選 **`UDP`** → 點擊 **Connect** → Port 輸入 **`14550`**（S3 會自動廣播探索並在收到首包後鎖定單播）。

### 方式 B：戶外無路由器直連 S3 熱點（SoftAP）
1. 電腦 Wi-Fi 連線至 **`BLUE-S3-TELEM`**（密碼：**`blues38888`**）。
2. Mission Planner：
   - 選 **`TCP`** → Host 輸入 **`192.168.4.1`** → Port **`5760`**；或
   - 選 **`UDP`** → Port **`14550`**。

## 3. 編譯與燒錄指令

```powershell
cd firmware\blue_s3_mp_telem
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -t upload --upload-port COM36
```
