# TFLink V4.0 — Codex 分階段可複製工作指令

> **交付方法**：先將 `TFLink_V4.0_Codex_Engineering_Book.md`、`aircraft_4oo.json`、`board_pins.h`、`tf_contract_vectors.json`、`Codex_Execution_Prompts.md` 放入 repo `docs/` / `shared/fixtures/` 對應路徑。**每次只對 Codex 發一個 P 階段工作指令，驗收後才進下一階段。** 請不要要求「一次完成整套飛控 App 和韌體」；避免沒有可編譯成果時回報完成。

## 共用 Codex 系統工作要求（每一階段都附）

```
你正在建置 TaiwanFly TFLink V4.0，請先完整讀取 docs/TFLink_V4.0_Codex_Engineering_Book.md、shared/fixtures/aircraft_4oo.json、shared/fixtures/tf_contract_vectors.json 及 docs/DECISION_LOG.md（如存在）。
嚴格遵守：原 UI 佈局、左右搖桿、七級距、ARM 1105、使用者推至中央後回彈 1580、LAND/四連點停機、XIAO GPIO、S3 僅通信和 camera、手機 MAVLink/OpenCV 的責任界線。不要偷改 RC_CHANNELS_OVERRIDE 語義。不要自動改 4oo.param 或啟用飛控真機 ARM。
先列出本階段實作清單與受影響的契約；只改此次任務範圍。建立真實可編譯程式和單元測試，不要用 TODO、fake successful transport 或 mock 替代要求中的真實實作。執行你能執行的 build/test 命令並回報原始結果；硬體/SITL 不可用則列 Pending，不宣稱通過。發現衝突，先提出最小修正和相關測試，不可私下更改需求。
回覆：[變更檔案] [API介面] [編譯結果] [測試ID及結果] [未驗證問題] [下一階段]
```

## P00：建立 repo 與共享協定

```
本次只實作 P00。建立根目錄、Android/air/ground placeholder 可用工程框架、docs、shared/fixtures、Python shared contract測試、GitHub CI初步框架。實作 TFLink v0x03 的跨語言 frame schema、CRC16/X25、整數 LE、payload bounds、type enums、golden fixture 比對。C/Kotlin 版本至少各有可測單元。複製 aircraft_4oo.json 和 board_pins.h 到正確路徑。不要做飛控控制、不要做相機。
完成準則：shared/fixtures golden frame 的編碼/解碼與 CRC 正確；invalid length/CRC/version/seq 應拒絕；CI 可執行 host tests。先實現必要 skeleton 可編譯，不要 empty function 假 pass。
```

## P01：純 Kotlin 操控邏輯（不連線）

```
本次只實作 P01。依 V4 規格用純 Kotlin 完成 JoystickQuantizer7、AxisLockController、DualAxisController、RcCalibration/RcMapper、ThrottleMapper、FlightStateMachine、CenterLatch、EmergencyStopController 的單元測試。ARM 前 1105，ARM 後 1105，僅新手勢由底部推至中央才能 latch，latch 後放手 1580，即使仍在地面。LANDING 狀態維持 CH3=1580 死區中立並保留 Roll/Pitch/Yaw 微調（LAND_REPOSITION=1），若空中切回 ALT_HOLD/LOITER 經 FC HEARTBEAT 確認則直接回 CENTER_LATCHED/FLYING(1580)。七階是離散，不做連續油門。完整實作單元測試 Q01-Q05、P01-P03、F01-F09、A01-A03。不要在 domain import Compose/Socket。不得要求真機測試。
```

## P02：Android Compose 主畫面

```
本次只實作 P02。做可安裝的 Android Kotlin/Jetpack Compose landscape UI，頂部 Mode/高度/Speed/Vbat/GPS/資料速度/延遲/設定，中段 20%文字訊息/55%影像佔位+OpenCV狀態/25%GPS地圖網格fallback，底部 左搖桿 LAND 停機 ARM 右搖桿。雙搖桿多點觸控獨立pointerId，左單軸右雙軸，七級距視覺/震動，油門中心鎖定後視覺回彈到中央。資料來自 FakeTelemetryRepository，必須清楚標示 DEMO，不宣稱真機。驗證 Compose UI test 與 assembleDebug。
```

## P03：Android MAVLink / SITL Adapter

```
本次只實作 P03。使用版本鎖定、可執行的 MAVLink 2 codec（正式 library/generated sources），嚴格遵循 MAVLink 2 Payload Zero-Trimming（發送截斷尾端 0x00、接收自動補 0x00），並與 tf_contract_vectors.json 的黃金向量完全一致。支援 RC_CHANNELS_OVERRIDE、ARM、DO_SET_MODE(param1=1.0f, param2=custom_mode)、LAND、COMMAND_ACK、HEARTBEAT、GLOBAL_POSITION_INT、GPS_RAW_INT、VFR_HUD、BATTERY_STATUS、EXTENDED_SYS_STATE、STATUSTEXT。飛控 SYSID=1，GCS=255。CH1..4實際PWM，CH5..8=65535 ignore；CH9..18 0 ignore。實作 mock TCP/UDP MAVLink SITL adapter（僅開發測試）與 FlightLinkService/ControlScheduler 50Hz 起測。Mode五包必附當前RC，不需逐包ACK。請在有 SITL 時跑 H03/H04 的模擬、不能跑就列 Pending。
```

## P04：XIAO ESP32-S3 Sense UART / TFLink

```
本次只實作 P04。以ESP-IDF target esp32s3，Seeed XIAO Sense D6 GPIO43 TX→FC RX；D7 GPIO44 RX←FC TX；USB serial/jtag console。UART1 57600 8N1（候選FC SERIAL2待接線驗證）。實作TFLink header+CRC+seq+session檢查，single latest RC slot，bounded independent action queue，emergency slot與UART TX單一worker；UART RX原始bytes回傳準備。不要做 MAVLink 欄位解析/PWM。撰寫主機可測 C tests / UART loopback；絕不能發調試文字到FC UART。
```

## P05：Wi-Fi UDP 端到端

```
本次只實作 P05。在Air XIAO設SoftAP+UDP control 17301 / telemetry 17302，啟動Wi-Fi後立即呼叫 esp_wifi_set_ps(WIFI_PS_NONE) 停用省電休眠；Android socket正確綁定空中WiFi Network（地圖允許手機行動網路），用共享TFLink v0x03與FC原始MAVLink。修正任何Mode事件去重造成RC不更新的問題，不能讓UART frame bytes interleave。加入傳輸與drop counters。完成 T01-T03、T06-T07、M01-M03。SITL或無槳UART loopback測試優先，不得真機帶槳。
```

## P06：ESP-NOW USB-C 地面橋

```
本次只實作 P06。ESP32-S3 Ground 原生USB CDC device（TinyUSB CDC-ACM；因ESP32-S3僅單一實體USB PHY GPIO19/20，地面橋sdkconfig必須將console設為UART0或關閉，嚴禁同時啟用USB_SERIAL_JTAG），手機 Android USB Host runtime授權，USB framing=2byte LE長度+完整TFLink frame，可能一次讀半包、多包。地面橋與空中端皆呼叫 esp_wifi_set_ps(WIFI_PS_NONE)，地面橋僅USB<->ESP-NOW加密配對轉送，不更改App MAVLink與TFLink header；Air ESP-NOW使用相容的SoftAP頻道。ESP-NOW單包<=250B，只傳control/telemetry，不傳JPEG。實現T04/T05、硬體USB拔插恢復測試，並明確控制權互斥（允許USB ESP-NOW控制時被動接收Wi-Fi UDP 17303影像）。
```

## P07：OV3660 JPEG video

```
本次只實作 P07。XIAO Sense原廠camera pin map；用esp32-camera (OV3660)，PSRAM, PIXFORMAT_JPEG, QVGA起測，FB=1起測；sensor PID檢查與init error容錯。UDP port17303傳VIDEO_FRAME_CHUNK，video payload header 16B、TFLink total<=1200B，1162B JPEG slice；Android assembler支援亂序、重複、超時丟幀和JPEG decode。影像和UART/RC worker徹底分離；影像擠壓控制時丟影像。完成V01..V05。
```

## P08：OpenCV / ArUco

```
本次只實作 P08。中央VideoAnalysisContainer顯示VideoSurface/ArucoOverlay/VisionStatusBar。Android載入確實包含org.opencv.objdetect.ArucoDetector的OpenCV版本，2D辨識ID/四角/中心；字典可設定，標記消失清除過期結果。Overlay需處理fit/crop/rotation/mirror像素轉換。提供CameraCalibration/solvePnP獨立接口，未提供真實marker size和camera matrix不可輸出精確三維位置。本版不可用ArUco結果直接發ARM/LAND/RC。完成V06..V10。
```

## P09：安全／壓力／文件驗收

```
本次只做P09整合與文件。測試控制50Hz與JPEG/OpenCV同負載的jitter、UART/ESP-NOW/UDP queue、telemetry有效性、失聯後S3不得重播最後非零RC、四連點唯一事件/第4下才發、FC確認才標停機成功、Mode5x/RC互不覆蓋。整理安全閘門：4oo的FS_GCS_ENABLE=0、ARMING_CHECK=0、battery failsafe action=0不允許在沒有另行審核驗證時聲稱能安全飛行。生成可重現build/test操作手冊、硬體Pending清單與所有測試ID報告；H01-H08未在實機/SITL執行就標Pending。
```

## 完成後的文件簽核條件

每階段應有獨立可回滾 commit/PR；共同 wire contract/校準檔變更需觸發 Android、Air C、Ground C、Python golden fixtures 一起更新。`P09` 不是允許跳過實機的安全批准程序，仍需操作者明確同意且逐項通過安全檢查。
