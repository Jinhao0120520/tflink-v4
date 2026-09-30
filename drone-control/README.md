# DroneControl

無人機控制系統的雙專案骨架：

- `app/`：原生 Android App（Kotlin + Jetpack Compose）
- `esp32s3/`：ESP32-S3-CAM 韌體（ESP-IDF + FreeRTOS）
- `protocol/`：App 與 ESP32 共用的線路協議說明

目前包含主畫面、雙搖桿、安全操作確認、50 Hz 控制命令產生器、UDP 通訊介面，以及 ESP32 的控制、Heartbeat、Telemetry、Video、Config 任務分層。相機驅動、MAVLink 函式庫與實際板卡 GPIO 尚需依硬體型號接入。

## 快速開始

1. 使用 Android Studio 開啟 `app`，安裝 JDK 17 與 Android SDK 37 後執行。
2. 安裝 ESP-IDF，進入 `esp32s3` 後執行：

   ```text
   idf.py set-target esp32s3
   idf.py menuconfig
   idf.py build
   ```

3. 先以 SITL 或拆槳方式測試；未驗證前不可啟用真實緊急停槳。

詳細步驟請見兩個子專案內的 README。

## Windows 快捷命令

- 首次使用請雙擊 `setup-user-environment.cmd`，保留既有 PATH 並加入 JDK/Android 工具。
- `build-android.cmd`：執行 Android 測試並產生 Debug APK。
- `build-esp32.cmd`：初始化既有 ESP-IDF 5.5.4 並建置韌體。
