# App ↔ ESP32 協議（骨架版）

控制與事件使用 UDP，影像使用獨立通道。第一版預設：

| 通道 | ESP32 Port | 用途 |
|---|---:|---|
| Control | 14560/UDP | 50 Hz 最新控制狀態、Heartbeat、安全命令 |
| Telemetry | App 動態來源埠 | Telemetry、STATUSTEXT、ACK |
| Video | 8080/TCP | MJPEG（後續接入） |
| Config | 8081/TCP | 設定 API（後續接入） |

## CONTROL v1

所有多位元整數採 network byte order（big-endian），浮點數採 IEEE-754 binary32：

```text
magic       u16  0x4452 ("DR")
version     u8   1
type        u8   1 = CONTROL
sequence    u32
timestampMs u64  Android monotonic elapsed time
horizontalX f32  -1.0..+1.0，右為正
horizontalY f32  -1.0..+1.0，前為正
verticalLevel i8 -8..+8（八級，正值上升、負值下降）
yaw         f32  -1.0..+1.0，右為正
mode        u8   1 = GUIDED_BODY_VELOCITY
flags       u16  bit field
crc32       u32  前述 bytes 的 CRC-32
```

ESP32 必須拒絕版本錯誤、CRC 錯誤與 sequence 倒退的控制包。兩端 monotonic clock 並不共用 epoch；尚未做 clock sync 前，封包時效由 ESP32 的「本機收件時間」判定，sender timestamp 僅供診斷與回傳。裝置端只保留最新狀態，不排隊重播舊控制命令。

`flags` bit 0 是立即懸停，bit 1 是 App 遙控安全鎖已開啟。S3 僅在飛控心跳、GPS 3D（至少 6 星）、相對高度、Guided 與解鎖狀態都有效時接受移動；控制包超過 200 ms 一律改送零速度懸停。

## 安全事件

RTL、LAND、EMERGENCY 使用具唯一 `commandId` 的可靠事件，ESP32 回覆 ACK。App 未收到 ACK 時可有限次重送同一 `commandId`；ESP32 必須具備去重能力。EMERGENCY 在真機啟用前，必須另外以編譯/設定開關解鎖。

> 本文件先定義邊界；正式飛行前應將協議固定為 protobuf、CBOR 或明確的二進位 schema，並建立跨平台 golden-vector 測試。
