# S3 TCP 相容更新

- S3：新增 TCP 14550 MAVLink 接收、CRC 驗證、FC 遙測轉送、單一 TCP 控制者與斷線清理。
- 舊 UDP 14559/14560/14550 保留；TCP 連線期间忽略 UDP 控制。
- 速度指令進入既有安全控制流程；200ms 過期。限制支援的命令，不任意轉發參數或強制停槳。
- 設定沿用驗證過的 8081/config；飛控已解鎖時拒絕設定重啟。
- APK：預設 IP 改為 192.168.4.1，修正 Wi-Fi 路由、TCP 重連、MAVLink v1/v2 CRC/解析、機體座標與遮罩。
- APK：修正遙測電池/GPS 欄位；HTTP 僅允許預設 S3 位址。配對金鑰由使用者當次輸入，不新增持久儲存。
- OpenCV 保持停用。影像解碼移除逐位元組複製，異常影格限長。
- 燒錄工具：可攜式 Python/esptool，選 COM、檢查晶片與容量、備份、SHA-256 檢查、分區寫入與錯誤停止。

## 驗證

ESP-IDF 5.5.4 建置成功；Android debug 建置成功。
10 項 pymavlink 黃金封包 JUnit 測試通過。
10 項燒錄流程模擬測試通過；portable esptool 與 adb 能啟動。
未執行任何真實燒錄，未連上硬體，未做飛行測試。

## 原始碼位置

韌體：桌面 DroneControl/esp32s3；新增 tcp_bridge.c / include/tcp_bridge.h。
配套 APK：原 drone-system/android-app 專案（不是桌面專案舊版 app）。
原始碼備份：Documents/New project/s3-tcp-backup 與 android-s3-backup。
重新編譯韌體可用桌面 DroneControl/build-esp32-tcp.cmd。
