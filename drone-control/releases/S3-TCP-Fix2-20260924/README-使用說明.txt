修正版 Fix2：修正實機日誌 accept(23) 的 Socket 配額耗盡。
只需重新燒錄 S3，手機 APK 與前版相同，不必再安裝。
備份及燒錄過程現會即時顯示進度。

S3 TCP 相容安裝包 — 2026-09-24

適用：這份桌面 DroneControl 專案的 XIAO ESP32S3 Sense / OV3660，8MB Flash。
UART：GPIO43 / GPIO44，921600 baud。接線、飛控 UART 設定維持原有配置。
附帶 Windows 64-bit Python / esptool 與 adb，不必另裝 ESP-IDF。

1. 將整個 ZIP 解壓縮到資料夾，勿只抽出 CMD。
2. 關閉序列埠監控，使用 USB 資料線連接 S3。拆下螺旋槳。
3. 雙擊 01-Flash-S3.cmd，依裝置名稱選 COM 編號或輸入 COM 名稱。
   工具不自動猜測 COM，也不會對飛控晶片強制燒錄。
4. 確認目標後輸入 FLASH COMxx。先檢查 ESP32-S3 / Flash 容量，
   完整備份原 Flash 到 backups，再寫入四個指定分區並由 esptool 校驗。
   備份失敗就停止。不執行 erase_flash；保留既有 NVS / Wi-Fi 設定。
5. 安裝 android/app-debug.apk；或手機開啟 USB 偵錯後執行
   02-Install-Android.cmd，選手機編號並確認 INSTALL。
6. 手機連接 DroneControl-S3 Wi-Fi，出現無網際網路提示時仍保持連線。
   App 預設 S3 位址 192.168.4.1，TCP 埠 14550；OpenCV 保持停用。
   預期訊息：S3 TCP 已連線；有飛控資料時：正在接收飛控遙測。

S3 若保留先前路由器 Wi-Fi 設定，会先嘗試該網路；失敗 120 秒後開 AP。
若成功連上原路由器，手機需連同一路由器並在 App 填 S3 的實際 IP。
TCP 支援自訂 IP；本 APK 的明文影像/設定 API 僅開放 192.168.4.1。

設定：App 留空配對金鑰只儲存手機設定。要提交 S3 設定，填入既有
S3 配對金鑰（與目前韌體 AP 密碼一致）；它只在本次畫面記憶體使用，
不內嵌到 APK、不新增持久儲存。S3 使用原本 8081/config 驗證 API。
S3 接受設定後會重啟；解鎖狀態拒絕設定更新。高度限制 10–500 m。
影像仍使用 8080/stream。

相容性：新增 TCP MAVLink v1/v2 連線，舊 UDP 發現與遙測仍保留。
速度命令經 GPS/高度/Guided/解鎖狀態與既有限高檢查，200ms 過期。
TCP 控制中不接收舊 UDP 控制。禁止強制解鎖、任意參數写入及飛行終止。
App 的緊急停槳請求會被拒絕，不能把該按鈕當成已驗證的急停。

檢查結果：ESP-IDF 韌體編譯、Android APK 編譯及 MAVLink 回歸測試。
未實際燒錄、未實機連線/飛行測試；先確認遙測，不能僅凭成功連線起飛。

失敗：若無 COM，檢查資料線/USB 驅動；按住 BOOT、按一下 RESET，
放開 BOOT 後重開 CMD（COM 可能改變）。若仍失敗，提供 logs/ 下日誌。
不要刪除 backups；其中保留原韌體及原裝置設定，請自行妥善保管。
