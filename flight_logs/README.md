# Flight Logs Archive (`flight_logs/`)

本目錄收錄 A / B / C 三機實飛 DataFlash `.bin` / `.BIN` 日誌、光流 CSV、桌面驗證文字日誌與飛控參數快照。
（已刻意排除 ESP32 `nvs_*.bin` 備份、`*.apj` 韌體檔與 `sitl_*` 模擬日誌。）

## 目錄結構

- `drone_A/`（`COM16` / `COM10`）：11 筆飛控日誌 + 4 份參數快照
  - `drone_A_log37.bin`：A 機單飛穩定基準（調整 `VISO_YAW_M_NSE=0.50` 等後）
  - `drone_A_log38.bin`：三機群飛對照（分析下洗震動與光流佇列阻塞）
  - `a_log32.bin`、`a_log34.bin`、`drone_A_log35.bin`：相機焦距／偏角校準與 PID 調整過程日誌
  - `COM16_*.BIN`：早期單飛與雙機測試日誌
- `drone_B/`（`COM17` / `COM22`）：5 筆飛控日誌
  - `drone_B_log32.bin`：包含空中穩定飛行基準段與 `LOITER` 地面 I-term 積分風暴／後退暴衝紀錄
  - `COM17_*.BIN`：早期單飛與雙機測試日誌
- `drone_C/`（`COM19` / `COM14`）：9 筆飛控日誌 + 1 份光流 CSV + 2 份參數／備份檔
  - `c_00000014.bin`：2.5 分鐘穩定懸停基準
  - `c_log11.bin`、`c_log12.bin`、`c_log13.bin`：C 機試飛與 UART6 排查紀錄
  - `c_crash_latest.bin`、`c_log6.bin`、`c_log_latest.bin`、`c_log8.bin`、`c_log9.bin`：早期日誌
  - `c_flow_test.csv`、`com19_orig_backup.param`、`c_fc_com19_463_backup.json`
- `bench_verify/`：4 份桌面三機 VRB／`ARMING_SKIPCHK`／UWB 靜態三角形驗證紀錄
  - `verify_3_s3_vrb_run2.txt`、`verify_3_s3_vrb_run3.txt`、`verify_3_s3_armmask.txt`、`uwb_static_triangle_db.json`
- `legacy/`：repo 根目錄既有的早期飛控日誌
  - `log89.bin`、`log89_header.bin`
