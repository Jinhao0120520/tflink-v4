# ESP32-S3 Flash 完整備份與韌體解析報告

- **讀取時間**：2026-11-30 21:10 (+08:00)
- **讀取序列埠**：`COM37` (`USB-Serial/JTAG`, `VID_303A&PID_1001`)
- **晶片型號**：ESP32-S3 (QFN56, revision v0.2, 40MHz Crystal, 8MB Quad Flash, 8MB Embedded PSRAM)
- **晶片 MAC**：`10:b4:1d:e7:d6:14`

---

## 一、關於「原始碼 vs 機器碼」的重要說明

這顆 ESP32-S3 內部燒錄的是由 **ESP-IDF v5.5.3 (C++)** 編譯而成的**原生機器碼韌體（`.bin`）**，並非 MicroPython / CircuitPython 直譯式腳本：
- 微控制器在燒錄 C/C++ 程式時，只會將編譯後的機器碼寫入 Flash，**不會儲存原始 `.cpp` / `.h` 文字檔**，因此無法從晶片直接還原出原本的 C++ 原始碼排版與註解。
- 但我們已將晶片內部的**完整 8MB Flash 映像檔與各獨立分割區（100% 位元級一致、通過 Checksum 與 SHA256 驗證）**複製到本資料夾，可隨時完整還原或複製燒錄至其他同款 XIAO ESP32-S3 Sense。

---

## 二、韌體身分與編譯資訊（由 App Header 與 Rodata 解析）

| 欄位 | 數值 |
| :--- | :--- |
| **專案名稱 (`project_name`)** | `pipe_bench` |
| **韌體版本 (`version`)** | `v3-59-g905c0b8` |
| **編譯時間** | `Nov 24 2026 18:14:04` (Bootloader: `Nov 24 2026 08:32:44`) |
| **ESP-IDF 版本** | `v5.5.3` |
| **主要原始碼路徑** | `./main/pipe_main.cpp` |
| **ELF SHA256** | `2baa60d02ba0d269cc4c9d9f3d4b79156ba53fe515b68655dfb826c3b3816f24` |
| **App Image Validation Hash** | `43ecc91e7dabbfc65e3f162fa0f4a2dd9dbcb088772f02362d331687b1647851` (Valid) |
| **Detector SHA256** | `d38c81af4e7d3f65fe57a4cd83ad0fcc806dab5a6c2cafaf4a0cb92271b0a9cc` |

### 執行期功能與預設參數（由開機輸出與唯讀字串解析）
- **核心功能**：獨立式雙層標籤視覺導引降落系統（`STANDALONE ... design=vista ids=27/37`），搭配 OV3660 相機（`pid=0x3660`）與飛控 MAVLink 高速串列通訊（`baud=921600` / 實測 `922190`）。
- **開機啟動字串**：
  ```text
  STANDALONE sysid=2 hgate=0.30 size27=0.3840 size37=0.035000 baud=922190 uart_ret=0 gravity=1 tilt_off=-0.38,-0.71 max=10.0 dt_ms=0.0 aided=1 vista=1 vista_tx=1 vista_ctx=2 vista_nval=1 strategy=B max_offset=0.65 pad=1 bgate=1 tag37_pos=0.000,0.315 land_yaw=1/0 vz_align=1 yaw_rate=40 yaw_min_h=0.25 done_h=0.15 jump_hg=0.0073 t_B_C=0.110,0.000,0.040 fx=181.89 design=vista ids=27/37 lt_pt=-0.110,0.340
  ```
- **狀態機（VISTA State Machine）**：`NORMAL`、`WARNING`、`CORRECTING`、`RECOVERY`、`ABORT`
- **發送至飛控的 MAVLink 遙測鍵值（`NAMED_VALUE_FLOAT`）**：
  `VS_TRACK`, `VS_STATE`, `VS_FLAGS`, `VS_Q`, `VS_TTE`, `VS_MARGIN`, `VS_DET`, `VS_PADJ`, `VS_PADF`, `VS_PADT`, `VS_BG`, `VS_ZB`, `VS_HGD`, `VS_OFS`, `VS_TX`, `VS_TY`, `VS_TZ`
- **USB 序列埠格式化調試指令回應**：
  `FL`, `EX`, `PO`, `CR`, `GR`, `BG`, `VI`, `UA`, `IMG`, `STOPPED`

---

## 三、分割區表與備份檔案清單

| 檔案名稱 | Flash 位址範圍 | 大小 | 說明 |
| :--- | :--- | :--- | :--- |
| `full_flash_8MB.bin` | `0x000000` – `0x800000` | 8,388,608 B | 整顆 8MB Flash 1:1 完整映像（SHA256: `89836ddbb799843a46c01e073cbbba623200c3bc0d366efc938c6adbc8dfd34e`） |
| `bootloader_0x0000.bin` | `0x000000` – `0x008000` | 32,768 B | ESP-IDF v5.5.3 二階 Bootloader（Checksum `0xd6` Valid） |
| `partition_table_0x8000.bin` | `0x008000` – `0x009000` | 4,096 B | 分割區表（`nvs`, `phy_init`, `factory`） |
| `nvs_0x9000.bin` | `0x009000` – `0x00F000` | 24,576 B | NVS 非揮發儲存區（含原廠測試標記與射頻校準資料） |
| `phy_init_0xf000.bin` | `0x00F000` – `0x010000` | 4,096 B | PHY 初始化參數 |
| `pipe_bench_v3-59-g905c0b8_app.bin` | `0x010000` – `0x06CA50` | 379,472 B | **精確裁切且雜湊驗證通過的主程式韌體檔**（Checksum `0xd7` Valid） |
| `factory_app_0x10000.bin` | `0x010000` – `0x110000` | 1,048,576 B | 完整 1MB `factory` 分割區原始區段 |
| `pipe_bench_reconstructed.elf` | — | 380,056 B | 由 6 個記憶體區段重建之 Xtensa 32-bit ELF（可直接載入 Ghidra / IDA 反編譯） |
| `pipe_bench_disassembly.asm` | — | 4,641,751 B | 完整 Xtensa LX7 組合語言反組譯結果（`xtensa-esp32s3-elf-objdump -d`） |
| `extracted_strings.txt` | — | 1,681 筆 | 韌體唯讀資料區（DROM/DRAM）提取之所有字串與記憶體位址 |
| `restore_s3_flash.ps1` | — | — | 一鍵還原 / 燒錄至其他 XIAO ESP32-S3 的 PowerShell 腳本 |

---

## 四、如何將此備份還原或燒錄到另一顆 S3

在 PowerShell 執行：

```powershell
# 燒錄至另一顆 XIAO ESP32-S3（保留目標板自身的 NVS / MAC 射頻校準資料，推薦）
.\backups\s3_10b41de7d614_20261130\restore_s3_flash.ps1 -Port COM37

# 若要連同原本這顆板子的整顆 8MB Flash (含 NVS) 1:1 覆寫還原回同一顆板子
.\backups\s3_10b41de7d614_20261130\restore_s3_flash.ps1 -Port COM37 -Full8MB
```
