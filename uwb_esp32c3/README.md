# BU01 (DW1000) UWB 3D 空間即時測距系統

> **備註：gemini made**

本專案提供 **B&T / Ai-Thinker BU01 (DW1000)** UWB 模組搭配 **Seeed XIAO ESP32-S3** 或 **ESP32-C3** 的雙點雙向測距（TWR）韌體、自動燒錄腳本與 3D 空間即時上位機。

---

## 檔案結構

- `firmware/platformio.ini` — PlatformIO 建置設定（支援 `uwb_anchor`, `uwb_tag`, `uwb_anchor_s3`, `uwb_tag_s3`）
- `firmware/src/main.cpp` — 主機（Anchor）與從機（Tag）雙角色非阻塞 TWR 測距韌體
- `scripts/uwb_flash_c3.py` — 自動偵測 COM 埠與晶片型號（C3 / S3）之燒錄與開機自檢工具
- `scripts/uwb_3d_viewer.py` — 瀏覽器 3D 空間即時測距視覺化上位機（含 Δd 起點歸零、速度、波形與一鍵校準）
- `1_燒錄UWB從機_Tag.bat` — 燒錄行動電源端從機（Tag）
- `2_燒錄UWB主機_Anchor.bat` — 燒錄電腦端主機（Anchor）
- `3_啟動UWB_3D空間上位機.bat` — 啟動 `http://127.0.0.1:8765` 3D 空間畫面

---

## 硬體接線表

### 1. Seeed XIAO ESP32-S3 ↔ BU01 (DW1000)

| XIAO ESP32-S3 | GPIO | BU01 郵票孔腳位 | 功能 |
|---|---|---|---|
| `3V3` | — | Pin 5, 6, 7 (`VCC`) | 3.3V 供電（建議並聯 `10 µF` + `0.1 µF` 電容） |
| `GND` | — | Pin 2, 8, 16, 21, 23, 24 | 共地 |
| `D1` | GPIO 2 | Pin 3 (`RSTn`) | 硬體重置 |
| `IO1` (`D0`) | GPIO 1 | Pin 17 (`CSn`) | SPI 片選 |
| `D8` | GPIO 7 | Pin 20 (`CLK`) | SPI 時脈 |
| `D9` | GPIO 8 | Pin 19 (`MISO`) | SPI MISO |
| `D10` | GPIO 9 | Pin 18 (`MOSI`) | SPI MOSI |

### 2. ESP32-C3 ↔ BU01 (DW1000)

| ESP32-C3 GPIO | BU01 郵票孔腳位 | 功能 |
|---|---|---|
| `3V3` | Pin 5, 6, 7 (`VCC`) | 3.3V 供電 |
| `GND` | Pin 2, 8, 16, 21, 23, 24 | 共地 |
| `GPIO 3` | Pin 3 (`RSTn`) | 硬體重置 |
| `GPIO 7` | Pin 17 (`CSn`) | SPI 片選 |
| `GPIO 4` | Pin 20 (`CLK`) | SPI 時脈 |
| `GPIO 5` | Pin 19 (`MISO`) | SPI MISO |
| `GPIO 6` | Pin 18 (`MOSI`) | SPI MOSI |

---

## 使用方式

1. 接上從機板執行 `1_燒錄UWB從機_Tag.bat`，完成後拔下改接行動電源。
2. 接上主機板執行 `2_燒錄UWB主機_Anchor.bat`，完成後保持連接電腦。
3. 執行 `3_啟動UWB_3D空間上位機.bat`，於瀏覽器檢視即時 3D 空間距離與變動曲線。
