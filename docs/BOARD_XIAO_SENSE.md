# Seeed Studio XIAO ESP32-S3 Sense Hardware Contract

> Status: **LOCKED** — Pins synchronized with `firmware/air_xiao_s3/main/board_pins.h`.

## 1. Flight Controller UART (`UART_NUM_1`)

| XIAO Pin | ESP32-S3 GPIO | Direction | Flight Controller Pin |
|---|---:|---|---|
| `D6` | `GPIO43` | XIAO UART TX | FC TELEM RX (`SERIAL2` candidate) |
| `D7` | `GPIO44` | XIAO UART RX | FC TELEM TX (`SERIAL2` candidate) |
| `GND` | `GND` | Common Ground | FC GND |

- **Electrical & Serial Config**: 3.3V TTL, `57600` baud, `8N1`, `UART_HW_FLOWCTRL_DISABLE`.
- **Console Isolation**:
  - **Air XIAO S3**: Uses internal `USB Serial/JTAG` for debug console so `GPIO43/44` (`UART_NUM_1`) never emits boot/debug logs to the flight controller.
  - **Ground USB-C ESP-NOW Bridge**: Uses `TinyUSB CDC-ACM` on the single internal USB PHY (`GPIO19 D-` / `GPIO20 D+`). Must use `UART0` or disable console (`CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG` is strictly forbidden on Ground Bridge).

## 2. OV3660 Camera Ribbon Pinout (XIAO Expansion Board)

| Signal | GPIO | Signal | GPIO |
|---|---:|---|---:|
| `XCLK` | `10` | `SIOD (SDA)` | `40` |
| `SIOC (SCL)` | `39` | `PCLK` | `13` |
| `VSYNC` | `38` | `HREF` | `47` |
| `D0 (Y2)` | `15` | `D1 (Y3)` | `17` |
| `D2 (Y4)` | `18` | `D3 (Y5)` | `16` |
| `D4 (Y6)` | `14` | `D5 (Y7)` | `12` |
| `D6 (Y8)` | `11` | `D7 (Y9)` | `48` |
| `PWDN` | `-1` | `RESET` | `-1` |

> Note: Camera internal data line `D6 (Y8) = GPIO11` is unrelated to XIAO external header pin `D6 = GPIO43`.

## 3. RF & Power-Save Rules

- Both Air and Ground ESP32-S3 firmware must invoke `esp_wifi_set_ps(WIFI_PS_NONE)` immediately after starting Wi-Fi to prevent 50–120ms beacon sleep jitter.
