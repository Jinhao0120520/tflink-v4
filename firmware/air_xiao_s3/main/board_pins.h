#pragma once
/* TFLink V4.0 — Seeed XIAO ESP32S3 Sense + OV3660 hardware pin map.
 * D6 (GPIO43) is XIAO UART TX -> FC RX.
 * D7 (GPIO44) is XIAO UART RX <- FC TX.
 * Note camera D6/D7 (parallel Y8/Y9) are DIFFERENT pins from XIAO board D6/D7.
 * FC SERIAl2 physical port and 3.3V signal levels require bench verification.
 */
#define BOARD_XIAO_ESP32S3_SENSE 1
#define TF_FC_UART_TX 43
#define TF_FC_UART_RX 44
#define TF_FC_UART_BAUD 57600
#define TF_CAM_PWDN -1
#define TF_CAM_RESET -1
#define TF_CAM_XCLK 10
#define TF_CAM_SIOD 40
#define TF_CAM_SIOC 39
#define TF_CAM_D0 15
#define TF_CAM_D1 17
#define TF_CAM_D2 18
#define TF_CAM_D3 16
#define TF_CAM_D4 14
#define TF_CAM_D5 12
#define TF_CAM_D6 11
#define TF_CAM_D7 48
#define TF_CAM_VSYNC 38
#define TF_CAM_HREF 47
#define TF_CAM_PCLK 13

/* Aliases matching §2.3 of TFLink_V4.0_Codex_Engineering_Book.md */
#define BOARD_NAME "SEEED_XIAO_ESP32S3_SENSE"
#define FC_UART_TX_GPIO TF_FC_UART_TX
#define FC_UART_RX_GPIO TF_FC_UART_RX
#define FC_UART_BAUD TF_FC_UART_BAUD
#define CAM_PIN_PWDN TF_CAM_PWDN
#define CAM_PIN_RESET TF_CAM_RESET
#define CAM_PIN_XCLK TF_CAM_XCLK
#define CAM_PIN_SIOD TF_CAM_SIOD
#define CAM_PIN_SIOC TF_CAM_SIOC
#define CAM_PIN_D0 TF_CAM_D0
#define CAM_PIN_D1 TF_CAM_D1
#define CAM_PIN_D2 TF_CAM_D2
#define CAM_PIN_D3 TF_CAM_D3
#define CAM_PIN_D4 TF_CAM_D4
#define CAM_PIN_D5 TF_CAM_D5
#define CAM_PIN_D6 TF_CAM_D6
#define CAM_PIN_D7 TF_CAM_D7
#define CAM_PIN_VSYNC TF_CAM_VSYNC
#define CAM_PIN_HREF TF_CAM_HREF
#define CAM_PIN_PCLK TF_CAM_PCLK
