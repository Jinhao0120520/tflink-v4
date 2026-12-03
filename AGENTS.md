# Instructions for Codex: TFLink V4.0

READ `docs/TFLink_V4.0_Codex_Engineering_Book.md` in full before code changes, then `docs/Codex_Execution_Prompts.md`, `shared/fixtures/aircraft_4oo.json`, `shared/fixtures/tf_contract_vectors.json`.

- Execute P00..P09 sequentially, separately commit and test each.
- Preserve locked UI, seven-tier joysticks, center latch 1105 -> user gesture -> 1580, 4-tap motor emergency, UDP/ESP-NOW priority, fixed XIAO/camera pins, minimal S3 CPU work.
- Android is the single MAVLink encoder/flight logic owner. Air XIAO only validates TFLink outer shell, forwards complete MAVLink bytes to UART atomically, gets OV3660 JPEG and sends as low-priority UDP; OpenCV and ArUco only on Android.
- Keep CH5 and CH7 untouched; RC_CH1..8 ignore=65535, release=0; `chan9..18` ignore=0; strictly follow MAVLink 2 payload zero-trimming (strip trailing 0x00 on encode, zero-pad on decode); MAVLink2 CRC is NOT the same completion as TFLink outer CRC16/X25.
- On ESP32-S3: disable Wi-Fi power save (`esp_wifi_set_ps(WIFI_PS_NONE)`). On Ground USB Bridge, TinyUSB CDC occupies the single USB PHY (`GPIO19/20`), so never enable `USB_SERIAL_JTAG` console on Ground Bridge.
- Do not change `reference/4oo.param`; do not claim RTL/failsafe works while `FS_GCS_ENABLE=0`; SITL/props-off tests before real flight.
- Run `python3 shared/tests/validate_contracts.py` (or `py -3 shared/tests/validate_contracts.py` on Windows) before every PR. The project skeleton does not implement the App/firmware yet: **never claim otherwise**.
- If conflicts occur, create `docs/DECISION_LOG.md` entry and report minimally necessary revision; do not silently change locked behavior.
- Report actual build command, results, changed files, passed test IDs, hardware pending, safety risks, and next work package.
