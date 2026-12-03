# TFLink v0x03 On-Wire Protocol Specification

> Status: **BASELINE (V4.0)** — Synchronized with `shared/fixtures/tf_contract_vectors.json`.

## 1. Outer Frame Layout (Little-Endian)

| Offset | Field | Type | Description |
|---:|---|---|---|
| `0..1` | `magic` | `u8[2]` | ASCII `"TF"` (`0x54, 0x46`) |
| `2` | `version` | `u8` | Fixed `0x03` |
| `3` | `msg_type` | `u8` | `0x01..0x04`, `0x10`, `0x20` |
| `4` | `flags` | `u8` | Must be `0x00` in V4.0 (non-zero rejected) |
| `5` | `sender_id` | `u8` | `1 = App`, `2 = Air`, `3 = Ground diagnostic` |
| `6..7` | `payload_len` | `u16 LE` | Payload byte length `N` (excludes 20B header and 2B CRC) |
| `8..11` | `seq` | `u32 LE` | Monotonic per `(session_id, sender_id, msg_type)` |
| `12..15` | `session_id` | `u32 LE` | Authorized control session identifier (non-zero for active sessions) |
| `16..19` | `sender_mono_ms` | `u32 LE` | Sender 32-bit monotonic timestamp (diagnostics only, not cross-clock RTT) |
| `20..20+N-1` | `payload` | `u8[N]` | Type-specific payload |
| `20+N..21+N` | `crc16_x25` | `u16 LE` | CRC-16/X25 over bytes `0..20+N-1` |

Total frame size: `22 + payload_len` bytes.

## 2. Message Types & Payload Bounds

| Type | Name | Direction | Max Frame Size | Max Payload (`N`) | Payload Schema |
|---:|---|---|---:|---:|---|
| `0x01` | `RC_DATA` | App -> Air | 250 B | 228 B | 1 complete MAVLink 2 `RC_CHANNELS_OVERRIDE (70)` frame |
| `0x02` | `MODE_EVENT` | App -> Air | 250 B | 228 B | `action_id:u32` + `cmd_len:u16` + `rc_len:u16` + `cmd_frame` + `rc_frame` |
| `0x03` | `ACTION_EVENT` | App -> Air | 250 B | 228 B | `action_id:u32` + `cmd_frame` (complete MAVLink 2 `COMMAND_LONG (76)`) |
| `0x04` | `EMERGENCY_STOP` | App -> Air | 250 B | 228 B | `action_id:u32` + `cmd_frame` (`COMMAND_LONG` `400`, `param1=0, param2=21196`) |
| `0x10` | `TELEMETRY_RAW` | Air -> App | 250 B | 228 B | Raw FC UART RX byte slice |
| `0x20` | `VIDEO_FRAME_CHUNK` | Air -> App (UDP 17303 only) | 1200 B | 1178 B | 16B video chunk header + JPEG slice (`<= 1162` B) |

## 3. Dual CRC Rules (Critical Distinction)

1. **TFLink Outer Frame (`crc16_x25`)**:
   - Polynomial `0x1021` (reflected `0x8408`), `init = 0xFFFF`, `refin = true`, `refout = true`, **`xorout = 0xFFFF`**.
   - Reference check: ASCII `"123456789"` -> `0x906E`.
2. **MAVLink 2 Inner Frame Checksum**:
   - X.25 accumulator (`init = 0xFFFF`, reflected `0x8408`) over bytes `1..9+payload_len` plus 1-byte `CRC_EXTRA`, **`xorout = 0x0000`** (raw remainder, NOT inverted).
   - Payloads MUST apply **MAVLink 2 Zero-Trimming** (strip trailing `0x00` bytes before setting `len` and computing CRC, keeping at least 1 byte).

## 4. USB CDC Framing (Android <-> Ground ESP-NOW Bridge)

- Prefix: `u16 LE total_tflink_frame_length` (`22..250`), followed immediately by `total_tflink_frame_length` bytes of the TFLink frame.
- `0x20 VIDEO_FRAME_CHUNK` is forbidden on USB CDC / ESP-NOW.
