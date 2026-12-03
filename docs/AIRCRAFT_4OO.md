# Aircraft `4oo` Calibration & Parameter Contract

> Status: **LOCKED** — Read-only reference from `reference/4oo.param` (1258 parameters) and `shared/fixtures/aircraft_4oo.json`.

## 1. RC Calibration (`CH1..CH4`)

| Channel | Function | Min (us) | Trim (us) | Max (us) | Deadzone | Notes |
|---:|---|---:|---:|---:|---:|---|
| `CH1` | Roll | `1107` | `1511` | `1925` | `20` | Right joystick X |
| `CH2` | Pitch | `1105` | `1505` | `1925` | `20` | Right joystick Y |
| `CH3` | Throttle | `1105` | `1105` | `1925` | `30` | Pre-latch `1105`; User-confirmed AltHold/Loiter center latch `1580` |
| `CH4` | Yaw | `1105` | `1515` | `1925` | `20` | Left joystick X (single-axis lock) |
| `CH5..CH8` | Preserved | — | — | — | — | Always `65535` (ignore) in `RC_CHANNELS_OVERRIDE`; never overwrite `CH5` (`FLTMODE_CH`) or `CH7` (`RC7_OPTION=31`) |
| `CH9..CH18` | Unused | — | — | — | — | Always `0` (ignore, zero-trimmed by MAVLink 2) |

## 2. Throttle Two-Segment 7-Tier Table (`Center = 1580 us`)

| Negative Tier | PWM (us) | Neutral / Positive Tier | PWM (us) |
|---:|---:|---:|---:|
| `-70%` | `1105` | `0%` | `1580` |
| `-50%` | `1241` | `+1%` | `1583` |
| `-40%` | `1309` | `+5%` | `1597` |
| `-20%` | `1444` | `+10%` | `1615` |
| `-10%` | `1512` | `+20%` | `1649` |
| `-5%` | `1546` | `+40%` | `1718` |
| `-1%` | `1573` | `+50%` | `1753` |
| — | — | `+70%` | `1822` |

## 3. Known FC Firmware Candidate & Safety Warnings

- **Candidate Binary in Workspace**: `arducopter_4.6.3_SDMODELH7V2.apj` (`SDMODELH7V2`, ArduCopter V4.6.3). Still requires runtime `AUTOPILOT_VERSION` verification.
- **Unprotected Failsafe Parameters in `4oo.param`**:
  - `FS_GCS_ENABLE = 0` (GCS failsafe disabled)
  - `ARMING_CHECK = 0` (Pre-arm checks disabled)
  - `BATT_FS_LOW_ACT = 0`, `BATT_FS_CRT_ACT = 0` (Battery failsafe actions disabled)
  - `RC_OVERRIDE_TIME = 3` (s), `THR_DZ = 100`, `LAND_SPEED = 50` (cm/s), `LAND_REPOSITION = 1`.
