# TFLink V4.0 Decision Log

## [DEC-001] Multi-Sensor Compatibility & Video UDP Pacing

### Context
User reported: "有連到了可是我沒有看到影像" (Connected, but no video stream displayed).
Investigation revealed three primary root causes across S3 firmware and Android App:
1. **Camera Sensor Rejection**: Seeed Studio XIAO ESP32-S3 Sense hardware shipped across production batches with OV3660 (PID `0x3660`), OV2640 (PID `0x26` / `0x2642` / `0x2640`), or OV5640 (PID `0x5640`). Previously, firmware checked `s->id.PID == OV3660_EXPECTED_PID`; if an OV2640 or OV5640 board was used, `init_ov3660_camera_hw` rejected the sensor, disabled video pipeline, and never launched `camera_capture_task`.
2. **Video UDP Transmission Congestion**: Video chunk slices were sent in an unpaced `for` loop with 0ms delay, and sent to BOTH broadcast AND unicast. lwIP socket buffers exhausted rapidly after 4-6 packets, `sendto` returned ENOBUFS, and `air_camera.c` broke out of the send loop, truncating every frame and causing the Android assembler to drop every frame as incomplete.
3. **Android SequenceMonotonic Filter**: `FlightLinkService.kt` applied strict `isStrictlyNewer` sequence filtering (`seqManager.acceptInbound`) indiscriminately to `VIDEO_FRAME_CHUNK`. In UDP, slices arriving slightly out-of-order were discarded before reaching `VideoFrameAssembler` (violating §14.3 requirements that chunks may arrive out-of-order and be assembled by `VideoFrameAssembler`).

### Decision & Resolution
1. **Firmware Camera Probing**: Added `tf_is_supported_camera_pid` in `air_camera.h` accepting `OV3660_PID (0x3660)`, `OV2640_PID (0x26 / 0x2642 / 0x2640)`, and `OV5640_PID (0x5640)`. This allows any official Seeed XIAO Sense camera board to initialize and capture VGA JPEG frames.
2. **Paced Unicast Video UDP**:
   - When phone IP is known (`g_has_app_addr == true`), stream video directly via UNICAST to phone (`17303`) with a 3-retry loop on ENOBUFS/EAGAIN. Broadcast is only used before phone connection.
   - Added 500µs packet pacing between chunk slices, completely eliminating socket buffer exhaustion while taking only ~7.5ms per 15-slice frame.
3. **Android Ingest Pipeline**:
   - Exempted `VIDEO_FRAME_CHUNK` from strict monotonic sequence drops in `FlightLinkService.kt`, delegating out-of-order handling and deduplication to `VideoFrameAssembler`.
   - Increased assembler tolerance (`frameTimeoutMs` to 400ms, `maxConcurrentFrames` to 3) against Wi-Fi burstiness.
   - Added real-time diagnostics HUD to `VideoAnalysisContainer.kt` / `VideoSurface` showing received chunks, assembled frames, and live FPS so the user can see streaming health at a glance.


## [DEC-002] Option B All-in-One Integration: Wi-Fi MAVLink Telemetry Bridge + Precision Landing on Seeed XIAO ESP32-S3 Sense

### Context
User requested Option B: retain bi-directional wireless MAVLink telemetry bridge (Wi-Fi TCP 5760 / UDP 14550 to Mission Planner / PC) while simultaneously operating the downward OV3660 camera, AprilTag / ArUco detection, and injecting `LANDING_TARGET` MAVLink messages to Pixhawk `TELEM1` (`D6=GPIO43 TX, D7=GPIO44 RX`).

### Architecture & Resolution
1. **Dual-Core FreeRTOS Task Separation**:
   - **Core 0 Task (`WiFiTelemetry`)**: Manages SoftAP ("XIAO-MAVLINK") + Station mode ("L1002"), TCP Server (5760), UDP Socket (14550), and bi-directional forwarding between Pixhawk UART and network clients. Incoming UART bytes from Pixhawk are decoded on-the-fly (`mavlink_parse_char`) to track FC heartbeat, EKF status, and Optical Flow quality.
   - **Core 1 Loop (`loop()`)**: Runs camera capture (OV3660 VGA grayscale), zero-heap AprilTag detection (36h11 ID 27 and 16h5 ID 1), Homography + Jacobi SVD 3D pose estimation, and outlier filtering. When a valid target is confirmed, packs `MAVLINK_MSG_ID_LANDING_TARGET` in `MAV_FRAME_BODY_FRD`.
2. **Thread-Safe Multiplexed I/O**:
   - A dedicated FreeRTOS mutex (`uart_mutex`) guards all writes to `flight_controller` (`HardwareSerial(1)`). Both GCS uplink commands (Core 0) and vision `LANDING_TARGET` / heartbeat packets (Core 1) take the mutex before transmission, preventing frame corruption or interleaving.
   - Outbound `LANDING_TARGET` packets are also mirrored to network clients (`net_mutex`), enabling ground station HUDs (Mission Planner / QGroundControl) to visualize target acquisition in real time.
3. **Power-Save & Latency Optimization**:
   - Wi-Fi sleep is completely disabled (`esp_wifi_set_ps(WIFI_PS_NONE)` and `WiFi.setSleep(false)`), reducing packet latency to <2ms.
   - Single-reader architecture: Core 0 is the sole consumer of UART RX, eliminating buffer contention.
4. **Relaxed Bench Validation**:
   - Configured `require_fc_health = false` for desk/bench testing so target acquisition can be verified in Mission Planner before flight without requiring active optical flow hover motion.

## [DEC-003] Nested ArUco Target Tracking (ID 27 Outer 39cm + ID 37 Inner 4.4cm) and Smooth Ceiling Avoidance

### Context
User specified operational precision landing and actual measured target dimensions:
1. **Target Hierarchy & Measured Physical Dimensions**:
   - **Outer Target (ID 27)**: 39.0 cm (0.390 m) for high-altitude acquisition (0.4m ~ 5.0m) and loiter centering.
   - **Nested Inner Target (ID 37)**: 4.4 cm (0.044 m) for low-altitude precision touchdown (< 0.4m down to 3cm).
2. **Fallback & Hover Continuity**: "有目標才慢慢對齊，沒有的時候都聽光流的位置" (Smoothly align when target is acquired; when lost, seamlessly maintain hover purely via MTF-01 optical flow).
3. **Ceiling Obstacle Avoidance**: Upward TF-Luna on I2C (`RNGFND2`, `ORIENT=24`) must smoothly limit vertical climb without violent braking or jerking near the ceiling.

### Architecture & Resolution
1. **Dual Nested Marker Detection on Core 1**:
   - Added `ARUCO37_MASKS` (`0x04FF`, `0xCECC`, `0xFF20`, `0x3373`) to `tag_detector.cpp`.
   - `scan_region` implements inner-tag priority: when an ID 27 candidate is detected, the scan continues to identify if the concentric inner ID 37 is present. If ID 37 is recognized, it is immediately selected; otherwise, ID 27 is tracked.
   - `MIN_BOX_SIZE` reduced to 6 px (12 px in 640x480) and quad minimum edge length to 5 px in 320x240, enabling continuous ID 37 acquisition down to <5 cm touchdown.
   - Dynamic marker size dispatch: `cfg::getTagSize(d->id)` supplies `tag37_size_m = 0.044m` (4.4cm) or `tag27_size_m = 0.390m` (39cm) directly to `PoseEstimator::estimate()`.
2. **Seamless Handover & Validation**:
   - `VisionValidator` recognizes both `cfg::tracked_tag_id` (27) and `cfg::nested_tag_id` (37).
   - Transition margin between concentric IDs prevents false jump filter rejections during handover.
3. **Non-Conflicting Control Architecture**:
   - EKF3 horizontal navigation remains 100% on MTF-01 optical flow (`EK3_SRC2_POSXY = 0`, `EK3_SRC2_VELXY = 5`, `EK3_SRC2_POSZ = 2`). EKF is NOT switched to External Nav, eliminating loss-of-target EKF failsafes.
   - Target alignment is governed purely by ArduPilot Precision Loiter / Precision Landing (`PLND_ENABLED = 1`, `RC10_OPTION = 39`), which gently modulates position offsets over optical flow.

4. **Smooth Ceiling Deceleration Baseline**:
   - Upward TF-Luna configured as `RNGFND2` (`ORIENT=24`, `TYPE=25`), protecting downward MTF-01 on `RNGFND1`.
   - Initial safety baseline: `AVOID_ENABLE = 2`, `PRX1_TYPE = 4`, `AVOID_MARGIN = 1.0` m, `AVOID_BACKZ_SPD = 0` (prevent downward pushback).

## [DEC-004] ArduCopter 4.6.1 Parameter Alignment & Multi-Stage Nested Handover State Machine

### Context
Rigorous technical audit revealed discrepancies between previous claims and ArduCopter 4.6.1 source behavior:
1. `PLND_ACC_MAX` does not exist in ArduCopter. Horizontal Loiter dynamics are governed by `LOIT_ACC_MAX`, `LOIT_SPEED`, and `PSC_JERK_XY`.
2. `PLND_EST_TYPE = 1` (Kalman Filter with inertial fusion) is required for smooth tracking and velocity estimation, unlike `0` (RawSensor).
3. Target loss in ArduPilot holds/predicts target position for ~2.0 seconds before resetting normal Loiter; it is not instantaneous.
4. Previous ID27 <-> ID37 handover lacked multi-frame stability, spatial consistency, cross-fade blending, and hysteresis.
5. Accuracy claims cannot be characterized as "zero error" or "mm-level" prior to lens intrinsic calibration.
6. `PLND_XY_DIST_MAX` pauses vertical descent during Landing when horizontal error is large; it is not a horizontal tracking speed limiter.
7. RC channel conflicts: `RC7_OPTION = 31` (Motor E-Stop) and `RC8_OPTION = 40` (Proximity Avoidance) must remain untouched. `RC10_OPTION = 39` is allocated for Precision Loiter (HIGH = ON, LOW = OFF).
8. Ceiling avoidance initial baseline requires `AVOID_MARGIN = 1.0m` and `AVOID_BACKZ_SPD = 0` to prevent abrupt downward pushback.

### Architecture & Resolution
1. **Multi-Stage Handover State Machine in `VisionValidator`**:
   - **Consecutive confirmation**: Requires ID37 to be detected stably for 3 consecutive frames before initiating handover.
   - **Spatial consistency check**: Handover is rejected if $|P_{\text{ID27}} - P_{\text{ID37}}| > 0.05\text{ m}$ (5 cm).
   - **Progressive cross-fade blending**: Linearly blends position over 4 frames across tag handover.
   - **Altitude & dropout hysteresis**:
     - Descent handover to ID37 only permitted when $Z \le 0.35\text{ m}$.
     - Ascent handover back to ID27 requires $Z \ge 0.45\text{ m}$.
     - ID37 drop-out requires 3 consecutive missing frames before falling back to ID27, preventing inter-frame jitter.
2. **Detector Multi-Target Batch Output**:
   - `DetectionBatch` expanded to support both primary and secondary candidate observations in the same frame, allowing the validator to evaluate the active target without losing observation continuity.
3. **ArduCopter 4.6.1 Parameter Alignment**:
   - `PLND_EST_TYPE = 1`, `PLND_OPTIONS = 0` (stationary) or `1` (moving).
   - `PLND_ALT_MIN = 0.0` (maintains target tracking down to touchdown).
   - `LOIT_ACC_MAX = 100` cm/s² (1.0 m/s²) and `LOIT_SPEED = 150` cm/s for smooth indoor horizontal dynamics.
   - `AVOID_MARGIN = 1.0` m, `AVOID_BACKZ_SPD = 0` (ceiling climb limit without aggressive downward pushback).

## [DEC-005] Restoration of COM22 Pure-Integer Core with Nested Dual-Target (ID 27 + ID 37) Tracking

### Context
User clarified that the reference was the original COM22 pure-integer detector (`xiao_esp32s3_aruco27.cpp`) previously running on the board, which achieved exceptionally high hit-rates, and requested operating with both **ID 27 (outer 39cm)** and **ID 37 (nested inner 4.4cm)**.
Analysis of the COM22 core revealed why it was so robust:
1. **Dynamic 1D IIR Baseline (`local_avg`)**: Continuously tracks scanline background brightness without artificial static contrast cutoffs, adapting to shadows and lighting gradients.
2. **Unconstrained Convex Quad Fitting**: Uses orthogonal diagonal extrema without fragile line-straightness rejections, preventing perspective-foreshortened tags from being dropped.
3. **Exact 144-Denominator Bilinear Grid Sampling**: Pure integer grid projection with sub-microsecond compute and 1-bit Hamming error tolerance.

### Resolution
1. **Faithful Port of COM22 Pure-Integer Pipeline**: Implemented 1D IIR horizontal baseline tracking, unconstrained diagonal extremum quad fitting, and 144-denominator bilinear grid sampling in `src/tag_detector.cpp`.
2. **Dual ID 27 + ID 37 Concurrent Support**:
   - Priority 1: Nested inner ID 37 (`ARUCO37_MASKS: 0x04FF, 0xCECC, 0xFF20, 0x3373`).
   - Priority 2: Outer primary ID 27 (`ARUCO27_MASKS: 0xA554, 0x1E16, 0x2AA5, 0x6878`).
   - Priority 3: Bench AprilTag 16h5 ID 1.
   - Hamming tolerance: `dist <= 1` for both ID 27 and ID 37.
3. **Multi-Target Handover Feed**: Detector feeds both `fast_detection` (ID 37 if visible, else ID 27) and `secondary_detection` (ID 27) simultaneously into `VisionValidator`'s 3-stage handover state machine.
4. **Verified Performance**: 22.2 FPS, 14.4 ms full scan (sub-2ms on ROI), 11.9 KB SRAM footprint. Flashed to COM22 and verified live.

## [DEC-006] Elimination of Close-Range Hang/Freeze at Z <= 0.16m and USB CDC Underflow Lockup

### Context
User reported: "不行欸 到後面都卡住" (At the end it all got stuck/hung).
Analysis of telemetry logs showed smooth tracking of ID 27 (0.6m~1.1m) and handover to ID 37 (0.28m down to 0.16m at 22~25 Hz), but after frame #0104 ($Z = 0.160\text{ m}$), output completely stopped.
Hardware log inspection on COM22 revealed:
`[HWCDC.cpp:467] write(): write failed due to waiting USB Host - timeout`

### Root Cause Analysis
1. **HWCDC 4.29-Billion Iteration Hang**:
   `main.cpp` used `Serial.setTxTimeoutMs(0)` believing 0 meant non-blocking. In ESP32-S3's Arduino core `HWCDC.cpp`:
   `uint32_t tries = tx_timeout_ms;` followed by `tries--; delay(1);`.
   When `tx_timeout_ms == 0`, `tries` underflowed to `4,294,967,295`. When running over Wi-Fi TCP without a PC terminal actively draining COM22 USB buffers, the CDC TX ringbuffer filled up, plunging Core 1 into an infinite 1ms-delay loop inside `Serial.printf`!
2. **ROI Failure Poisoning `g_visited`**:
   At $Z \le 0.16$m, ID 37 spans 50-100 px. When tilting or moving, ID 37 partially clipped the temporal ROI box, leaving partially-traced edges marked in `g_visited`. When Pass 0 failed, Pass 1 ran without clearing `g_visited`, skipping the tag's edge pixels and failing detection entirely.
3. **Contour Step Limit at Low Altitude**:
   At $Z \le 0.05$m, ID 37 perimeter exceeds 640 steps, causing the previous `MAX_CONTOUR_STEPS = 640` to abandon closed contours.

### Resolution
1. **Fixed USB CDC Timeout & Non-Blocking Write Guards**:
   - Changed `Serial.setTxTimeoutMs(1)` (1ms timeout ensures `tries--` reaches 0 immediately without underflowing).
   - Guarded all telemetry and metric `Serial.printf` calls with `if (Serial && Serial.availableForWrite() >= 128/256)`.
2. **Clean Fallback on ROI Miss**:
   - In `detect_aruco_fast`: If Pass 0 (ROI) fails, explicitly `memset(g_visited, 0, sizeof(g_visited))` and reset `candidates_checked = 0` before executing Pass 1 (full scan).
   - In `scan_region`: Early return `return have_id27;` when `candidates_checked >= MAX_CANDIDATES`.
3. **Low-Altitude Expansion**:
   - Increased `MAX_CONTOUR_STEPS` from 640 to 1280 (14.4 KB SRAM).
   - Increased `MAX_CANDIDATES` from 24 to 32.
   - Expanded ROI padding to `max(roi_r + 48, 64)`.
4. **Verification**:
   - PlatformIO build: 839,269 B Flash (26.7%), 68,804 B RAM (21.0%).
   - Flashed to COM22 and verified live: 22.21 FPS sustained, 14.5 ms detection latency, contracts 8/8 passed.

## [DEC-007] Ceiling Proximity Deceleration & Upward Rangefinder Loss LAND Failsafe

### Context
User required smooth vertical deceleration when approaching the ceiling without aggressive downward dives, alongside fail-safe landing if the upward radar becomes unhealthy or disconnected.
Analysis of ArduCopter 4.6.1 proximity avoidance and EKF configuration:
1. `AVOID_BACKZ_SPD`: Previous setting of 0.75 m/s caused abrupt downward pushback when approaching the obstacle margin. Setting to 0.15 m/s provides gentle, smooth deceleration and minor pushback.
2. `PILOT_SPEED_UP`: Capped at 50 cm/s to prevent high-speed indoor ceiling overshoot.
3. Cleaned unneeded parameters: `AVOID_BEHAVE` (only affects horizontal pathing), `AVOID_ALT_MIN` / `AVOID_BACKUP_DZ` (already defaults), `PILOT_SPEED_DN` (preserve manual descent authority), `PILOT_ACCEL_Z` (avoid altering whole-vehicle vertical feel), and `AVOID_ENABLE = 2` (fence disabled).
4. `RC8_OPTION = 0`: Removed legacy proximity avoidance switch to keep proximity ceiling avoidance always enabled.
5. Upward radar loss safety: If the I2C connection to the upward TF-Luna (`RNGFND2`, `ORIENT=24`, `ADDR=16`) is lost or reads unhealthy while armed in flight, ArduPilot would otherwise allow continued climbing into the ceiling. An onboard Lua script (`ceiling_radar_failsafe.lua`) provides a latched switch to `LAND` mode after >1.0s of continuous rangefinder unhealth.

### Resolution & Parameter Verification
1. **Applied Parameter Patch (`params/ceiling_avoidance_minimal_4.6.1.param`)**:
   - `RNGFND2_TYPE = 25` (TF-Luna I2C)
   - `RNGFND2_ORIENT = 24` (Upward)
   - `RNGFND2_ADDR = 16` (0x10)
   - `RNGFND2_MIN_CM = 20`
   - `RNGFND2_MAX_CM = 800`
   - `PRX1_TYPE = 4` (Rangefinder as Proximity)
   - `AVOID_ENABLE = 2` (Stop at margin)
   - `AVOID_MARGIN = 1.0` m (1 meter ceiling buffer)
   - `AVOID_BACKZ_SPD = 0.15` m/s (gentle pushback)
   - `SURFTRAK_MODE = 2`
   - `SURFTRAK_TC = 1.5`
   - `RC8_OPTION = 0` (always active)
   - `PILOT_SPEED_UP = 50` cm/s
   - `SCR_ENABLE = 1` (Lua scripting enabled, reboot required)
2. **Applied & Stored**: Verified live via `scripts/apply_param_patch.py` over `tcp:192.168.0.109:5760`. Automatic backup saved to `measurements/param-backups/before_optical_flow_only_20261029_091216.param`.
3. **Lua Script Deployment**:
   - Source: `ardupilot_scripts/ceiling_radar_failsafe.lua`.
   - Target destination on Pixhawk SD card: `APM/scripts/ceiling_radar_failsafe.lua`.
   - Boot banner: `CEIL-FS loaded: 1.0s loss triggers LAND`.

## [DEC-009] Toilet-Bowl Spiraling Root Cause Resolution & Aviation Heading Crosshair Alignment

### Context
User reported: "你讀LOG 他會自己繞圈盤旋出去 為什麼 還有航向十字要對準 你鏡頭的錨點方向是不是沒有對齊機身航向... 他修正的方向就跟我要的方向不一樣啊你看他喂給他的位置資料跟他實際修去的方向完全是不一樣的方向" (Read the logs yourself: both Log #79 and Log #80. The direction it corrects is completely opposite from the desired direction!).

In-depth mathematical regression across both flight logs revealed:
1. **Log #79 Closed-Loop Regression**:
   $$\begin{pmatrix} \text{DesPitch} \\ \text{DesRoll} \end{pmatrix} \approx \begin{pmatrix} \mathbf{+0.0314} & -0.0144 \\ 0.0101 & \mathbf{-0.0467} \end{pmatrix} \begin{pmatrix} \text{tgt\_fwd} \\ \text{tgt\_right} \end{pmatrix}$$
   - When target was physically Forward, DesPitch was positive (+0.0314, pitch up = move backward!).
   - When target was physically Right, DesRoll was negative (-0.0467, roll left = move left!).
   - **Both axes were 180° opposite**, repelling away from the target instead of restoring towards it.
2. **Log #80 Closed-Loop Regression (7,799 samples, Armed 49s..483s in Loiter)**:
   $$\begin{pmatrix} \text{DesPitch} \\ \text{DesRoll} \end{pmatrix} \approx \begin{pmatrix} \mathbf{+0.0303} & -0.0045 \\ -0.0040 & \mathbf{+0.0330} \end{pmatrix} \begin{pmatrix} \text{tgt\_fwd} \\ \text{tgt\_right} \end{pmatrix}$$
   - In Log #80, Roll was fixed to positive (+0.0330, correct!), BUT Pitch remained positive (+0.0303, inverted!).
   - One correct axis and one inverted axis created a cross-axis saddle/spiral instability.
3. **The ArduPilot Source-Level Polarity Requirement**:
   Inspection of ArduPilot's `AC_PrecLand_Companion.cpp` confirms:
   $$\_los\_meas\_body = \text{Vector3f}(-\tan(\text{angle\_y}), \tan(\text{angle\_x}), 1.0f)$$
   ArduPilot's companion computer parser explicitly applies a **negative sign** to `angle_y`!
   Therefore, to indicate a forward target (`_los_meas_body.x > 0`), `angle_y` MUST BE **NEGATIVE**:
   $$\text{angle\_y} = \text{atan2f}(-\text{body\_x}, \text{body\_z})$$
   And `angle_x` must be **POSITIVE**:
   $$\text{angle\_x} = \text{atan2f}(\text{body\_y}, \text{body\_z})$$

### Resolution
1. **Camera Mounting Yaw & Axes**:
   - `camera_mount_yaw_deg = 90.0f` in `include/app_config.h` (Body +X Forward is Image Left, Body +Y Right is Image Top, matching the user's hand pointing gesture).
2. **MAVLink Angle Polarity**:
   - In `src/mavlink_bridge.cpp`:
     - `angle_x = atan2f(o.target_position_body_m.y, o.target_position_body_m.z)` (Right axis, positive sign).
     - `angle_y = atan2f(-o.target_position_body_m.x, o.target_position_body_m.z)` (Forward axis, negative sign required by ArduPilot).
3. **Eliminated Duplicate CoG Offset**:
   - In `src/vision_validator.cpp`: Kept single CoG offset applied by `CoordinateTransform::toBody()`.
4. **Firmware Built & Flashed**:
   - Compiled with PlatformIO (`SUCCESS`), flashed to `COM22` via esptool (`SUCCESS` in 17.2s, 100% verified).
   - Validated contracts: `py -3 shared/tests/validate_contracts.py` passed 8/8.

## [DEC-010] Circling Limit Cycle (繞圓圈跑出去) Root Cause Elimination & Moving Target Filter Disable

### Context
User reported: "嗨你再讀一次資料跟logo他每次一推到之後他就會繞圓圈的跑出去繞圓圈跑出去繞圓圈繞圓圈繞圓圈" (Every time after it reaches over the target / gets pushed, it starts circling and runs out in expanding circles!).

### In-Depth Telemetry & Mathematical System Identification (Log #81)
1. **Physical Motion in Log #81**:
   - At $T=61.88\text{s} \sim 63.53\text{s}$, the vehicle trajectory $(pX, pY)$ traced a circle of $r \approx 13\text{ cm}$ with period $1.6\text{s}$; at $T=70.58\text{s}$ it circled out to $45\text{ cm}$.
   - `ATT.DesRoll` and `ATT.DesPitch` showed a textbook $90^\circ$ phase-shifted harmonic limit cycle.
2. **Closed-Loop Attitude Transfer Matrix**:
   $$\begin{pmatrix} \text{DesPitch} \\ \text{DesRoll} \end{pmatrix} \approx \begin{pmatrix} \mathbf{-0.2695} & \mathbf{+0.1211} \\ \mathbf{+0.1411} & \mathbf{+0.5863} \end{pmatrix} \begin{pmatrix} \text{tgt\_fwd} \\ \text{tgt\_right} \end{pmatrix}$$
   - **Main axis signs are verified correct**: $M[0,0] < 0$ (target forward $\to$ pitch down), $M[1,1] > 0$ (target right $\to$ roll right).
   - **Cross-coupling existed**: $M[0,1] = +0.1211$ and $M[1,0] = +0.1411$.
3. **Primary Root Cause: `PLND_OPTIONS = 1.0` (Moving Target Estimation)**:
   - When bit 0 is set (`PLND_OPTIONS = 1`), ArduPilot's precision landing EKF assumes the landing target is moving (e.g. boat/vehicle platform) and estimates target velocity $(vX, vY)$.
   - At $T=62.27\text{s}$ when the drone was centered ($pX=0.1\text{ cm}, pY=-2.4\text{ cm}$), the EKF estimated that the target was fleeing at $vX = +22.4\text{ cm/s}, vY = +34.7\text{ cm/s}$ ($41\text{ cm/s}$).
   - The autopilot commanded the drone to accelerate to $41\text{ cm/s}$ to catch the phantom target, causing immediate overshoot, phase-lag reversal, and an endless orbital limit cycle.
4. **Secondary Factors**:
   - Overly aggressive loiter acceleration (`LOIT_ACC_MAX = 250`, `PLND_ACC_P_NSE = 8.0`).
   - 13.5° physical camera mount yaw error producing residual cross-axis coupling.

### Resolution & Actions Taken
1. **Pixhawk Parameters Updated & Verified Live via UDP (`192.168.0.109:14550`)**:
   - `PLND_OPTIONS = 0.0` (Stationary target mode; disables target velocity estimation).
   - `LOIT_ACC_MAX = 100.0` cm/s² (Smooth, damped deceleration without overshoot).
   - `PLND_ACC_P_NSE = 2.5` m/s² (Normalizes sensor noise filter).
   - `PSC_POSXY_P = 1.0` (Stable position loop gain).
2. **Firmware Decoupling**:
   - In `include/app_config.h`: Updated `camera_mount_yaw_deg = 103.5f` (+13.5° rotation), which mathematically drives off-diagonal term $M[1,0] \to 0.000$ and minimizes cross-coupling.
3. **Firmware Flashed to XIAO ESP32-S3 (`COM22`)**:
   - PlatformIO build `SUCCESS` (7.61s).
   - Flashed to `COM22` via esptool `SUCCESS` (13.47s, 100% verified).
   - Real-time telemetry confirmed: 22.21 FPS, `fc_ok=1`, `ekf=0x16f`.
4. **Safety & Contracts**:
   - `RC7_OPTION = 31` (Motor Emergency Stop) strictly preserved.
   - Ceiling radar avoidance (`AVOID_ENABLE=2`, `PRX1_TYPE=4`, `RNGFND2_ORIENT=24`) actively verified.
   - `shared/tests/validate_contracts.py` passed 8/8.

---

## Decision Log Entry: Virtual Magnetic Anchor Autonomous Precision Guidance & Touchdown Disarm (2026-11-03)

### Context & User Requirement
The user explicitly required bypassing ArduPilot's built-in `LANDING_TARGET` / `PLND_*` library due to persistent limit-cycle pendulum oscillations and phantom moving-target velocity spikes. The new architecture commands:
1. **S3 Optical Flow as Primary Velocity Stabilizer**: Uses S3 optical flow (EKF3 Source Set 3, `VELXY = 5`) for baseline velocity damping and hover hold.
2. **ArUco 27 Target Acquisition**: Detects 39cm ArUco 27 marker for global target location.
3. **Virtual Magnetic Anchor (Zero-Curl Potential Field)**:
   - Rigid camera-to-CoG translation ($[0, -0.05, 0]^\top$ m).
   - Slant range / tilt attitude decoupling ($R \cos\phi \cos\theta$).
   - Direction coherence gating ($\cos\theta \ge 0.5$, strictly rejects $\cos\theta < 0$).
   - Kinematic innovation clamping ($\Delta_{max} = 0.08 + 1.2 \Delta t$) + EMA ($\alpha = 0.35$).
   - Conservative radial force $\nabla \times \vec{F} \equiv 0$ + tangential damping ($D_\theta = 1.8$) to guarantee zero orbital angular momentum.
4. **Dead-Reckoning Hold-Over (Inertial Memory)**:
   - Upon target occlusion mid-approach, integrates $\frac{d}{dt}\vec{V}_{anchor} = -\vec{v}_{body} - \vec{\omega}_{body} \times \vec{V}_{anchor}$ using S3 optical flow velocities and IMU gyroscopes for up to 3.0 seconds.
5. **Direct GUIDED Mode Velocity Guidance (No LandTarget)**:
   - Bypasses `LANDING_TARGET` MAVLink messages; directly streams `SET_POSITION_TARGET_LOCAL_NED` velocity feedforward ($V_{max} \le 0.25\text{ m/s}$).
6. **Centering & Controlled Slow Descent**:
   - Commences vertical descent at $V_z = +0.15\text{ m/s}$ once horizontal error is within $8\text{ cm}$.
7. **Touchdown Accel/Velocity Decay Detection & Motor Disarm**:
   - Confirms ground touchdown when vertical descent velocity drops to $\le 0.05\text{ m/s}$, vertical acceleration variance collapses ($\text{std}(a_z) < 0.35\text{ m/s}^2$), or LiDAR height $< 0.06\text{ m}$.
   - Immediately dispatches `MAV_CMD_COMPONENT_ARM_DISARM` (`param1 = 0`, force disarm) to cut motors cleanly.

### Implementation & Verification
- Implemented in [scripts/aruco27_anchor_autoland.py](file:///C:/Users/j1080/Documents/antigravity/splendid-pythagoras/scripts/aruco27_anchor_autoland.py) with bench safety mode by default.
- Unit tested in [test/test_virtual_anchor.py](file:///C:/Users/j1080/Documents/antigravity/splendid-pythagoras/test/test_virtual_anchor.py): 5/5 passed.
- Contract validation `py -3 shared/tests/validate_contracts.py`: 8/8 passed.

---

## [DEC-004] Swarm 4D Tactical Sandbox Architecture & Phased Engineering Roadmap (2026-11-04)

### Context & System Blueprint
User (許晉豪, Tzu Chi University CSIE) proposed the master blueprint: "去中心化微型無人機蜂群 4D 戰術沙盤系統 (Swarm 4D Tactical Sandbox System)".
The architecture shifts from heavy LiDARs / high-power companion computers to a lightweight dual-tier paradigm:
1. **Edge Reflex (ESP32-S3)**: 100Hz instinctual obstacle avoidance, $8 \times 8$ macro-grid pure translation optical flow with IMU rotation subtraction, $30 \times 30 \times 30$ SRAM local voxel grid ($1000\text{ bits} = 125\text{ Bytes}$), 158-Byte packed tactical heartbeat packet, and fail-safe historical voxel tunnel rewind under RF jamming.
2. **Tactical Brain (RTX 4070 / Unity 3D)**: Global A* pathfinding, Spatio-Temporal Occupancy Grid Map (SOGM) with future trajectory reservations, 6-color semantic voxel rendering (Blue/Red/Pale Red/Yellow/Purple/Ceiling Mesh), and ATC anti-collision arbitration.
3. **Hierarchical Network (ESP-NOW)**: Breaks the 32-peer hardware lock with 31-node P2P highway backbone, dynamic probe ramps, and Unit #32 Aerial Exchange (RPi + dual S3) spanning 5~10km.

### Phased Roadmap & Safety Prioritization
To prevent flight incidents and bridge the theoretical blueprint with the physical aircraft (`4oo`, ArduCopter 4.6.3), the engineering execution is locked into 5 sequential phases:
- **Phase 0 (Base Vehicle Stability & Hardware Fix)**: Diagnostic of Log 89 revealed that downward rangefinder `RNGFND1` is stuck at `0.00m` and the aircraft was in `ALT_HOLD` mode without horizontal optical flow velocity damping. Phase 0 mandates repairing `RNGFND1` hardware reading, confirming MTF-01 optical flow scaling, and verifying bench/tethered `LOITER` mode hover before any complex swarm experiments.
- **Phase 1 (Single S3 Monocular Voxel SLAM)**: Transitioning webcam prototype to Seeed XIAO ESP32-S3 Sense video stream, adding spatial voxel persistence (world coordinate locking) and Bresenham 3D raycasting.
- **Phase 2 (S3 Edge Reflex & 158B Packet)**: S3 dual-core tasking (Core 0 RF/DMA vs Core 1 flow/voxels), 158B packed binary heartbeat, fail-safe rewind state machine.
- **Phase 3 (ESP-NOW Swarm Mesh & Chunk Sync)**: $16 \times 16 \times 16$ Chunk RLE compression (<1.5KB), active/passive reconciliation, multi-channel hub.
- **Phase 4 (Unity 3D / AR 4D Sandbox)**: Full 4D semantic sandbox, SOGM ATC collision arbitration, and mark-to-land without ArUco.

### Immediate Action
Phase 0 is the immediate operational priority: diagnose `RNGFND1` wiring and ArduPilot rangefinder parameters.






---

## [DEC-011] SparkNavi Blue2 (`TELEM1`) ↔ Seeed XIAO ESP32-S3 Pure Wireless MAVLink Telemetry Radio (`firmware/blue_s3_mp_telem`)

### Context & User Requirement
User connected a **SparkNavi Blue2 (`sparknavi-blue2`, ArduCopter V4.8.0-dev)** flight controller and a **camera-less Seeed Studio XIAO ESP32-S3 (`90:70:69:11:76:C4`)** wired to **`TELEM1` (`SERIAL1`, MAVLink2 @ 57600)**, requesting a dedicated pure wireless telemetry bridge ("實作 此BLUE飛控 mavlink連到s3  s3作為missionplanner數傳") for PC **Mission Planner** over `L1002` LAN + SoftAP (`TCP 5760` / `UDP 14550`).

### Architecture & Isolation
1. **Isolated Firmware Target (`firmware/blue_s3_mp_telem/`)**:
   - Keeps `firmware/air_xiao_s3/`, `firmware/ground_usb_espnow/`, `reference/4oo.param`, and `shared/fixtures/*` completely untouched.
   - Disables camera initialization completely (board has no camera; eliminates DVP/PSRAM overhead).
2. **Hardware UART1 (`D6=GPIO43 TX -> TELEM1 RX`, `D7=GPIO44 RX <- TELEM1 TX`)**:
   - Starts on `57600 8N1` (matching `sparknavi-blue2` `SERIAL1_BAUD=57`, `SERIAL1_PROTOCOL=2`).
   - Includes passive CRC-verified MAVLink v1/v2 auto-lock across `57600 / 115200 / 921600` and swapped `TX/RX` pins (`43/44` vs `44/43`), transmitting zero bytes while unlocked to avoid UART framing noise.
   - Never emits debug/boot text on `GPIO43/44`; USB debug console uses `Serial.setTxTimeoutMs(1)` + `availableForWrite()` guard per `[DEC-006]`.
3. **Mission Planner Dual-Mode Wireless Link (`WIFI_AP_STA` + `WIFI_PS_NONE`)**:
   - `esp_wifi_set_ps(WIFI_PS_NONE)` disables modem sleep for low-jitter Mission Planner parameter/waypoint transfers.
   - Simultaneous SoftAP (`BLUE-S3-TELEM`, `192.168.4.1`) + Station (`L1002` credentials stored in NVS via Web UI `:80` or USB CLI, never hardcoded in Git) + mDNS (`blue-s3.local`).
   - Serves `TCP 5760` (`TCP_NODELAY`), `TCP 14550`, and `UDP 14550` (auto-discovery broadcast switching to unicast upon Mission Planner reply).

---

## [DEC-012] Dual-S3 Architecture on SparkNavi Blue2: `TELEM1` Pure Radio + `TELEM2` Antenna-Less ArUco Vision Co-Processor (`firmware/blue_s3_telem2_vision`)

### Context & Hardware Topology
User clarified the physical dual-S3 setup on `sparknavi-blue2`:
- **`TELEM1` (`SERIAL1`)**: Camera-less Seeed XIAO ESP32-S3 **with external antenna** (`COM36`) running `firmware/blue_s3_mp_telem` for wireless **Mission Planner** telemetry (`TCP 5760` / `UDP 14550`).
- **`TELEM2` (`SERIAL2`)**: Camera-equipped Seeed XIAO ESP32-S3 Sense **without antenna** mounted downward for **ArUco Precision Landing & Indoor 3D Positioning**.

### Architecture & Implementation (`firmware/blue_s3_telem2_vision/`)
1. **RF Disabled (`WiFi_OFF` + `btStop`)**: Protects the un-terminated 2.4GHz PA on the antenna-less `TELEM2` S3, eliminates ~120mA current draw on `TELEM2 +5V`, and prevents RF interference with the `TELEM1` radio.
2. **Dual-Scale ArUco 4x4 + Attitude-Decoupled Pose**:
   - Tracks nested `ID 37 (0.044m)` and `ID 27 (0.390m)` at QVGA `320x240` grayscale using the pure-integer contour/quad pipeline and clean ROI fallback (`[DEC-005]`, `[DEC-006]`).
   - Consumes live FC `ATTITUDE` from `TELEM2` for Roll/Pitch slant-range projection decoupling and applies ArduPilot-verified `LANDING_TARGET` polarity (`angle_x = atan2(+right, down)`, `angle_y = atan2(-fwd, down)` per `[DEC-009]`).
3. **Simultaneous Precision Landing + Indoor Positioning Output**:
   - Emits `LANDING_TARGET (#149)` (`MAV_FRAME_BODY_FRD`, `position_valid=1`), `VISION_POSITION_ESTIMATE (#102)`, and 4 Hz `NAMED_VALUE_FLOAT` (`ARU_ID`, `ARU_X`, `ARU_Y`, `ARU_Z`, `ARU_FPS`) observable in Mission Planner via the `TELEM1` S3 link.

---

## [DEC-013] Independent Dual-Path Visual Yaw Estimator for H7V2 EKF3 (`flow_flight_logger`)

### Context
The previous `flow_flight_logger/src/main.cpp` visual yaw loop initialized `g_visYawRad` from `g_yawRad` (`ATTITUDE_QUATERNION`), integrated FC IMU `dYawImu` every frame, gated keyframe updates against `dImuSinceAnchor`, and echoed `g_rollRad`/`g_pitchRad` into `VISION_POSITION_ESTIMATE (#102)`. When EKF3 uses `EK3_SRC1_YAW = 6` (ExternalNav) with `COMPASS_ENABLE = 0`, feeding EKF3's own fused yaw back as an external observation creates a circular feedback loop. It also lacked image-level failure gating and continued transmitting VPE on stale/disarmed/UWB-only frames.

### Architecture & Resolution
1. **Zero Circular Fusion (`flow_flight_logger/src/main.cpp`)**:
   - Removed all reads of `g_yawRad`, `g_rollRad`, `g_pitchRad` from visual yaw initialization, integration, gating, and `VISION_POSITION_ESTIMATE` transmission (`roll = 0.0f`, `pitch = 0.0f`, `yaw = s.vis_yaw_rad`).
   - Transmit `VISION_POSITION_ESTIMATE` at 20–30 Hz (`>= 25 ms` pacing) **only** when `s.yaw_valid` is true; immediately stop VPE transmission on image failure or staleness.
2. **Exact 2D Procrustes & Image-Health Gating (`camera_optical_flow.h/.cpp`)**:
   - Added work-image luma mean/std, clipped-pixel fraction, and interior Laplacian sharpness pre-gates (`kTooDark`, `kTooBright`, `kLowContrast`, `kBlurry`).
   - Replaced small-angle linearized image-center rotation fit with exact 2D rigid consensus + 2-pass Huber-weighted centroid-centered Procrustes (Kabsch), computing true centroid spread, 2×2 spatial isotropy (`geometry_isotropy`), geometric reprojection residual (`geo_residual_px`), and Cramér-Rao `rot_sigma_rad`.
   - Fixed pure-rotation false-zero rejection by including rotational pixel motion in `motion_sq`, and added `matchAnchorWithPrior(...)` for prior-centered keyframe searches.
3. **Dual-Path Estimator (`flow_flight_logger/src/visual_yaw_estimator.h`)**:
   - Path A (frame-to-frame) tracks rapid rotation; Path B (keyframe-anchored with prior-guided search and adaptive hopping) cancels cumulative integration drift; outputs dynamic `yaw_sigma_rad` (`covariance[20] = yaw_sigma_rad^2`) and state machine (`Uninitialized` / `Tracking` / `Degraded` / `Lost`) with `reset_counter` increments after >=1.0 s blackouts.
4. **Staged ArduPilot Parameter Profile (`flow_flight_logger/params/ekf3_extnav_visual_yaw_stage1.param`)**:
   - Keeps `reference/4oo.param` untouched; stages `EK3_SRC1_YAW=6`, `VISO_TYPE=1`, `AHRS_EKF_TYPE=3`, `EK3_ENABLE=1` with `COMPASS_ENABLE=1` for bench validation before `COMPASS_ENABLE=0` and `VISO_DELAY_MS` tuning.
5. **Verification**:
   - Synthetic host C++ pixel-level suite (`flow_flight_logger/tests/test_visual_yaw.cpp`) verified all 5 Stage 1 criteria in simulation; physical OV3660/H7V2 bench & flight tests remain hardware-pending.
