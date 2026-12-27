-- ArduPilot Lua script: 3-Drone Arming Check 2x2 NeoPixel Panel + Buzzer Audio Prompts
-- Target FC: C-drone (COM19, ArduCopter 4.6.3) with 4-LED NeoPixel + buzzer on SERVO9.
--   SERVO9_FUNCTION = 94 (Script1)
--   NTF_LED_LEN     = 4
--   SCR_ENABLE      = 1
--   SCR_USER1       = 0  -> Normal 3-drone Arming Check + Buzzer mode
--   SCR_USER1       = 9  -> 4-Color corner calibration mode (0=Red, 1=Green, 2=Blue, 3=White) + beep
--
-- Receives MAVLink NAMED_VALUE_INT (msgid 252, name="VRB_ARM") from C-drone ESP32-S3 (5 Hz):
--   12-bit mask: nibble 0 (bits 0..3) = C (Front), nibble 1 (4..7) = A (Right-Rear), nibble 2 (8..11) = B (Left-Rear)
--   Each nibble: bit0=online, bit1=s3_ok (cam+lidar+uwb), bit2=fc_prearm_ok, bit3=armed

local SERVO_CHAN = 9
local NUM_LEDS = 4
local MSG_ID_NAMED_VALUE_INT = 252

-- Corner LED index mapping verified from 4-color calibration photo (2026-12-27):
--   0 = Red (Top-Left), 1 = Green (Bottom-Left), 2 = Blue (Bottom-Right), 3 = White (Top-Right)
local LEDS_C = {0, 3} -- Front Apex C (top row: Top-Left 0 + Top-Right 3)
local LEDS_A = {2}    -- Right-Rear A (Bottom-Right 2)
local LEDS_B = {1}    -- Left-Rear  B (Bottom-Left  1)

local SCR_USER1 = Parameter()
SCR_USER1:init("SCR_USER1")

local led_ok = serialLED:set_num_neopixel(SERVO_CHAN, NUM_LEDS)
if not led_ok then
    gcs:send_text(4, "LED arming: set_num_neopixel failed")
end

-- Safe MAVLink RX setup for NAMED_VALUE_INT (msgid 252)
local mav_ok = false
if mavlink ~= nil and mavlink.init ~= nil and mavlink.register_rx_msgid ~= nil then
    local ok_init = pcall(function()
        mavlink:init(1, 8)
        mavlink:register_rx_msgid(MSG_ID_NAMED_VALUE_INT)
    end)
    mav_ok = ok_init
    if mav_ok then
        gcs:send_text(6, "LED arming ready: VRB_ARM rx enabled")
    else
        gcs:send_text(4, "LED arming: mavlink init failed")
    end
else
    gcs:send_text(4, "LED arming: mavlink API unavailable")
end

local arm_mask = 0
local last_mask_ms = 0
local tick_cnt = 0
local prev_mode = -1
local prev_ready_cnt = -1
local prev_all_armed = false
local last_tune_ms = 0

local function play_tune_rl(tune, min_gap_ms)
    if notify == nil or notify.play_tune == nil then
        return
    end
    local now = millis():tofloat()
    if last_tune_ms == 0 or (now - last_tune_ms >= min_gap_ms) then
        last_tune_ms = now
        notify:play_tune(tune)
    end
end

local function poll_mavlink()
    if not mav_ok then return end
    for _ = 1, 8 do
        local msg = mavlink:receive_chan()
        if not msg then break end
        local stx = msg:byte(1)
        local p = 0
        if stx == 0xFD and #msg >= 28 then
            p = 11 -- MAVLink2 payload start (1-indexed)
        elseif stx == 0xFE and #msg >= 24 then
            p = 7  -- MAVLink1 payload start (1-indexed)
        end
        if p > 0 and #msg >= p + 17 then
            local name = msg:sub(p + 8, p + 14)
            if name == "VRB_ARM" then
                local val = string.unpack("<i4", msg:sub(p + 4, p + 7))
                arm_mask = val & 0xFFF
                last_mask_ms = millis():tofloat()
            end
        end
    end
end

local function set_group(indices, r, g, b)
    for _, idx in ipairs(indices) do
        serialLED:set_RGB(SERVO_CHAN, idx, r, g, b)
    end
end

local function state_to_rgb(st, fast_on, slow_on)
    if st == 3 then
        -- Armed: bright cyan-white solid
        return 120, 255, 255
    elseif st == 2 then
        -- Ready to arm: solid bright green
        return 0, 220, 40
    elseif st == 1 then
        -- PreArm / sensor fail: bright red fast blink
        if fast_on then return 255, 0, 0 else return 20, 0, 0 end
    else
        -- Offline / stale link: dim red slow blink
        if slow_on then return 40, 0, 0 else return 0, 0, 0 end
    end
end

local function local_c_sensor_ok()
    local ahrs_ok = (ahrs ~= nil and ahrs.healthy ~= nil) and ahrs:healthy() or false
    local rng_ok = (rangefinder ~= nil and rangefinder.has_data_orient ~= nil) and rangefinder:has_data_orient(25) or false
    return ahrs_ok and rng_ok
end

function update()
    tick_cnt = tick_cnt + 1
    local now = millis():tofloat()
    local mode = math.floor((SCR_USER1:get() or 0) + 0.5)

    poll_mavlink()

    if mode == 9 then
        -- 4-Color Calibration Mode: 0=Red, 1=Green, 2=Blue, 3=White
        if prev_mode ~= 9 then
            prev_mode = 9
            gcs:send_text(6, "LED CAL 0=R 1=G 2=B 3=W")
            play_tune_rl("MFT200L8CE", 0)
        end
        serialLED:set_RGB(SERVO_CHAN, 0, 255, 0, 0)     -- Red
        serialLED:set_RGB(SERVO_CHAN, 1, 0, 255, 0)     -- Green
        serialLED:set_RGB(SERVO_CHAN, 2, 0, 0, 255)     -- Blue
        serialLED:set_RGB(SERVO_CHAN, 3, 200, 200, 200) -- White
        serialLED:send(SERVO_CHAN)
        return update, 200
    end

    if prev_mode ~= mode then
        prev_mode = mode
        prev_ready_cnt = -1
        prev_all_armed = false
    end

    local fresh = (last_mask_ms > 0) and (now - last_mask_ms <= 2500)
    local fast_on = (tick_cnt % 2) == 0
    local slow_on = ((tick_cnt // 4) % 2) == 0

    -- States: 0=offline, 1=fail, 2=ready, 3=armed
    local st_c, st_a, st_b = 0, 0, 0

    -- C (vtx 0): local FC + S3 check (C has ARMING_CHECK=0 for relayed RC, so gate on real sensors!)
    local c_local_ok = local_c_sensor_ok()
    local c_local_armed = (arming ~= nil and arming.is_armed ~= nil) and arming:is_armed() or false
    if fresh then
        local nib_c = arm_mask & 0xF
        local s3_ok = (nib_c & 2) ~= 0
        local armed = c_local_armed or ((nib_c & 8) ~= 0)
        if armed then
            st_c = 3
        elseif s3_ok and c_local_ok then
            st_c = 2
        else
            st_c = 1
        end
        -- A (vtx 1)
        local nib_a = (arm_mask >> 4) & 0xF
        if (nib_a & 1) == 0 then st_a = 0
        elseif (nib_a & 8) ~= 0 then st_a = 3
        elseif (nib_a & 2) ~= 0 and (nib_a & 4) ~= 0 then st_a = 2
        else st_a = 1 end
        -- B (vtx 2)
        local nib_b = (arm_mask >> 8) & 0xF
        if (nib_b & 1) == 0 then st_b = 0
        elseif (nib_b & 8) ~= 0 then st_b = 3
        elseif (nib_b & 2) ~= 0 and (nib_b & 4) ~= 0 then st_b = 2
        else st_b = 1 end
    else
        st_a = 0
        st_b = 0
        if c_local_armed then st_c = 3
        elseif c_local_ok then st_c = 1 -- stale S3 link => warn
        else st_c = 1 end
    end

    local rc, gc, bc = state_to_rgb(st_c, fast_on, slow_on)
    local ra, ga, ba = state_to_rgb(st_a, fast_on, slow_on)
    local rb, gb, bb = state_to_rgb(st_b, fast_on, slow_on)
    set_group(LEDS_C, rc, gc, bc)
    set_group(LEDS_A, ra, ga, ba)
    set_group(LEDS_B, rb, gb, bb)
    serialLED:send(SERVO_CHAN)

    -- Audio prompts on state transitions (rate-limited >= 1.5 s)
    local ready_cnt = ((st_c >= 2) and 1 or 0) + ((st_a >= 2) and 1 or 0) + ((st_b >= 2) and 1 or 0)
    local all_armed = (st_c == 3) and (st_a == 3) and (st_b == 3)

    if prev_ready_cnt >= 0 then
        if all_armed and not prev_all_armed then
            play_tune_rl("MFT240L16G>G", 1500)
        elseif ready_cnt == 3 and prev_ready_cnt < 3 then
            play_tune_rl("MFT220L8CEG>C", 1500)
        elseif ready_cnt > prev_ready_cnt then
            play_tune_rl("MFT200L16CE", 1500)
        elseif ready_cnt < prev_ready_cnt then
            play_tune_rl("MFT180L8E-C", 1500)
        end
    end
    prev_ready_cnt = ready_cnt
    prev_all_armed = all_armed

    return update, 200 -- 5 Hz update
end

return update()
