#include <stdio.h>
#include <string.h>
#include "crc_x25.h"
#include "tf_frame.h"
#include "sequence_guard.h"
#include "session_guard.h"
#include "air_router.h"
#include "air_camera.h"
#include "usb_frame_codec.h"
#include "ground_bridge_router.h"
#include "board_pins.h"

/* Compile-time verification of locked hardware pins (§2.3) */
_Static_assert(FC_UART_TX_GPIO == 43, "XIAO D6 TX must be GPIO43");
_Static_assert(FC_UART_RX_GPIO == 44, "XIAO D7 RX must be GPIO44");
_Static_assert(FC_UART_BAUD == 57600, "FC UART baud must be 57600");
_Static_assert(CAM_PIN_D6 == 11, "Camera internal D6/Y8 must be GPIO11 (distinct from UART TX GPIO43)");

/* Frozen golden frame bytes from shared/fixtures/tf_contract_vectors.json (rc_min, seq=100) */
static const uint8_t k_golden_rc_min_frame[] = {
    0x54, 0x46, 0x03, 0x01, 0x00, 0x01, 0x1e, 0x00,
    0x64, 0x00, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01,
    0x40, 0xe2, 0x01, 0x00, 0xfd, 0x12, 0x00, 0x00,
    0x0a, 0xff, 0xbe, 0x46, 0x00, 0x00, 0xe7, 0x05,
    0xe1, 0x05, 0x51, 0x04, 0xeb, 0x05, 0xff, 0xff,
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x01, 0x01,
    0x4b, 0x7b, 0xea, 0x25
};

/* Frozen golden frame bytes for arm_action (seq=101, action_id=78) */
static const uint8_t k_golden_arm_action_frame[] = {
    0x54, 0x46, 0x03, 0x03, 0x00, 0x01, 0x30, 0x00,
    0x65, 0x00, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01,
    0x40, 0xe2, 0x01, 0x00, 0x4e, 0x00, 0x00, 0x00,
    0xfd, 0x20, 0x00, 0x00, 0x0b, 0xff, 0xbe, 0x4c,
    0x00, 0x00, 0x00, 0x00, 0x80, 0x3f, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x90, 0x01,
    0x01, 0x01, 0xfe, 0xd6, 0x15, 0x79
};

/* Frozen golden frame bytes for mode_althold_with_rc (seq=102, action_id=77) */
static const uint8_t k_golden_mode_althold_frame[] = {
    0x54, 0x46, 0x03, 0x02, 0x00, 0x01, 0x52, 0x00,
    0x66, 0x00, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01,
    0x40, 0xe2, 0x01, 0x00, 0x4d, 0x00, 0x00, 0x00,
    0x2c, 0x00, 0x1e, 0x00, 0xfd, 0x20, 0x00, 0x00,
    0x0c, 0xff, 0xbe, 0x4c, 0x00, 0x00, 0x00, 0x00,
    0x80, 0x3f, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xb0, 0x00, 0x01, 0x01, 0x5d, 0x91,
    0xfd, 0x12, 0x00, 0x00, 0x0a, 0xff, 0xbe, 0x46,
    0x00, 0x00, 0xe7, 0x05, 0xe1, 0x05, 0x51, 0x04,
    0xeb, 0x05, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xff, 0xff, 0x01, 0x01, 0x4b, 0x7b, 0x58, 0xd8
};

/* Frozen golden frame bytes for emergency_stop (seq=103, action_id=79) */
static const uint8_t k_golden_emergency_stop_frame[] = {
    0x54, 0x46, 0x03, 0x04, 0x00, 0x01, 0x30, 0x00,
    0x67, 0x00, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01,
    0x40, 0xe2, 0x01, 0x00, 0x4f, 0x00, 0x00, 0x00,
    0xfd, 0x20, 0x00, 0x00, 0x0d, 0xff, 0xbe, 0x4c,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x98,
    0xa5, 0x46, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x90, 0x01,
    0x01, 0x01, 0xa9, 0xc4, 0x2a, 0x7e
};

static void record_usb_emit(const uint8_t *frame_bytes, uint16_t frame_len, void *user_ctx) {
    uint32_t *count = (uint32_t *)user_ctx;
    if (frame_len == sizeof(k_golden_rc_min_frame) &&
        memcmp(frame_bytes, k_golden_rc_min_frame, sizeof(k_golden_rc_min_frame)) == 0) {
        (*count)++;
    }
}

typedef struct {
    uint8_t last_frame[TF_AIR_MAX_MAVLINK_FRAME_BYTES];
    size_t last_len;
    uint32_t write_calls;
} mock_uart_sink_t;

static int mock_uart_write(const uint8_t *bytes, size_t len, void *user_ctx) {
    mock_uart_sink_t *sink = (mock_uart_sink_t *)user_ctx;
    /* Verify every atomic write is a complete MAVLink 2 frame starting with 0xFD (M03) */
    if (len < 12u || bytes[0] != 0xFDu || len != (size_t)(12u + bytes[1])) {
        return -1;
    }
    memcpy(sink->last_frame, bytes, len);
    sink->last_len = len;
    sink->write_calls++;
    return (int)len;
}

static bool mock_video_udp_send(const uint8_t *datagram, size_t len, void *user_ctx) {
    uint32_t *sent = (uint32_t *)user_ctx;
    if (datagram == NULL || len > TF_MAX_VIDEO_FRAME_BYTES || len < TF_OVERHEAD_BYTES || datagram[0] != 0x54u || datagram[1] != 0x46u) {
        return false;
    }
    (*sent)++;
    return true;
}

static bool mock_espnow_send(const uint8_t *tf_frame, size_t len, void *user_ctx) {
    uint32_t *count = (uint32_t *)user_ctx;
    if (len < TF_OVERHEAD_BYTES || len > TF_MAX_CONTROL_FRAME_BYTES) {
        return false;
    }
    (void)tf_frame;
    (*count)++;
    return true;
}

static bool mock_usb_tx_cb(const uint8_t *framed_bytes, size_t len, void *user_ctx) {
    uint32_t *count = (uint32_t *)user_ctx;
    if (framed_bytes == NULL || len < (2u + TF_OVERHEAD_BYTES)) {
        return false;
    }
    (*count)++;
    return true;
}

int tf_run_c_contract_tests(void) {
    /* 1. CRC-16/X25 known vector "123456789" -> 0x906E */
    const uint8_t ascii_vec[] = "123456789";
    if (tf_crc16_x25(ascii_vec, 9u) != 0x906Eu) {
        return 1;
    }

    /* 2. Parse & re-encode golden rc_min frame */
    tf_frame_view_t view;
    if (tf_frame_parse(k_golden_rc_min_frame, sizeof(k_golden_rc_min_frame), true, &view) != TF_OK) {
        return 2;
    }
    if (view.msg_type != TF_MSG_RC_DATA || view.sender_id != TF_SENDER_APP ||
        view.seq != 100u || view.session_id != 0x01020304u || view.payload_len != 30u) {
        return 3;
    }

    uint8_t encoded[TF_MAX_CONTROL_FRAME_BYTES];
    size_t encoded_len = 0u;
    if (tf_frame_encode(
            view.msg_type, view.flags, view.sender_id, view.seq,
            view.session_id, view.sender_mono_ms, view.payload, view.payload_len,
            encoded, sizeof(encoded), &encoded_len) != TF_OK) {
        return 4;
    }
    if (encoded_len != sizeof(k_golden_rc_min_frame) ||
        memcmp(encoded, k_golden_rc_min_frame, encoded_len) != 0) {
        return 5;
    }

    /* 3. Parse MODE_EVENT with two embedded MAVLink 2 frames (zero-trimmed COMMAND_LONG 44B + RC 30B) */
    tf_frame_view_t mode_view;
    if (tf_frame_parse(k_golden_mode_althold_frame, sizeof(k_golden_mode_althold_frame), true, &mode_view) != TF_OK) {
        return 6;
    }
    tf_mode_event_view_t mv;
    if (tf_parse_mode_event_payload(mode_view.payload, mode_view.payload_len, &mv) != TF_OK) {
        return 7;
    }
    if (mv.action_id != 77u || mv.cmd_len != 44u || mv.rc_len != 30u) {
        return 8;
    }

    /* 4. Reject corrupted CRC, bad version, non-zero flags, truncated length (T03) */
    uint8_t bad_buf[sizeof(k_golden_rc_min_frame)];
    memcpy(bad_buf, k_golden_rc_min_frame, sizeof(bad_buf));
    bad_buf[20] ^= 0x01u;
    if (tf_frame_parse(bad_buf, sizeof(bad_buf), true, &view) != TF_ERR_BAD_CRC) {
        return 9;
    }
    memcpy(bad_buf, k_golden_rc_min_frame, sizeof(bad_buf));
    bad_buf[2] = 0x02u;
    if (tf_frame_parse(bad_buf, sizeof(bad_buf), true, &view) != TF_ERR_BAD_VERSION) {
        return 10;
    }
    memcpy(bad_buf, k_golden_rc_min_frame, sizeof(bad_buf));
    bad_buf[4] = 0x01u;
    if (tf_frame_parse(bad_buf, sizeof(bad_buf), true, &view) != TF_ERR_BAD_FLAGS) {
        return 11;
    }
    if (tf_frame_parse(k_golden_rc_min_frame, sizeof(k_golden_rc_min_frame) - 1u, true, &view) != TF_ERR_LENGTH_MISMATCH) {
        return 12;
    }

    /* 5. Sequence guard: out-of-order, duplicate, and u32 wraparound (T02) */
    tf_seq_guard_t seq_guard;
    tf_seq_guard_init(&seq_guard, 0x01020304u, TF_SENDER_APP);
    if (!tf_seq_guard_accept(&seq_guard, 0x01020304u, TF_SENDER_APP, TF_MSG_RC_DATA, 0xFFFFFFFEu)) {
        return 13;
    }
    if (tf_seq_guard_accept(&seq_guard, 0x01020304u, TF_SENDER_APP, TF_MSG_RC_DATA, 0xFFFFFFFEu)) {
        return 14;
    }
    if (!tf_seq_guard_accept(&seq_guard, 0x01020304u, TF_SENDER_APP, TF_MSG_RC_DATA, 0x00000001u)) {
        return 15;
    }
    if (tf_seq_guard_accept(&seq_guard, 0x01020304u, TF_SENDER_APP, TF_MSG_RC_DATA, 0xFFFFFFFFu)) {
        return 16;
    }

    /* 6. Session & Emergency latch guard (A04 / T05) */
    tf_session_guard_t sess_guard;
    tf_session_guard_init(&sess_guard);
    if (!tf_session_authorize(&sess_guard, 0x01020304u, TF_TRANSPORT_WIFI_UDP)) {
        return 17;
    }
    if (tf_session_allow_control_packet(&sess_guard, 0x01020304u, TF_SENDER_APP, TF_TRANSPORT_ESPNOW, TF_MSG_RC_DATA, 0u)) {
        return 18;
    }
    if (!tf_session_allow_control_packet(&sess_guard, 0x01020304u, TF_SENDER_APP, TF_TRANSPORT_WIFI_UDP, TF_MSG_EMERGENCY_STOP, 79u)) {
        return 19;
    }
    if (tf_session_allow_control_packet(&sess_guard, 0x01020304u, TF_SENDER_APP, TF_TRANSPORT_WIFI_UDP, TF_MSG_ACTION_EVENT, 78u)) {
        return 20;
    }
    if (!tf_session_allow_control_packet(&sess_guard, 0x01020304u, TF_SENDER_APP, TF_TRANSPORT_WIFI_UDP, TF_MSG_EMERGENCY_STOP, 79u)) {
        return 21;
    }
    tf_session_mark_emergency_forwarded(&sess_guard, 0x01020304u, 79u);
    if (tf_session_allow_control_packet(&sess_guard, 0x01020304u, TF_SENDER_APP, TF_TRANSPORT_WIFI_UDP, TF_MSG_EMERGENCY_STOP, 79u)) {
        return 22;
    }

    /* 7. USB CDC framing state machine: split 1B + 1B + partial + merged 2 frames (T04) */
    uint8_t usb_frame[2u + sizeof(k_golden_rc_min_frame)];
    size_t usb_frame_len = 0u;
    if (tf_usb_encode_frame(k_golden_rc_min_frame, sizeof(k_golden_rc_min_frame), usb_frame, sizeof(usb_frame), &usb_frame_len) != TF_OK) {
        return 23;
    }
    tf_usb_frame_decoder_t usb_dec;
    tf_usb_decoder_init(&usb_dec);
    uint32_t emitted = 0u;
    tf_usb_decoder_feed(&usb_dec, &usb_frame[0], 1u, 100u, record_usb_emit, &emitted);
    tf_usb_decoder_feed(&usb_dec, &usb_dec.len_lo + 1, 0u, 100u, record_usb_emit, &emitted);
    tf_usb_decoder_feed(&usb_dec, &usb_frame[1], 1u, 101u, record_usb_emit, &emitted);
    tf_usb_decoder_feed(&usb_dec, &usb_frame[2], 10u, 102u, record_usb_emit, &emitted);
    tf_usb_decoder_feed(&usb_dec, &usb_frame[12], usb_frame_len - 12u, 103u, record_usb_emit, &emitted);
    if (emitted != 1u) {
        return 24;
    }
    uint8_t merged[2u * sizeof(usb_frame)];
    memcpy(merged, usb_frame, usb_frame_len);
    memcpy(merged + usb_frame_len, usb_frame, usb_frame_len);
    tf_usb_decoder_feed(&usb_dec, merged, 2u * usb_frame_len, 110u, record_usb_emit, &emitted);
    if (emitted != 3u) {
        return 25;
    }

    /* 8. Air Router: M02 (MODE_EVENT deduplicates command but updates RC), M03 (atomic UART writes),
     * T06 (stale RC > 300ms expires and is never replayed), and A04 (Emergency preempts ARM/RC) */
    tf_air_router_t router;
    tf_air_router_init(&router, 300u);
    if (!tf_air_router_authorize_session(&router, 0x01020304u, TF_TRANSPORT_WIFI_UDP)) {
        return 26;
    }
    mock_uart_sink_t uart_sink;
    memset(&uart_sink, 0, sizeof(uart_sink));

    /* Ingest RC packet at t=100ms, let it expire at t=450ms (> 300ms stale threshold, T06) */
    if (tf_air_router_ingest_packet(&router, k_golden_rc_min_frame, sizeof(k_golden_rc_min_frame), TF_TRANSPORT_WIFI_UDP, 100u) != TF_OK) {
        return 27;
    }
    if (tf_air_router_uart_tx_step(&router, 450u, mock_uart_write, &uart_sink)) {
        return 28; /* Stale RC must NOT be written to UART */
    }
    if (router.counters.rc_stale_expirations != 1u || uart_sink.write_calls != 0u) {
        return 29;
    }

    /* Ingest MODE_EVENT at t=500ms -> writes 1 mode command frame (44B) then 1 RC frame (30B) atomically (M02, M03) */
    if (tf_air_router_ingest_packet(&router, k_golden_mode_althold_frame, sizeof(k_golden_mode_althold_frame), TF_TRANSPORT_WIFI_UDP, 500u) != TF_OK) {
        return 30;
    }
    if (!tf_air_router_uart_tx_step(&router, 505u, mock_uart_write, &uart_sink) || uart_sink.last_len != 44u) {
        return 31;
    }
    if (!tf_air_router_uart_tx_step(&router, 510u, mock_uart_write, &uart_sink) || uart_sink.last_len != 30u) {
        return 32;
    }
    /* Second step with no new RC must NOT replay old RC (T06) */
    if (tf_air_router_uart_tx_step(&router, 520u, mock_uart_write, &uart_sink)) {
        return 33;
    }

    /* A04: Queue an ARM action, then immediately ingest EMERGENCY_STOP before UART drains ->
     * ARM must be purged, EMERGENCY_STOP written to UART, and subsequent ARM rejected */
    tf_air_router_init(&router, 300u);
    (void)tf_air_router_authorize_session(&router, 0x01020304u, TF_TRANSPORT_WIFI_UDP);
    if (tf_air_router_ingest_packet(&router, k_golden_arm_action_frame, sizeof(k_golden_arm_action_frame), TF_TRANSPORT_WIFI_UDP, 600u) != TF_OK) {
        return 34;
    }
    if (tf_air_router_ingest_packet(&router, k_golden_emergency_stop_frame, sizeof(k_golden_emergency_stop_frame), TF_TRANSPORT_WIFI_UDP, 602u) != TF_OK) {
        return 35;
    }
    if (!tf_air_router_uart_tx_step(&router, 605u, mock_uart_write, &uart_sink) || uart_sink.last_len != 44u) {
        return 36;
    }
    /* No further frames in queue (ARM was purged by Emergency) */
    if (tf_air_router_uart_tx_step(&router, 606u, mock_uart_write, &uart_sink)) {
        return 37;
    }

    /* 9. Air Camera: OV3660 XIAO driver config validation, V01 (init failure leaves router working) and V05 (congestion drops video) */
    tf_ov3660_driver_config_t ov_cfg;
    tf_air_camera_build_xiao_ov3660_config(&ov_cfg);
    if (!tf_air_camera_validate_driver_config(&ov_cfg) || ov_cfg.pin_d6 != 11 || ov_cfg.pin_d6 == FC_UART_TX_GPIO) {
        return 38;
    }
    ov_cfg.pin_d6 = 43; /* Simulate accidental collision with UART1 TX GPIO43 -> must be rejected */
    if (tf_air_camera_validate_driver_config(&ov_cfg)) {
        return 38;
    }

    tf_air_camera_state_t cam;
    tf_camera_hw_probe_t bad_probe = { .psram_available = false, .sensor_pid = 0x0000u, .hardware_init_ok = false };
    if (tf_air_camera_init(&cam, &bad_probe) || cam.camera_ready || cam.init_failures != 1u) {
        return 38;
    }
    tf_camera_hw_probe_t ok_probe = { .psram_available = true, .sensor_pid = OV3660_EXPECTED_PID, .hardware_init_ok = true };
    if (!tf_air_camera_init(&cam, &ok_probe) || !cam.camera_ready) {
        return 39;
    }
    uint8_t sample_jpeg[6] = { 0xFFu, 0xD8u, 0xAAu, 0xBBu, 0xFFu, 0xD9u };
    uint32_t udp_video_sent = 0u;
    /* When control_congested=true, video frame is dropped immediately (V05) */
    if (tf_air_camera_send_jpeg_frame(&cam, 0x01020304u, 700u, sample_jpeg, sizeof(sample_jpeg), true, mock_video_udp_send, &udp_video_sent) != 0u) {
        return 40;
    }
    if (tf_air_camera_send_jpeg_frame(&cam, 0x01020304u, 720u, sample_jpeg, sizeof(sample_jpeg), false, mock_video_udp_send, &udp_video_sent) != 1u ||
        udp_video_sent != 1u) {
        return 41;
    }

    /* 10. Ground Bridge Router: P06 USB <-> ESP-NOW transparent forwarding and MAC check */
    const uint8_t air_mac[6] = { 0x24u, 0xECu, 0x4Au, 0x01u, 0x02u, 0x03u };
    tf_ground_bridge_t bridge;
    tf_ground_bridge_init(&bridge, air_mac);
    uint32_t espnow_tx_count = 0u;
    if (tf_ground_bridge_on_usb_rx(&bridge, usb_frame, usb_frame_len, 800u, mock_espnow_send, &espnow_tx_count) != 1u ||
        espnow_tx_count != 1u) {
        return 42;
    }

    /* 11. S3 Fresh-Boot Auto-Bind + Active Session Protection + Transport Handover + Telemetry Return */
    tf_air_router_t boot_router;
    tf_air_router_init(&boot_router, 300u);
    /* Without pre-authorizing, first valid phone packet auto-binds session 0x01020304 on WIFI_UDP */
    if (tf_air_router_ingest_packet(&boot_router, k_golden_rc_min_frame, sizeof(k_golden_rc_min_frame), TF_TRANSPORT_WIFI_UDP, 1000u) != TF_OK) {
        return 43;
    }
    /* While WIFI_UDP session is active (at t=1100ms, age=100ms <= 300ms), ESPNOW packet is rejected */
    if (tf_air_router_ingest_packet(&boot_router, k_golden_arm_action_frame, sizeof(k_golden_arm_action_frame), TF_TRANSPORT_ESPNOW, 1100u) == TF_OK) {
        return 44;
    }
    /* Once previous session is silent > 300ms (at t=1400ms, age=400ms > 300ms), ESPNOW handover succeeds */
    if (tf_air_router_ingest_packet(&boot_router, k_golden_arm_action_frame, sizeof(k_golden_arm_action_frame), TF_TRANSPORT_ESPNOW, 1400u) != TF_OK) {
        return 45;
    }
    /* Pack FC telemetry bytes on Air S3 -> forward via Ground Bridge ESP-NOW RX -> USB CDC TX */
    const uint8_t fc_hb_slice[4] = { 0x54u, 0x45u, 0x53u, 0x54u };
    uint8_t telem_tf[TF_MAX_CONTROL_FRAME_BYTES];
    size_t telem_tf_len = 0u;
    if (tf_air_router_pack_telemetry(&boot_router, fc_hb_slice, sizeof(fc_hb_slice), 1410u, telem_tf, sizeof(telem_tf), &telem_tf_len) != TF_OK) {
        return 46;
    }
    uint32_t usb_tx_count = 0u;
    if (!tf_ground_bridge_on_espnow_rx(&bridge, air_mac, telem_tf, telem_tf_len, mock_usb_tx_cb, &usb_tx_count) ||
        usb_tx_count != 1u) {
        return 47;
    }

    /* 12. S3 Read-Only Before Phone Takeoff + Multi-GCS Broadcast Telemetry from Boot + Auto-Relock */
    tf_air_router_t ro_router;
    tf_air_router_init(&ro_router, 300u);
    mock_uart_sink_t ro_sink;
    memset(&ro_sink, 0, sizeof(ro_sink));

    /* 12a. Immediately on boot (before any phone packet), S3 can pack telemetry for Phone + PC GCS broadcast */
    if (tf_air_router_pack_telemetry(&ro_router, fc_hb_slice, sizeof(fc_hb_slice), 50u, telem_tf, sizeof(telem_tf), &telem_tf_len) != TF_OK ||
        ro_router.control_tx_unlocked) {
        return 48;
    }

    /* 12b. Pure RC_DATA before phone takeoff/arming must NOT write any bytes to FC UART (Read-Only guard) */
    if (tf_air_router_ingest_packet(&ro_router, k_golden_rc_min_frame, sizeof(k_golden_rc_min_frame), TF_TRANSPORT_WIFI_UDP, 100u) != TF_OK) {
        return 49;
    }
    if (tf_air_router_uart_tx_step(&ro_router, 110u, mock_uart_write, &ro_sink) ||
        ro_sink.write_calls != 0u ||
        ro_router.counters.rc_readonly_drops != 1u ||
        ro_router.control_tx_unlocked) {
        return 50;
    }

    /* 12c. Phone sends ARM takeoff command (ACTION_EVENT) -> unlocks FC UART TX and forwards ARM (44B) */
    if (tf_air_router_ingest_packet(&ro_router, k_golden_arm_action_frame, sizeof(k_golden_arm_action_frame), TF_TRANSPORT_WIFI_UDP, 120u) != TF_OK ||
        !ro_router.control_tx_unlocked) {
        return 51;
    }
    if (!tf_air_router_uart_tx_step(&ro_router, 125u, mock_uart_write, &ro_sink) ||
        ro_sink.write_calls != 1u ||
        ro_sink.last_len != 44u) {
        return 52;
    }

    /* 12d. After link goes silent > 300ms (t=500ms), S3 automatically relocks to Read-Only mode */
    if (tf_air_router_uart_tx_step(&ro_router, 500u, mock_uart_write, &ro_sink) ||
        ro_router.control_tx_unlocked) {
        return 53;
    }

    return 0;
}

#ifndef TF_FREESTANDING_TEST
int main(void) {
    int rc = tf_run_c_contract_tests();
    if (rc == 0) {
        printf("C_CONTRACT_TESTS PASS\n");
    } else {
        printf("C_CONTRACT_TESTS FAIL code=%d\n", rc);
    }
    return rc;
}
#endif
