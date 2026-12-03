#include "air_camera.h"

#include <string.h>

void tf_air_camera_build_xiao_ov3660_config(tf_ov3660_driver_config_t *out_cfg) {
    if (out_cfg == NULL) {
        return;
    }
    memset(out_cfg, 0, sizeof(*out_cfg));
    out_cfg->pin_pwdn = -1;
    out_cfg->pin_reset = -1;
    out_cfg->pin_xclk = 10;
    out_cfg->pin_sccb_sda = 40;
    out_cfg->pin_sccb_scl = 39;
    out_cfg->pin_d7 = 48; /* Y9 */
    out_cfg->pin_d6 = 11; /* Y8 (internal camera D6, NOT UART TX GPIO43) */
    out_cfg->pin_d5 = 12; /* Y7 */
    out_cfg->pin_d4 = 14; /* Y6 */
    out_cfg->pin_d3 = 16; /* Y5 */
    out_cfg->pin_d2 = 18; /* Y4 */
    out_cfg->pin_d1 = 17; /* Y3 */
    out_cfg->pin_d0 = 15; /* Y2 */
    out_cfg->pin_vsync = 38;
    out_cfg->pin_href = 47;
    out_cfg->pin_pclk = 13;
    out_cfg->xclk_freq_hz = OV3660_XCLK_FREQ_HZ;
    out_cfg->jpeg_quality = OV3660_JPEG_QUALITY_DEFAULT;
    out_cfg->fb_count = OV3660_PSRAM_FB_COUNT;
    out_cfg->fb_in_psram = true;
    out_cfg->grab_latest = true;
    out_cfg->sensor_vflip = 1;
    out_cfg->sensor_brightness = 1;
    out_cfg->sensor_saturation = -2;
}

bool tf_air_camera_validate_driver_config(const tf_ov3660_driver_config_t *cfg) {
    if (cfg == NULL) {
        return false;
    }
    /* Ensure camera pins never collide with UART1 FC TX/RX (GPIO43/44) or USB PHY (GPIO19/20) */
    if (cfg->pin_xclk != 10 || cfg->pin_sccb_sda != 40 || cfg->pin_sccb_scl != 39 ||
        cfg->pin_d7 != 48 || cfg->pin_d6 != 11 || cfg->pin_d5 != 12 || cfg->pin_d4 != 14 ||
        cfg->pin_d3 != 16 || cfg->pin_d2 != 18 || cfg->pin_d1 != 17 || cfg->pin_d0 != 15 ||
        cfg->pin_vsync != 38 || cfg->pin_href != 47 || cfg->pin_pclk != 13) {
        return false;
    }
    if (cfg->xclk_freq_hz != OV3660_XCLK_FREQ_HZ || cfg->fb_count < 2U || !cfg->fb_in_psram || !cfg->grab_latest) {
        return false;
    }
    return true;
}

bool tf_air_camera_init(tf_air_camera_state_t *cam, const tf_camera_hw_probe_t *probe) {
    if (cam == NULL) {
        return false;
    }
    memset(cam, 0, sizeof(*cam));
    tf_air_camera_build_xiao_ov3660_config(&cam->driver_cfg);
    if (!tf_air_camera_validate_driver_config(&cam->driver_cfg) ||
        probe == NULL || !probe->hardware_init_ok ||
        !tf_is_supported_camera_pid(probe->sensor_pid)) {
        cam->camera_ready = false;
        cam->init_failures = 1U;
        return false;
    }
    cam->camera_ready = true;
    return true;
}

size_t tf_air_camera_send_jpeg_frame(
    tf_air_camera_state_t *cam,
    uint32_t session_id,
    uint32_t capture_mono_ms,
    const uint8_t *jpeg_bytes,
    uint32_t jpeg_len,
    bool control_congested,
    tf_udp_video_send_fn_t send_fn,
    void *user_ctx
) {
    if (cam == NULL || !cam->camera_ready || jpeg_bytes == NULL || jpeg_len < 4U || send_fn == NULL || session_id == 0U) {
        return 0U;
    }

    if (control_congested) {
        cam->video_suspended_for_control = true;
        cam->frames_dropped_backpressure++;
        return 0U;
    }
    cam->video_suspended_for_control = false;

    if (jpeg_bytes[0] != 0xFFU || jpeg_bytes[1] != 0xD8U ||
        jpeg_bytes[jpeg_len - 2U] != 0xFFU || jpeg_bytes[jpeg_len - 1U] != 0xD9U) {
        return 0U;
    }

    uint32_t chunk_count_u32 = (jpeg_len + (uint32_t)TF_MAX_VIDEO_SLICE_BYTES - 1U) / (uint32_t)TF_MAX_VIDEO_SLICE_BYTES;
    if (chunk_count_u32 == 0U || chunk_count_u32 > 1024U) {
        return 0U;
    }
    uint16_t chunk_count = (uint16_t)chunk_count_u32;

    cam->next_frame_id++;
    uint32_t frame_id = cam->next_frame_id;
    cam->frames_captured++;

    uint8_t payload_buf[TF_MAX_VIDEO_PAYLOAD_BYTES];
    uint8_t datagram_buf[TF_MAX_VIDEO_FRAME_BYTES];
    size_t sent_chunks = 0U;

    for (uint16_t idx = 0U; idx < chunk_count; ++idx) {
        uint32_t offset = (uint32_t)idx * (uint32_t)TF_MAX_VIDEO_SLICE_BYTES;
        uint32_t remaining = jpeg_len - offset;
        uint16_t slice_len = (remaining > (uint32_t)TF_MAX_VIDEO_SLICE_BYTES)
                                 ? (uint16_t)TF_MAX_VIDEO_SLICE_BYTES
                                 : (uint16_t)remaining;

        tf_write_u32_le(&payload_buf[0], frame_id);
        tf_write_u16_le(&payload_buf[4], idx);
        tf_write_u16_le(&payload_buf[6], chunk_count);
        tf_write_u32_le(&payload_buf[8], jpeg_len);
        tf_write_u32_le(&payload_buf[12], capture_mono_ms);
        memcpy(&payload_buf[TF_VIDEO_HEADER_BYTES], &jpeg_bytes[offset], slice_len);

        cam->next_video_seq++;
        size_t datagram_len = 0U;
        tf_status_t st = tf_frame_encode(
            TF_MSG_VIDEO_FRAME_CHUNK,
            0U,
            TF_SENDER_AIR,
            cam->next_video_seq,
            session_id,
            capture_mono_ms,
            payload_buf,
            (uint16_t)(TF_VIDEO_HEADER_BYTES + slice_len),
            datagram_buf,
            sizeof(datagram_buf),
            &datagram_len
        );
        if (st != TF_OK) {
            break;
        }
        if (!send_fn(datagram_buf, datagram_len, user_ctx)) {
            cam->frames_dropped_backpressure++;
            break;
        }
        cam->chunks_emitted++;
        sent_chunks++;
    }

    return sent_chunks;
}
