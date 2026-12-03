/**
 * SparkNavi Blue2 (TELEM2 / SERIAL2) <-UART-> Seeed XIAO ESP32-S3 Sense (Antenna-Less Vision Engine)
 *
 * Pure Onboard Downward ArUco Precision Landing + 3D Indoor Positioning Co-Processor:
 *   1. RF Completely Disabled (WiFi_OFF + btStop): Safe for antenna-less XIAO S3 Sense, saves ~120mA, zero RF heat.
 *   2. Nested Dual-Scale ArUco 4x4 Detection (25~35 FPS @ QVGA 320x240 Grayscale):
 *      - Inner ID 37 (0.044m / 4.4cm) priority for <0.40m precision touchdown
 *      - Outer ID 27 (0.390m / 39.0cm) for 0.35m ~ 4.5m acquisition & indoor hover/landing
 *   3. Attitude-Decoupled 3D Pose + Virtual Magnetic Anchor Filter ([DEC-005], [DEC-006], [DEC-009], [DEC-010]):
 *      - Uses live FC ATTITUDE (Roll/Pitch/Yaw) from TELEM2 to eliminate tilt-induced false horizontal shifts
 *      - Camera-to-CoG offset compensation + directional coherence check + multi-stage nested handover
 *   4. Dual MAVLink Output to BLUE FC TELEM2:
 *      - LANDING_TARGET (#149, MAV_FRAME_BODY_FRD): ArduPilot Precision Loiter & Precision Land (PLND_TYPE=1)
 *        with verified ArduPilot polarity: angle_x = atan2(+right, down), angle_y = atan2(-fwd, down)
 *      - VISION_POSITION_ESTIMATE (#102): 3D indoor position relative to tag frame (for VISO_TYPE=1 / EKF3 ExternalNav)
 *      - NAMED_VALUE_FLOAT (ARU_ID, ARU_X, ARU_Y, ARU_Z, ARU_FPS): Live visibility in Mission Planner Status tab via TELEM1!
 *   5. Smart Passive UART Auto-Lock (57600 / 115200 / 921600 + normal/swapped D6/D7 pins, persisted in NVS).
 */

#include <Arduino.h>
#include <Preferences.h>
#include "esp_camera.h"
#include "img_converters.h"
#include <cmath>
#include <cstring>
#include <algorithm>

#include "mavlink_types.h"
#include "ardupilotmega/mavlink.h"

namespace {

constexpr int LED_PIN = 21; // Active LOW on Seeed XIAO ESP32-S3

// Seeed Studio XIAO ESP32-S3 Sense Camera Ribbon Pinout (LOCKED)
constexpr int CAM_PIN_PWDN  = -1;
constexpr int CAM_PIN_RESET = -1;
constexpr int CAM_PIN_XCLK  = 10;
constexpr int CAM_PIN_SIOD  = 40;
constexpr int CAM_PIN_SIOC  = 39;
constexpr int CAM_PIN_D7    = 48;
constexpr int CAM_PIN_D6    = 11;
constexpr int CAM_PIN_D5    = 12;
constexpr int CAM_PIN_D4    = 14;
constexpr int CAM_PIN_D3    = 16;
constexpr int CAM_PIN_D2    = 18;
constexpr int CAM_PIN_D1    = 17;
constexpr int CAM_PIN_D0    = 15;
constexpr int CAM_PIN_VSYNC = 38;
constexpr int CAM_PIN_HREF  = 47;
constexpr int CAM_PIN_PCLK  = 13;

// Image resolution & default QVGA intrinsics (320x240)
constexpr int IMG_W = 320;
constexpr int IMG_H = 240;
constexpr float DEFAULT_FX = 265.0f;
constexpr float DEFAULT_FY = 265.0f;
constexpr float DEFAULT_CX = 160.0f;
constexpr float DEFAULT_CY = 120.0f;

// Measured physical marker edge lengths (meters) per [DEC-003]
constexpr int TAG_OUTER_ID = 27;
constexpr int TAG_INNER_ID = 37;
constexpr float DEFAULT_TAG27_SIZE_M = 0.390f; // 39.0 cm outer marker
constexpr float DEFAULT_TAG37_SIZE_M = 0.044f; // 4.4 cm nested inner marker

// Verified 4-rotation (0, 90, 180, 270 deg CW) 16-bit 4x4 bitmasks ([DEC-005] + aruco27_test.png verified)
constexpr uint16_t ARUCO27_MASKS[4] = {0xA554, 0x1E16, 0x2AA5, 0x6878};
constexpr uint16_t ARUCO37_MASKS[4] = {0x04FF, 0xCECC, 0xFF20, 0x3373};

// Detector constants ([DEC-005] & [DEC-006] low-altitude expansion)
constexpr int MAX_CONTOUR_STEPS = 1280;
constexpr int MAX_CANDIDATES = 32;
constexpr int MIN_BOX_PX = 8;
constexpr int MAX_BOX_PX = 228;

// MAVLink component identity (Companion Vision Processor — never collides with Autopilot COMPID=1)
constexpr uint8_t VISION_COMP_ID = MAV_COMP_ID_ONBOARD_COMPUTER; // 191

struct UartProfile {
    int tx_pin;
    int rx_pin;
    uint32_t baud;
    const char *label;
};

static const UartProfile kScanProfiles[] = {
    {43, 44, 57600,  "D6(GPIO43 TX)->TELEM2_RX, D7(GPIO44 RX)<-TELEM2_TX @ 57600"},
    {44, 43, 57600,  "D7(GPIO44 TX)->TELEM2_RX, D6(GPIO43 RX)<-TELEM2_TX @ 57600 [Swapped]"},
    {43, 44, 115200, "D6(GPIO43 TX)->TELEM2_RX, D7(GPIO44 RX)<-TELEM2_TX @ 115200"},
    {44, 43, 115200, "D7(GPIO44 TX)->TELEM2_RX, D6(GPIO43 RX)<-TELEM2_TX @ 115200 [Swapped]"},
    {43, 44, 921600, "D6(GPIO43 TX)->TELEM2_RX, D7(GPIO44 RX)<-TELEM2_TX @ 921600"},
    {44, 43, 921600, "D7(GPIO44 TX)->TELEM2_RX, D6(GPIO43 RX)<-TELEM2_TX @ 921600 [Swapped]"},
};
constexpr size_t NUM_SCAN_PROFILES = sizeof(kScanProfiles) / sizeof(kScanProfiles[0]);

struct Point2f {
    float x;
    float y;
};

struct TagDetection {
    bool valid = false;
    int id = -1;
    int rotation = 0; // 0..3 (90 deg CW steps)
    int hamming = 0;
    Point2f corners[4]; // TL, TR, BR, BL in marker-aligned order
    Point2f center;
    float perim_px = 0.0f;
};

struct FcState {
    bool locked = false;
    bool connected = false;
    uint8_t sysid = 1;
    uint8_t compid = 1;
    uint8_t custom_mode = 0;
    bool armed = false;
    uint32_t last_rx_ms = 0;
    float roll_rad = 0.0f;
    float pitch_rad = 0.0f;
    float yaw_rad = 0.0f;
    bool att_valid = false;
    uint32_t rx_pkts = 0;
    uint32_t tx_pkts = 0;
    char banner_last[52] = "";
};

struct __attribute__((packed)) UsbStreamHeader {
    uint8_t  magic[4];       // 0xFF, 0xAA, 0x55, 0xFE
    uint32_t jpeg_len;
    uint32_t frame_seq;
    uint16_t sensor_pid;
    uint8_t  fc_connected;
    uint8_t  fc_locked;
    uint8_t  tx_gpio;
    uint8_t  rx_gpio;
    uint32_t uart_baud;
    uint8_t  fc_sysid;
    uint8_t  fc_armed;
    uint8_t  fc_custom_mode;
    int8_t   tag_id;
    float    fwd_m;
    float    right_m;
    float    down_m;
    float    vision_fps;
    uint32_t fc_rx_pkts;
    uint32_t fc_tx_pkts;
    int16_t  corners_px[8];
};

struct AnchorState {
    bool initialized = false;
    int active_id = -1;
    int id37_streak = 0;
    int id37_miss = 0;
    float body_fwd_m = 0.0f;
    float body_right_m = 0.0f;
    float body_down_m = 0.0f;
    float tag_yaw_rad = 0.0f;
    uint32_t last_valid_ms = 0;
};

HardwareSerial SerialFC(1);
Preferences prefs;

FcState g_fc;
AnchorState g_anchor;

// Static SRAM buffers (zero heap fragmentation in vision loop)
uint8_t g_visited[(IMG_W * IMG_H) / 8];
int16_t g_contour_x[MAX_CONTOUR_STEPS];
int16_t g_contour_y[MAX_CONTOUR_STEPS];

bool g_camera_ok = false;
uint16_t g_sensor_pid = 0;
bool g_has_roi = false;
int g_roi_cx = IMG_W / 2;
int g_roi_cy = IMG_H / 2;
int g_roi_r = 64;

// Configurable vision parameters (stored in NVS)
float g_cam_yaw_deg = 90.0f;        // Camera mount yaw relative to aircraft nose (+X Forward)
float g_cog_offset_x_m = 0.0f;      // Camera offset from CoG along body +X (m)
float g_cog_offset_y_m = -0.05f;    // Camera offset from CoG along body +Y (m) ([DEC-009])
float g_tag27_size_m = DEFAULT_TAG27_SIZE_M;
float g_tag37_size_m = DEFAULT_TAG37_SIZE_M;
bool g_enable_viso = true;          // Emit VISION_POSITION_ESTIMATE (#102) alongside LANDING_TARGET (#149)
uint32_t g_cfg_baud = 0;            // 0 = AUTO

int g_active_tx_pin = 43;
int g_active_rx_pin = 44;
uint32_t g_active_baud = 57600;
size_t g_scan_idx = 0;
uint32_t g_last_scan_ms = 0;
uint32_t g_last_hb_ms = 0;
uint32_t g_last_nvf_ms = 0;
uint32_t g_last_log_ms = 0;
uint32_t g_usb_stream_until_ms = 0;
uint32_t g_last_usb_jpg_ms = 0;
uint32_t g_usb_frame_seq = 0;
bool g_ping_probe_active = false;

uint32_t g_frames_window = 0;
uint32_t g_hits_window = 0;
float g_fps = 0.0f;
float g_hit_rate_hz = 0.0f;

mavlink_message_t g_rx_msg;
mavlink_status_t g_rx_status;

void usbLogPrintf(const char *fmt, ...) {
    // Suppress ASCII text logs while binary video viewer lease is active so binary framing stays pure
    if (static_cast<int32_t>(g_usb_stream_until_ms - millis()) > 0) {
        return;
    }
    // Non-blocking USB write guard ([DEC-006])
    if (!Serial || Serial.availableForWrite() < 128) {
        return;
    }
    char buf[256];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    Serial.print(buf);
}

inline bool isVisited(int x, int y) {
    const int idx = y * IMG_W + x;
    return (g_visited[idx >> 3] & (1U << (idx & 7))) != 0;
}

inline void setVisited(int x, int y) {
    const int idx = y * IMG_W + x;
    g_visited[idx >> 3] |= static_cast<uint8_t>(1U << (idx & 7));
}

int popcount16(uint16_t v) {
    v = v - ((v >> 1) & 0x5555U);
    v = (v & 0x3333U) + ((v >> 2) & 0x3333U);
    return (((v + (v >> 4)) & 0x0F0FU) * 0x0101U) >> 8;
}

uint8_t sampleBilinear(const uint8_t *img, float fx, float fy) {
    int x0 = static_cast<int>(fx);
    int y0 = static_cast<int>(fy);
    x0 = std::max(0, std::min(IMG_W - 2, x0));
    y0 = std::max(0, std::min(IMG_H - 2, y0));
    const float dx = std::max(0.0f, std::min(1.0f, fx - static_cast<float>(x0)));
    const float dy = std::max(0.0f, std::min(1.0f, fy - static_cast<float>(y0)));

    const uint8_t p00 = img[y0 * IMG_W + x0];
    const uint8_t p10 = img[y0 * IMG_W + x0 + 1];
    const uint8_t p01 = img[(y0 + 1) * IMG_W + x0];
    const uint8_t p11 = img[(y0 + 1) * IMG_W + x0 + 1];

    const float top = p00 + dx * (p10 - p00);
    const float bot = p01 + dx * (p11 - p01);
    return static_cast<uint8_t>(top + dy * (bot - top) + 0.5f);
}

bool decodeCandidateQuad(const uint8_t *img, const Point2f q[4], TagDetection &out) {
    // q[0..3] in clockwise image order: TL, TR, BR, BL
    // Sample 6x6 ArUco grid via bilinear quad interpolation
    uint8_t cells[6][6];
    uint32_t border_sum = 0;
    uint8_t min_val = 255;
    uint8_t max_val = 0;

    for (int r = 0; r < 6; ++r) {
        const float v = (static_cast<float>(r) + 0.5f) / 6.0f;
        for (int c = 0; c < 6; ++c) {
            const float u = (static_cast<float>(c) + 0.5f) / 6.0f;
            const float px = (1.0f - u) * (1.0f - v) * q[0].x +
                             u * (1.0f - v) * q[1].x +
                             u * v * q[2].x +
                             (1.0f - u) * v * q[3].x;
            const float py = (1.0f - u) * (1.0f - v) * q[0].y +
                             u * (1.0f - v) * q[1].y +
                             u * v * q[2].y +
                             (1.0f - u) * v * q[3].y;
            if (px < 1.0f || px >= IMG_W - 2.0f || py < 1.0f || py >= IMG_H - 2.0f) {
                return false;
            }
            const uint8_t lum = sampleBilinear(img, px, py);
            cells[r][c] = lum;
            if (lum < min_val) min_val = lum;
            if (lum > max_val) max_val = lum;
            if (r == 0 || r == 5 || c == 0 || c == 5) {
                border_sum += lum;
            }
        }
    }

    // Require sufficient local contrast inside quad
    if (static_cast<int>(max_val) - static_cast<int>(min_val) < 28) {
        return false;
    }
    const int thresh = (static_cast<int>(min_val) + static_cast<int>(max_val)) / 2;

    // Verify 20 outer border cells are dark (allow at most 2 noisy border cells under glare)
    int bright_border = 0;
    for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 6; ++c) {
            if (r == 0 || r == 5 || c == 0 || c == 5) {
                if (cells[r][c] > thresh) {
                    ++bright_border;
                }
            }
        }
    }
    if (bright_border > 2 || (border_sum / 20U) > static_cast<uint32_t>(thresh)) {
        return false;
    }

    // Extract 16-bit 4x4 inner payload
    uint16_t bits = 0;
    for (int r = 1; r <= 4; ++r) {
        for (int c = 1; c <= 4; ++c) {
            bits = static_cast<uint16_t>((bits << 1) | (cells[r][c] > thresh ? 1U : 0U));
        }
    }
    if (bits == 0x0000U || bits == 0xFFFFU) {
        return false;
    }

    // Match Priority 1: Inner ID 37, Priority 2: Outer ID 27 (Hamming <= 1)
    int matched_id = -1;
    int matched_rot = 0;
    int best_dist = 99;

    for (int rot = 0; rot < 4; ++rot) {
        int d37 = popcount16(static_cast<uint16_t>(bits ^ ARUCO37_MASKS[rot]));
        if (d37 <= 1 && d37 < best_dist) {
            matched_id = TAG_INNER_ID;
            matched_rot = rot;
            best_dist = d37;
        }
    }
    if (matched_id < 0) {
        for (int rot = 0; rot < 4; ++rot) {
            int d27 = popcount16(static_cast<uint16_t>(bits ^ ARUCO27_MASKS[rot]));
            if (d27 <= 1 && d27 < best_dist) {
                matched_id = TAG_OUTER_ID;
                matched_rot = rot;
                best_dist = d27;
            }
        }
    }
    if (matched_id < 0) {
        return false;
    }

    // Rotate corners so out.corners[0..3] always correspond to canonical upright marker TL, TR, BR, BL
    for (int i = 0; i < 4; ++i) {
        out.corners[i] = q[(i + matched_rot) & 3];
    }
    out.center.x = 0.25f * (q[0].x + q[1].x + q[2].x + q[3].x);
    out.center.y = 0.25f * (q[0].y + q[1].y + q[2].y + q[3].y);

    float perim = 0.0f;
    for (int i = 0; i < 4; ++i) {
        const float dx = out.corners[(i + 1) & 3].x - out.corners[i].x;
        const float dy = out.corners[(i + 1) & 3].y - out.corners[i].y;
        const float edge = std::sqrt(dx * dx + dy * dy);
        if (edge < 5.0f) return false;
        perim += edge;
    }

    out.valid = true;
    out.id = matched_id;
    out.rotation = matched_rot;
    out.hamming = best_dist;
    out.perim_px = perim;
    return true;
}

bool traceAndFitQuad(const uint8_t *img, int sx, int sy, int thresh, Point2f out_q[4]) {
    // 8-connected clockwise Moore neighbor offsets
    static const int dx8[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    static const int dy8[8] = {0, 1, 1, 1, 0, -1, -1, -1};

    int cx = sx;
    int cy = sy;
    int backtrack = 4; // Came from left (west)
    int steps = 0;
    int min_x = cx, max_x = cx, min_y = cy, max_y = cy;

    while (steps < MAX_CONTOUR_STEPS) {
        g_contour_x[steps] = static_cast<int16_t>(cx);
        g_contour_y[steps] = static_cast<int16_t>(cy);
        setVisited(cx, cy);
        if (cx < min_x) min_x = cx;
        if (cx > max_x) max_x = cx;
        if (cy < min_y) min_y = cy;
        if (cy > max_y) max_y = cy;
        ++steps;

        int next_dir = -1;
        int start_dir = (backtrack + 1) & 7;
        for (int k = 0; k < 8; ++k) {
            int d = (start_dir + k) & 7;
            int nx = cx + dx8[d];
            int ny = cy + dy8[d];
            if (nx >= 1 && nx < IMG_W - 1 && ny >= 1 && ny < IMG_H - 1) {
                if (img[ny * IMG_W + nx] <= thresh) {
                    next_dir = d;
                    cx = nx;
                    cy = ny;
                    backtrack = (d + 4) & 7;
                    break;
                }
            }
        }
        if (next_dir < 0) {
            return false;
        }
        if (cx == sx && cy == sy && steps >= 24) {
            break;
        }
    }

    if (steps < 24 || steps >= MAX_CONTOUR_STEPS) {
        return false;
    }
    const int bw = max_x - min_x;
    const int bh = max_y - min_y;
    if (bw < MIN_BOX_PX || bh < MIN_BOX_PX || bw > MAX_BOX_PX || bh > MAX_BOX_PX) {
        return false;
    }
    if (bw > bh * 4 || bh > bw * 4) {
        return false;
    }

    // Unconstrained diagonal + orthogonal extremum quad fitting ([DEC-005]):
    // Step 1: Find two main diagonal opposite vertices maximizing distance from bbox center, then from v0
    const float bcx = 0.5f * (min_x + max_x);
    const float bcy = 0.5f * (min_y + max_y);

    int idx0 = 0;
    float max_d0 = -1.0f;
    for (int i = 0; i < steps; ++i) {
        const float dx = g_contour_x[i] - bcx;
        const float dy = g_contour_y[i] - bcy;
        const float d2 = dx * dx + dy * dy;
        if (d2 > max_d0) {
            max_d0 = d2;
            idx0 = i;
        }
    }

    int idx2 = 0;
    float max_d2 = -1.0f;
    for (int i = 0; i < steps; ++i) {
        const float dx = g_contour_x[i] - g_contour_x[idx0];
        const float dy = g_contour_y[i] - g_contour_y[idx0];
        const float d2 = dx * dx + dy * dy;
        if (d2 > max_d2) {
            max_d2 = d2;
            idx2 = i;
        }
    }

    // Step 2: Find the two vertices on either side maximizing signed perpendicular distance to line (v0 -> v2)
    const float vx = static_cast<float>(g_contour_x[idx2] - g_contour_x[idx0]);
    const float vy = static_cast<float>(g_contour_y[idx2] - g_contour_y[idx0]);
    int idx1 = -1;
    int idx3 = -1;
    float max_pos = 0.0f;
    float min_neg = 0.0f;

    for (int i = 0; i < steps; ++i) {
        const float px = static_cast<float>(g_contour_x[i] - g_contour_x[idx0]);
        const float py = static_cast<float>(g_contour_y[i] - g_contour_y[idx0]);
        const float cross = vx * py - vy * px;
        if (cross > max_pos) {
            max_pos = cross;
            idx1 = i;
        } else if (cross < min_neg) {
            min_neg = cross;
            idx3 = i;
        }
    }
    if (idx1 < 0 || idx3 < 0) {
        return false;
    }

    // Ensure clockwise screen order (x right, y down => positive shoelace area for TL->TR->BR->BL)
    Point2f pts[4] = {
        {static_cast<float>(g_contour_x[idx0]), static_cast<float>(g_contour_y[idx0])},
        {static_cast<float>(g_contour_x[idx1]), static_cast<float>(g_contour_y[idx1])},
        {static_cast<float>(g_contour_x[idx2]), static_cast<float>(g_contour_y[idx2])},
        {static_cast<float>(g_contour_x[idx3]), static_cast<float>(g_contour_y[idx3])},
    };

    float signed_area2 = 0.0f;
    for (int i = 0; i < 4; ++i) {
        const Point2f &a = pts[i];
        const Point2f &b = pts[(i + 1) & 3];
        signed_area2 += (a.x * b.y - b.x * a.y);
    }
    if (std::fabs(signed_area2) < 120.0f) {
        return false;
    }
    if (signed_area2 < 0.0f) {
        std::swap(pts[1], pts[3]);
    }

    // Rotate starting corner so pts[0] is closest to top-left (smallest x + y)
    int tl_idx = 0;
    float best_sum = pts[0].x + pts[0].y;
    for (int i = 1; i < 4; ++i) {
        float s = pts[i].x + pts[i].y;
        if (s < best_sum) {
            best_sum = s;
            tl_idx = i;
        }
    }
    for (int i = 0; i < 4; ++i) {
        out_q[i] = pts[(tl_idx + i) & 3];
    }
    return true;
}

bool scanRegion(
    const uint8_t *img,
    int x0, int y0, int x1, int y1,
    int &candidates_checked,
    TagDetection &best_id37,
    TagDetection &best_id27
) {
    x0 = std::max(2, x0);
    y0 = std::max(2, y0);
    x1 = std::min(IMG_W - 3, x1);
    y1 = std::min(IMG_H - 3, y1);

    for (int y = y0; y <= y1; y += 2) {
        // Dynamic 1D IIR scanline brightness tracker ([DEC-005])
        int local_avg = img[y * IMG_W + x0];
        bool prev_dark = false;

        for (int x = x0; x <= x1; ++x) {
            const int lum = img[y * IMG_W + x];
            local_avg = (local_avg * 15 + lum) >> 4;
            const int thresh = (local_avg * 3) >> 2; // 75% of adaptive local background
            const bool is_dark = (lum <= thresh) && (local_avg - lum >= 14);

            if (is_dark && !prev_dark && !isVisited(x, y)) {
                Point2f q[4];
                if (traceAndFitQuad(img, x, y, thresh + 6, q)) {
                    ++candidates_checked;
                    TagDetection det;
                    if (decodeCandidateQuad(img, q, det)) {
                        if (det.id == TAG_INNER_ID) {
                            best_id37 = det;
                            return true; // Inner tag has top priority
                        } else if (det.id == TAG_OUTER_ID) {
                            if (!best_id27.valid || det.perim_px > best_id27.perim_px) {
                                best_id27 = det;
                            }
                        }
                    }
                    if (candidates_checked >= MAX_CANDIDATES) {
                        return best_id37.valid || best_id27.valid;
                    }
                }
            }
            prev_dark = is_dark;
        }
    }
    return best_id37.valid || best_id27.valid;
}

void detectDualAruco(const uint8_t *img, TagDetection &out_id37, TagDetection &out_id27) {
    out_id37 = TagDetection{};
    out_id27 = TagDetection{};
    memset(g_visited, 0, sizeof(g_visited));
    int candidates = 0;

    // Pass 0: Fast temporal ROI scan with clean fallback ([DEC-006])
    if (g_has_roi) {
        const int pad = std::max(g_roi_r + 48, 64);
        if (scanRegion(img, g_roi_cx - pad, g_roi_cy - pad, g_roi_cx + pad, g_roi_cy + pad,
                       candidates, out_id37, out_id27)) {
            return;
        }
        // Clean g_visited reset so clipped low-altitude contours are not poisoned ([DEC-006])
        memset(g_visited, 0, sizeof(g_visited));
        candidates = 0;
    }

    // Pass 1: Full-frame scan
    scanRegion(img, 2, 2, IMG_W - 3, IMG_H - 3, candidates, out_id37, out_id27);
}

void estimatePoseBodyFrd(
    const TagDetection &det,
    float marker_size_m,
    float &out_fwd_m,
    float &out_right_m,
    float &out_down_m,
    float &out_tag_yaw_rad
) {
    // Average opposite edge lengths in pixels for robust focal-ratio depth Z
    const float avg_edge_px = std::max(4.0f, 0.25f * det.perim_px);
    const float z_cam_m = (marker_size_m * 0.5f * (DEFAULT_FX + DEFAULT_FY)) / avg_edge_px;

    // Camera optical frame: +Xc right, +Yc down, +Zc downward along optical axis
    const float x_cam_m = ((det.center.x - DEFAULT_CX) / DEFAULT_FX) * z_cam_m;
    const float y_cam_m = ((det.center.y - DEFAULT_CY) / DEFAULT_FY) * z_cam_m;

    // Rotate from camera image axes to aircraft Body FRD (+X Forward, +Y Right, +Z Down)
    // using configurable camera_mount_yaw_deg (default 90 deg per [DEC-009]: Body +X is Image Left, Body +Y is Image Top)
    const float yaw_rad = g_cam_yaw_deg * (static_cast<float>(M_PI) / 180.0f);
    const float cy = std::cos(yaw_rad);
    const float sy = std::sin(yaw_rad);
    float bx = cy * (-y_cam_m) + sy * (-x_cam_m);
    float by = -sy * (-y_cam_m) + cy * (-x_cam_m);
    float bz = z_cam_m;

    // Single camera-to-CoG offset compensation ([DEC-009])
    bx += g_cog_offset_x_m;
    by += g_cog_offset_y_m;

    // Attitude Roll/Pitch slant-range decoupling (if FC ATTITUDE is fresh)
    if (g_fc.att_valid) {
        const float cr = std::cos(g_fc.roll_rad);
        const float sr = std::sin(g_fc.roll_rad);
        const float cp = std::cos(g_fc.pitch_rad);
        const float sp = std::sin(g_fc.pitch_rad);

        // Project body vector into level horizontal frame (eliminates pendulum tilt coupling)
        const float lx = cp * bx + sp * sr * by + sp * cr * bz;
        const float ly = cr * by - sr * bz;
        const float lz = -sp * bx + cp * sr * by + cp * cr * bz;
        bx = lx;
        by = ly;
        bz = std::max(0.03f, lz);
    }

    // Marker top edge vector (TL -> TR) for relative indoor heading
    const float edx = det.corners[1].x - det.corners[0].x;
    const float edy = det.corners[1].y - det.corners[0].y;
    out_tag_yaw_rad = std::atan2(edy, edx) - yaw_rad;

    out_fwd_m = bx;
    out_right_m = by;
    out_down_m = std::max(0.03f, bz);
}

void applyUartProfile(int tx_pin, int rx_pin, uint32_t baud, const char *reason) {
    SerialFC.end();
    delay(15);
    SerialFC.setRxBufferSize(8192);
    SerialFC.setTxBufferSize(4096);
    SerialFC.begin(baud, SERIAL_8N1, rx_pin, tx_pin);
    g_active_tx_pin = tx_pin;
    g_active_rx_pin = rx_pin;
    g_active_baud = baud;
    memset(&g_rx_status, 0, sizeof(g_rx_status));
    usbLogPrintf("[TELEM2-VIS] UART1 -> TX=GPIO%d RX=GPIO%d @ %u (%s)\r\n",
                 tx_pin, rx_pin, static_cast<unsigned>(baud), reason);
}

void startConfiguredUart() {
    if (g_cfg_baud > 0) {
        g_fc.locked = true;
        applyUartProfile(g_active_tx_pin, g_active_rx_pin, g_cfg_baud, "Fixed NVS Config");
    } else {
        g_fc.locked = false;
        g_scan_idx = 0;
        g_last_scan_ms = millis();
        const int saved_tx = prefs.getInt("l_tx", kScanProfiles[0].tx_pin);
        const int saved_rx = prefs.getInt("l_rx", kScanProfiles[0].rx_pin);
        const uint32_t saved_baud = prefs.getUInt("l_baud", kScanProfiles[0].baud);
        applyUartProfile(saved_tx, saved_rx, saved_baud, "Last-Good / Default Candidate");
    }
}

void sendMavlinkToFc(const mavlink_message_t &msg) {
    if (!g_fc.locked) return;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    if (SerialFC.availableForWrite() >= static_cast<int>(len)) {
        SerialFC.write(buf, len);
        g_fc.tx_pkts++;
    }
}

void requestFcAttitudeStream() {
    mavlink_message_t msg;
    // Request EXTRA1 (ATTITUDE) at 15 Hz on TELEM2 for tilt-compensation
    mavlink_msg_request_data_stream_pack(
        g_fc.sysid, VISION_COMP_ID, &msg,
        g_fc.sysid, MAV_COMP_ID_AUTOPILOT1,
        MAV_DATA_STREAM_EXTRA1, 15, 1
    );
    sendMavlinkToFc(msg);
}

void sendCompanionHeartbeat() {
    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack(
        g_fc.sysid, VISION_COMP_ID, &msg,
        MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID,
        0, 0, g_camera_ok ? MAV_STATE_ACTIVE : MAV_STATE_CRITICAL
    );
    sendMavlinkToFc(msg);
}

void sendNamedFloat(const char *name, float val, uint32_t now_ms) {
    mavlink_message_t msg;
    char key[10] = {0};
    strncpy(key, name, 9);
    mavlink_msg_named_value_float_pack(g_fc.sysid, VISION_COMP_ID, &msg, now_ms, key, val);
    sendMavlinkToFc(msg);
}

void sendLandingTargetAndViso(int tag_id, float fwd_m, float right_m, float down_m, float tag_yaw_rad, uint64_t now_us) {
    const float dist_m = std::sqrt(fwd_m * fwd_m + right_m * right_m + down_m * down_m);

    // CRITICAL ([DEC-009]): ArduPilot AC_PrecLand_Companion.cpp requires:
    //   angle_x = atan2f(+right_m, down_m)
    //   angle_y = atan2f(-fwd_m, down_m)
    const float angle_x = std::atan2(right_m, down_m);
    const float angle_y = std::atan2(-fwd_m, down_m);
    const float q_ident[4] = {1.0f, 0.0f, 0.0f, 0.0f};

    mavlink_message_t msg;
    mavlink_msg_landing_target_pack(
        g_fc.sysid,
        VISION_COMP_ID,
        &msg,
        now_us,
        static_cast<uint8_t>(tag_id),
        MAV_FRAME_BODY_FRD,
        angle_x,
        angle_y,
        dist_m,
        0.0f,
        0.0f,
        fwd_m,
        right_m,
        down_m,
        q_ident,
        LANDING_TARGET_TYPE_VISION_FIDUCIAL,
        1 // position_valid = 1
    );
    sendMavlinkToFc(msg);

    // Optional Indoor 3D Position relative to floor ArUco marker (drone position = -target_vector)
    if (g_enable_viso) {
        float cov[21] = {0};
        cov[0] = 0.0025f;  // x variance (5cm std)
        cov[6] = 0.0025f;  // y variance
        cov[11] = 0.0025f; // z variance
        cov[15] = 0.01f;   // roll
        cov[18] = 0.01f;   // pitch
        cov[20] = 0.02f;   // yaw
        mavlink_msg_vision_position_estimate_pack(
            g_fc.sysid,
            VISION_COMP_ID,
            &msg,
            now_us,
            -fwd_m,
            -right_m,
            -down_m,
            g_fc.roll_rad,
            g_fc.pitch_rad,
            tag_yaw_rad,
            cov,
            0
        );
        sendMavlinkToFc(msg);
    }
}

bool initCamera() {
    camera_config_t cfg = {};
    cfg.ledc_channel = LEDC_CHANNEL_0;
    cfg.ledc_timer = LEDC_TIMER_0;
    cfg.pin_d0 = CAM_PIN_D0;
    cfg.pin_d1 = CAM_PIN_D1;
    cfg.pin_d2 = CAM_PIN_D2;
    cfg.pin_d3 = CAM_PIN_D3;
    cfg.pin_d4 = CAM_PIN_D4;
    cfg.pin_d5 = CAM_PIN_D5;
    cfg.pin_d6 = CAM_PIN_D6;
    cfg.pin_d7 = CAM_PIN_D7;
    cfg.pin_xclk = CAM_PIN_XCLK;
    cfg.pin_sccb_sda = CAM_PIN_SIOD;
    cfg.pin_sccb_scl = CAM_PIN_SIOC;
    cfg.pin_vsync = CAM_PIN_VSYNC;
    cfg.pin_href = CAM_PIN_HREF;
    cfg.pin_pclk = CAM_PIN_PCLK;
    cfg.pin_pwdn = CAM_PIN_PWDN;
    cfg.pin_reset = CAM_PIN_RESET;
    cfg.xclk_freq_hz = 20000000;
    cfg.pixel_format = PIXFORMAT_GRAYSCALE;
    cfg.frame_size = FRAMESIZE_QVGA; // 320x240 for high-FPS nested ID27+ID37 detection
    cfg.jpeg_quality = 12;
    cfg.fb_count = psramFound() ? 2 : 1;
    cfg.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
    cfg.grab_mode = CAMERA_GRAB_LATEST;

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        (void)esp_camera_deinit();
        cfg.xclk_freq_hz = 10000000;
        err = esp_camera_init(&cfg);
    }
    if (err != ESP_OK) {
        usbLogPrintf("[TELEM2-VIS] Camera init failed: 0x%X\r\n", static_cast<unsigned>(err));
        return false;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        g_sensor_pid = s->id.PID;
        s->set_hmirror(s, 0);
        s->set_vflip(s, 0);
    }
    usbLogPrintf("[TELEM2-VIS] Camera Ready! PID=0x%04X (320x240 Grayscale, PSRAM=%d)\r\n",
                 static_cast<unsigned>(g_sensor_pid), psramFound() ? 1 : 0);
    return true;
}

void pollFcUart(uint32_t now_ms) {
    while (SerialFC.available() > 0) {
        const int c = SerialFC.read();
        if (c < 0) break;
        if (mavlink_parse_char(MAVLINK_COMM_0, static_cast<uint8_t>(c), &g_rx_msg, &g_rx_status)) {
            if (!g_fc.locked) {
                g_fc.locked = true;
                prefs.putInt("l_tx", g_active_tx_pin);
                prefs.putInt("l_rx", g_active_rx_pin);
                prefs.putUInt("l_baud", g_active_baud);
                usbLogPrintf("[TELEM2-VIS] >>> LOCKED onto BLUE TELEM2! TX=GPIO%d RX=GPIO%d @ %u (SYS=%u) <<<\r\n",
                             g_active_tx_pin, g_active_rx_pin, static_cast<unsigned>(g_active_baud), g_rx_msg.sysid);
                requestFcAttitudeStream();
            }
            g_fc.connected = true;
            g_fc.last_rx_ms = now_ms;
            g_fc.rx_pkts++;
            if (g_rx_msg.compid == MAV_COMP_ID_AUTOPILOT1) {
                g_fc.sysid = g_rx_msg.sysid;
                if (g_rx_msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                    mavlink_heartbeat_t hb;
                    mavlink_msg_heartbeat_decode(&g_rx_msg, &hb);
                    g_fc.custom_mode = static_cast<uint8_t>(hb.custom_mode & 0xFFU);
                    g_fc.armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
                } else if (g_rx_msg.msgid == MAVLINK_MSG_ID_ATTITUDE) {
                    mavlink_attitude_t att;
                    mavlink_msg_attitude_decode(&g_rx_msg, &att);
                    g_fc.roll_rad = att.roll;
                    g_fc.pitch_rad = att.pitch;
                    g_fc.yaw_rad = att.yaw;
                    g_fc.att_valid = true;
                } else if (g_rx_msg.msgid == MAVLINK_MSG_ID_STATUSTEXT) {
                    mavlink_statustext_t st;
                    mavlink_msg_statustext_decode(&g_rx_msg, &st);
                    memcpy(g_fc.banner_last, st.text, 50);
                    g_fc.banner_last[50] = '\0';
                    usbLogPrintf("[TELEM2-VIS] FC STATUSTEXT: %s\r\n", g_fc.banner_last);
                } else if (g_rx_msg.msgid == MAVLINK_MSG_ID_PARAM_VALUE && g_ping_probe_active) {
                    g_ping_probe_active = false;
                    mavlink_param_value_t pv;
                    mavlink_msg_param_value_decode(&g_rx_msg, &pv);
                    char pid[17];
                    memcpy(pid, pv.param_id, 16);
                    pid[16] = '\0';
                    usbLogPrintf("[TELEM2-VIS] >>> BI-DIRECTIONAL TELEM2 VERIFIED! FC replied %s = %.2f (%u params) <<<\r\n",
                                 pid, pv.param_value, pv.param_count);
                }
            }
        }
    }
}

void pollUsbCli() {
    static char line_buf[96];
    static size_t len = 0;
    while (Serial.available() > 0) {
        int c = Serial.read();
        if (c < 0) break;
        if (c == '\r' || c == '\n') {
            if (len == 0) continue;
            line_buf[len] = '\0';
            len = 0;
            String cmd(line_buf);
            cmd.trim();
            if (cmd.equalsIgnoreCase("VIEW")) {
                // Renew 3-second wired USB video streaming lease
                g_usb_stream_until_ms = millis() + 3000U;
            } else if (cmd.equalsIgnoreCase("STOPVIEW")) {
                g_usb_stream_until_ms = 0;
            } else if (cmd.equalsIgnoreCase("PINGFC")) {
                g_ping_probe_active = true;
                mavlink_message_t m;
                const uint8_t tsys = g_fc.sysid ? g_fc.sysid : 1;
                mavlink_msg_param_request_read_pack(
                    tsys, VISION_COMP_ID, &m,
                    tsys, MAV_COMP_ID_AUTOPILOT1, "SERIAL2_BAUD", -1
                );
                sendMavlinkToFc(m);
                mavlink_msg_command_long_pack(
                    tsys, VISION_COMP_ID, &m,
                    tsys, MAV_COMP_ID_AUTOPILOT1,
                    42428, 0, 0, 0, 0, 0, 0, 0, 0
                );
                sendMavlinkToFc(m);
                usbLogPrintf("[TELEM2-VIS] Sent bi-directional TX probe (SERIAL2_BAUD + BANNER) -> BLUE TELEM2!\r\n");
            } else if (cmd.equalsIgnoreCase("STATUS")) {
                usbLogPrintf("[TELEM2-VIS] Cam=%s(0x%04X) FPS=%.1f Hit=%.1fHz | FC=%s(TX=%d RX=%d @%u) | Tag=%d Pos=(%+.2f,%+.2f,%.2fm) | YawMount=%.1f VISO=%d\r\n",
                             g_camera_ok ? "OK" : "ERR", static_cast<unsigned>(g_sensor_pid), g_fps, g_hit_rate_hz,
                             g_fc.connected ? "OK" : "WAIT", g_active_tx_pin, g_active_rx_pin, static_cast<unsigned>(g_active_baud),
                             g_anchor.active_id, g_anchor.body_fwd_m, g_anchor.body_right_m, g_anchor.body_down_m,
                             g_cam_yaw_deg, g_enable_viso ? 1 : 0);
            } else if (cmd.startsWith("YAW ")) {
                g_cam_yaw_deg = cmd.substring(4).toFloat();
                prefs.putFloat("cam_yaw", g_cam_yaw_deg);
                usbLogPrintf("[TELEM2-VIS] Saved camera_mount_yaw_deg = %.1f\r\n", g_cam_yaw_deg);
            } else if (cmd.startsWith("TAG27 ")) {
                float sz = cmd.substring(6).toFloat();
                if (sz > 0.02f && sz < 2.0f) {
                    g_tag27_size_m = sz;
                    prefs.putFloat("t27_sz", g_tag27_size_m);
                    usbLogPrintf("[TELEM2-VIS] Saved ID27 size = %.3f m\r\n", g_tag27_size_m);
                }
            } else if (cmd.startsWith("VISO ")) {
                g_enable_viso = (cmd.substring(5).toInt() != 0);
                prefs.putBool("viso", g_enable_viso);
                usbLogPrintf("[TELEM2-VIS] VISION_POSITION_ESTIMATE = %s\r\n", g_enable_viso ? "ON" : "OFF");
            } else if (cmd.equalsIgnoreCase("BAUD AUTO")) {
                g_cfg_baud = 0;
                prefs.putUInt("baud", 0);
                startConfiguredUart();
            }
        } else if (len + 1 < sizeof(line_buf)) {
            line_buf[len++] = static_cast<char>(c);
        }
    }
}

void sendUsbWiredVideoFrame(camera_fb_t *fb, const TagDetection *chosen, uint32_t now_ms) {
    if (static_cast<int32_t>(g_usb_stream_until_ms - now_ms) <= 0) {
        return;
    }
    // Pace USB stream to ~15 FPS so onboard vision stays fast and USB TX never congests
    if (now_ms - g_last_usb_jpg_ms < 62U) {
        return;
    }
    if (!Serial || Serial.availableForWrite() < 256) {
        return;
    }

    uint8_t *jpg_buf = nullptr;
    size_t jpg_len = 0;
    if (!frame2jpg(fb, 68, &jpg_buf, &jpg_len) || jpg_buf == nullptr || jpg_len == 0) {
        if (jpg_buf) free(jpg_buf);
        return;
    }
    g_last_usb_jpg_ms = now_ms;

    const bool fresh = (now_ms - g_anchor.last_valid_ms <= 400U) && g_anchor.active_id > 0;
    UsbStreamHeader hdr = {};
    hdr.magic[0] = 0xFF;
    hdr.magic[1] = 0xAA;
    hdr.magic[2] = 0x55;
    hdr.magic[3] = 0xFE;
    hdr.jpeg_len = static_cast<uint32_t>(jpg_len);
    hdr.frame_seq = ++g_usb_frame_seq;
    hdr.sensor_pid = g_sensor_pid;
    hdr.fc_connected = g_fc.connected ? 1 : 0;
    hdr.fc_locked = g_fc.locked ? 1 : 0;
    hdr.tx_gpio = static_cast<uint8_t>(g_active_tx_pin);
    hdr.rx_gpio = static_cast<uint8_t>(g_active_rx_pin);
    hdr.uart_baud = g_active_baud;
    hdr.fc_sysid = g_fc.sysid;
    hdr.fc_armed = g_fc.armed ? 1 : 0;
    hdr.fc_custom_mode = g_fc.custom_mode;
    hdr.tag_id = fresh ? static_cast<int8_t>(g_anchor.active_id) : 0;
    hdr.fwd_m = fresh ? g_anchor.body_fwd_m : 0.0f;
    hdr.right_m = fresh ? g_anchor.body_right_m : 0.0f;
    hdr.down_m = fresh ? g_anchor.body_down_m : 0.0f;
    hdr.vision_fps = g_fps;
    hdr.fc_rx_pkts = g_fc.rx_pkts;
    hdr.fc_tx_pkts = g_fc.tx_pkts;

    if (chosen && chosen->valid) {
        for (int i = 0; i < 4; ++i) {
            hdr.corners_px[i * 2]     = static_cast<int16_t>(chosen->corners[i].x + 0.5f);
            hdr.corners_px[i * 2 + 1] = static_cast<int16_t>(chosen->corners[i].y + 0.5f);
        }
    } else {
        for (int i = 0; i < 8; ++i) hdr.corners_px[i] = -1;
    }

    Serial.write(reinterpret_cast<const uint8_t *>(&hdr), sizeof(hdr));
    // Write JPEG in non-blocking slices with short timeout safety
    size_t sent = 0;
    const uint32_t t0 = millis();
    while (sent < jpg_len && (millis() - t0) < 35U) {
        int avail = Serial.availableForWrite();
        if (avail > 0) {
            size_t chunk = std::min(jpg_len - sent, static_cast<size_t>(avail));
            size_t w = Serial.write(jpg_buf + sent, chunk);
            sent += w;
        } else {
            delayMicroseconds(200);
        }
    }
    free(jpg_buf);
}

} // namespace

void setup() {
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    // 1. STRICT ZERO-RF SAFETY: WiFi driver is NOT even linked; disable BT immediately!
    btStop();

    // 2. Non-blocking USB Serial with 16KB TX buffer for smooth wired JPEG streaming ([DEC-006])
    Serial.setRxBufferSize(1024);
    Serial.setTxBufferSize(16384);
    Serial.setTxTimeoutMs(2);
    Serial.begin(115200);
    delay(150);

    prefs.begin("blue_vis2", false);
    g_cam_yaw_deg = prefs.getFloat("cam_yaw", 103.5f); // Calibrated decoupled yaw from [DEC-010]
    g_tag27_size_m = prefs.getFloat("t27_sz", DEFAULT_TAG27_SIZE_M);
    g_tag37_size_m = prefs.getFloat("t37_sz", DEFAULT_TAG37_SIZE_M);
    g_enable_viso = prefs.getBool("viso", true);
    g_cfg_baud = prefs.getUInt("baud", 0);

    usbLogPrintf("\r\n=== SparkNavi Blue2 TELEM2 Downward ArUco Vision Engine (RF OFF) ===\r\n");

    startConfiguredUart();
    g_camera_ok = initCamera();

    g_last_hb_ms = millis();
    g_last_nvf_ms = millis();
    g_last_log_ms = millis();
}

void loop() {
    const uint32_t now_ms = millis();
    const uint64_t now_us = esp_timer_get_time();

    // 1. Auto-scan TELEM2 pins/baud until first valid MAVLink frame from BLUE FC
    if (!g_fc.locked && g_cfg_baud == 0 && (now_ms - g_last_scan_ms >= 2200)) {
        g_last_scan_ms = now_ms;
        g_scan_idx = (g_scan_idx + 1) % NUM_SCAN_PROFILES;
        const UartProfile &p = kScanProfiles[g_scan_idx];
        applyUartProfile(p.tx_pin, p.rx_pin, p.baud, p.label);
    }

    // 2. Poll incoming FC MAVLink (HEARTBEAT + ATTITUDE)
    pollFcUart(now_ms);
    if (g_fc.connected && (now_ms - g_fc.last_rx_ms > 3000)) {
        g_fc.connected = false;
    }

    // 3. 1 Hz Companion Heartbeat to BLUE FC TELEM2
    if (now_ms - g_last_hb_ms >= 1000) {
        g_last_hb_ms = now_ms;
        sendCompanionHeartbeat();
    }

    // 4. Capture & Process Downward Frame
    if (g_camera_ok) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb && fb->buf && fb->len >= static_cast<size_t>(IMG_W * IMG_H)) {
            g_frames_window++;

            TagDetection det37, det27;
            detectDualAruco(fb->buf, det37, det27);

            // Multi-stage nested handover ([DEC-004]): ID 37 (inner 4.4cm) vs ID 27 (outer 39.0cm)
            const TagDetection *chosen = nullptr;
            float chosen_size_m = g_tag27_size_m;

            if (det37.valid) {
                g_anchor.id37_streak++;
                g_anchor.id37_miss = 0;
                if (g_anchor.id37_streak >= 2) {
                    chosen = &det37;
                    chosen_size_m = g_tag37_size_m;
                } else if (det27.valid) {
                    chosen = &det27;
                    chosen_size_m = g_tag27_size_m;
                } else {
                    chosen = &det37;
                    chosen_size_m = g_tag37_size_m;
                }
            } else {
                g_anchor.id37_miss++;
                if (g_anchor.id37_miss >= 3) {
                    g_anchor.id37_streak = 0;
                }
                if (det27.valid) {
                    chosen = &det27;
                    chosen_size_m = g_tag27_size_m;
                }
            }

            if (chosen && chosen->valid) {
                float fwd_m = 0.0f, right_m = 0.0f, down_m = 0.0f, tag_yaw = 0.0f;
                estimatePoseBodyFrd(*chosen, chosen_size_m, fwd_m, right_m, down_m, tag_yaw);

                // Update temporal ROI
                g_has_roi = true;
                g_roi_cx = static_cast<int>(chosen->center.x);
                g_roi_cy = static_cast<int>(chosen->center.y);
                g_roi_r = std::max(32, static_cast<int>(chosen->perim_px * 0.20f));

                // Virtual Magnetic Anchor anti-flip & EMA filter ([DEC-009] / temp_step4326)
                bool accept = true;
                if (g_anchor.initialized && (now_ms - g_anchor.last_valid_ms < 500) &&
                    g_anchor.active_id == chosen->id) {
                    const float n_old = std::hypot(g_anchor.body_fwd_m, g_anchor.body_right_m);
                    const float n_new = std::hypot(fwd_m, right_m);
                    if (n_old > 0.05f && n_new > 0.05f) {
                        const float dot = g_anchor.body_fwd_m * fwd_m + g_anchor.body_right_m * right_m;
                        if (dot < -0.25f * n_old * n_new) {
                            // Reject sudden >105-deg opposite flip outlier
                            accept = false;
                        }
                    }
                }

                if (accept) {
                    if (!g_anchor.initialized || (now_ms - g_anchor.last_valid_ms > 600)) {
                        g_anchor.body_fwd_m = fwd_m;
                        g_anchor.body_right_m = right_m;
                        g_anchor.body_down_m = down_m;
                        g_anchor.tag_yaw_rad = tag_yaw;
                        g_anchor.initialized = true;
                    } else {
                        constexpr float ALPHA = 0.45f;
                        g_anchor.body_fwd_m += ALPHA * (fwd_m - g_anchor.body_fwd_m);
                        g_anchor.body_right_m += ALPHA * (right_m - g_anchor.body_right_m);
                        g_anchor.body_down_m += ALPHA * (down_m - g_anchor.body_down_m);
                        g_anchor.tag_yaw_rad = tag_yaw;
                    }
                    g_anchor.active_id = chosen->id;
                    g_anchor.last_valid_ms = now_ms;
                    g_hits_window++;

                    sendLandingTargetAndViso(
                        g_anchor.active_id,
                        g_anchor.body_fwd_m,
                        g_anchor.body_right_m,
                        g_anchor.body_down_m,
                        g_anchor.tag_yaw_rad,
                        now_us
                    );
                    digitalWrite(LED_PIN, LOW); // Solid ON while tracking marker
                }
            } else {
                if (now_ms - g_anchor.last_valid_ms > 400) {
                    g_has_roi = false;
                    g_anchor.active_id = 0;
                    digitalWrite(LED_PIN, ((now_ms / 400U) & 1U) ? HIGH : LOW);
                }
            }

            // Stream wired JPEG + ArUco overlay + FC status to PC if USB viewer lease is active
            sendUsbWiredVideoFrame(fb, chosen, now_ms);
            esp_camera_fb_return(fb);
        } else if (fb) {
            esp_camera_fb_return(fb);
        }
    } else {
        delay(20);
    }

    // 5. 4 Hz NAMED_VALUE_FLOAT telemetry (visible live in Mission Planner Status tab over TELEM1!)
    if (g_fc.locked && (now_ms - g_last_nvf_ms >= 250)) {
        g_last_nvf_ms = now_ms;
        const bool fresh = (now_ms - g_anchor.last_valid_ms <= 400) && g_anchor.active_id > 0;
        sendNamedFloat("ARU_ID", fresh ? static_cast<float>(g_anchor.active_id) : 0.0f, now_ms);
        sendNamedFloat("ARU_FPS", g_fps, now_ms);
        if (fresh) {
            sendNamedFloat("ARU_X", g_anchor.body_fwd_m, now_ms);
            sendNamedFloat("ARU_Y", g_anchor.body_right_m, now_ms);
            sendNamedFloat("ARU_Z", g_anchor.body_down_m, now_ms);
        }
    }

    // 6. 1 Hz FPS calculation & USB status log
    if (now_ms - g_last_log_ms >= 1000) {
        const float dt_s = (now_ms - g_last_log_ms) * 0.001f;
        g_fps = g_frames_window / dt_s;
        g_hit_rate_hz = g_hits_window / dt_s;
        g_frames_window = 0;
        g_hits_window = 0;
        g_last_log_ms = now_ms;

        const bool fresh = (now_ms - g_anchor.last_valid_ms <= 500) && g_anchor.active_id > 0;
        usbLogPrintf("[TELEM2-VIS] Cam:%s FPS=%.1f Hit=%.1fHz | FC:%s(TX=%d RX=%d @%u) | Tag=%d Fwd=%+.2fm Right=%+.2fm Alt=%.2fm\r\n",
                     g_camera_ok ? "OK" : "ERR", g_fps, g_hit_rate_hz,
                     g_fc.connected ? "OK" : "SCAN", g_active_tx_pin, g_active_rx_pin, static_cast<unsigned>(g_active_baud),
                     fresh ? g_anchor.active_id : 0,
                     fresh ? g_anchor.body_fwd_m : 0.0f,
                     fresh ? g_anchor.body_right_m : 0.0f,
                     fresh ? g_anchor.body_down_m : 0.0f);
    }

    pollUsbCli();
}
