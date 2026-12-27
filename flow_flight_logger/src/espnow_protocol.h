#pragma once

#include <stdint.h>

namespace uwb_proto {

constexpr uint16_t kMagic = 0x5557; // "UW"
constexpr uint8_t kVersion = 1;
constexpr uint8_t kWifiChannel = 1;

enum class MsgType : uint8_t {
    Hello = 1,
    CmdMeasure = 2,
    MeasReport = 3,
    GeometryLock = 4,
    CmdResurvey = 5,
    AirborneState = 6,
    AirborneStateV2 = 7,
    SwarmPlan = 8,
    SwarmSafety = 9,
};

enum class AnchorState : uint8_t {
    Discover = 0,
    Survey = 1,
    Locked = 2,
};

enum class SwarmCmd : uint8_t {
    Off = 0,
    Hold = 1,
    Follow = 2,
    EstopHold = 3,
};

enum class GuardState : uint8_t {
    Track = 0,
    Funnel = 1,
    SoftDecel = 2,
    HardRepel = 3,
    StaleHold = 4,
};

#pragma pack(push, 1)

struct PacketHeader {
    uint16_t magic;
    uint8_t version;
    uint8_t type; // MsgType
    uint8_t src_node; // 1..4
    uint8_t reserved;
};

struct HelloPkt {
    PacketHeader hdr;
    uint8_t chip_ok;
    uint8_t state; // AnchorState
    uint16_t antenna_delay;
    uint32_t uptime_ms;
    uint32_t session_id;
};

struct CmdMeasurePkt {
    PacketHeader hdr;
    uint32_t session_id;
    uint8_t initiator_id; // 1..4
    uint8_t peer_id;      // 1..4
    uint8_t edge_idx;     // 0..5
    uint8_t samples;      // e.g. 25
    uint16_t timeout_ms;
};

struct MeasReportPkt {
    PacketHeader hdr;
    uint32_t session_id;
    uint8_t initiator_id;
    uint8_t peer_id;
    uint8_t edge_idx;
    uint8_t valid;
    float median_cm;
    float mad_cm;
    uint16_t n_valid;
};

struct GeometryLockPkt {
    PacketHeader hdr;
    uint32_t session_id;
    uint8_t locked;
    uint8_t anchor_count; // 3 or 4
    uint8_t valid_mask;   // bit 0=A .. bit 3=D
    uint8_t coordinator_id;
    float x_cm[4];
    float y_cm[4];
    float z_cm[4];
    float closure_err_cm;
    float rms_err_cm;
};

struct CmdResurveyPkt {
    PacketHeader hdr;
    uint32_t session_id;
};

struct AirborneStatePkt {
    PacketHeader hdr;          // src_node = 5 (E) or 6..8 for teammates
    uint32_t uptime_ms;
    uint32_t geo_session_id;
    uint8_t fc_sysid;
    uint8_t flags;             // bit0=armed, bit1=cam_ok, bit2=uwb_ok, bit3=geo_locked, bit4=uwb_fix
    uint8_t fc_mode;
    uint8_t flow_qual;
    uint8_t valid_range_mask;  // bit0=A .. bit3=D fresh ranges
    uint8_t used_anchors;      // 0, 3, or 4
    float x_cm;                // A_LOCAL_Z_UP frame (cm)
    float y_cm;
    float z_cm;
    float rms_cm;
    float hdop;
    float ranges_cm[4];        // NAN if absent/stale
    float roll_d;
    float pitch_d;
    float yaw_d;
    float vis_yaw_d;
    float fx_rads;
    float fy_rads;
};
static_assert(sizeof(AirborneStatePkt) <= 250, "AirborneStatePkt exceeds ESP-NOW MTU");

struct AirborneStateV2Pkt {
    PacketHeader hdr;          // src_node = 5 (Leader) or 6..8 (Followers)
    uint32_t uptime_ms;
    uint32_t geo_session_id;
    uint8_t fc_sysid;
    uint8_t flags;             // bit0=armed, bit1=cam_ok, bit2=uwb_ok, bit3=geo_locked, bit4=uwb_fix, bit5=rc_valid, bit6=rc_estop, bit7=guided_mode
    uint8_t fc_mode;
    uint8_t flow_qual;
    uint8_t valid_range_mask;  // bit0=A .. bit3=D fresh ranges
    uint8_t used_anchors;      // 0, 3, or 4
    uint16_t rc_ch8_us;        // raw CH8 switch from Leader H7 (0 if unknown)
    uint8_t swarm_req_cmd;     // SwarmCmd encoded by Leader S3 from CH8 / armed / CH7 estop
    uint8_t peer_range_mask;   // bit0=node5 .. bit3=node8 fresh inter-drone UWB ranges
    float x_cm;                // A_LOCAL_Z_UP frame (cm)
    float y_cm;
    float z_cm;
    float vx_cms;              // smoothed velocity in A_LOCAL_Z_UP frame (cm/s)
    float vy_cms;
    float rms_cm;
    float hdop;
    float ranges_cm[4];        // anchors A..D, NAN if absent/stale
    float peer_ranges_cm[4];   // direct BU01 UWB slant ranges to airborne nodes 5..8, NAN if self/stale
    float roll_d;
    float pitch_d;
    float yaw_d;
    float vis_yaw_d;
    float fx_rads;
    float fy_rads;
};
static_assert(sizeof(AirborneStateV2Pkt) <= 250, "AirborneStateV2Pkt exceeds ESP-NOW MTU");

struct FollowerSlotCmd {
    uint8_t target_node;       // 6, 7, or 8
    uint8_t valid;             // 1 if slot planned
    uint8_t fence_clamped;     // 1 if target clamped to room geofence
    uint8_t reserved;
    float x_cm;
    float y_cm;
    float z_cm;
    float vx_cms;
    float vy_cms;
};
static_assert(sizeof(FollowerSlotCmd) == 24, "FollowerSlotCmd layout mismatch");

struct SwarmPlanPkt {
    PacketHeader hdr;          // src_node = 1 (Pillar A) or 2 (Pillar B hot failover)
    uint32_t seq;
    uint32_t uptime_ms;
    uint32_t geo_session_id;
    uint8_t leader_node;       // 5
    uint8_t swarm_cmd;         // SwarmCmd
    uint8_t active_drone_mask; // bit0=node5 .. bit3=node8
    uint8_t flags;             // bit0=failover_active, bit1=fence_active, bit2=leader_fresh
    uint16_t rc_ch8_us;
    uint16_t reserved;
    float fence_min_x_cm;
    float fence_max_x_cm;
    float fence_min_y_cm;
    float fence_max_y_cm;
    FollowerSlotCmd slots[3];  // [0]=node6, [1]=node7, [2]=node8
};
static_assert(sizeof(SwarmPlanPkt) <= 250, "SwarmPlanPkt exceeds ESP-NOW MTU");

struct FollowerSafetyCmd {
    uint8_t target_node;       // 6, 7, or 8
    uint8_t guard_state;       // GuardState
    uint8_t nearest_peer;      // 5..8 (0 if none)
    uint8_t reserved;
    float min_peer_cm;         // conservative min distance to nearest peer (NAN if none)
    float safe_x_cm;
    float safe_y_cm;
    float safe_z_cm;
    float safe_vx_cms;
    float safe_vy_cms;
};
static_assert(sizeof(FollowerSafetyCmd) == 28, "FollowerSafetyCmd layout mismatch");

struct SwarmSafetyPkt {
    PacketHeader hdr;          // src_node = 2 (Pillar B) or 4 (Pillar D hot failover)
    uint32_t seq;
    uint32_t uptime_ms;
    uint32_t geo_session_id;
    uint8_t swarm_cmd;         // SwarmCmd
    uint8_t alarm_flags;       // bit0=any_warn, bit1=any_hard_repel, bit2=stale_hold, bit3=failover_active
    uint16_t reserved;
    float min_global_sep_cm;
    FollowerSafetyCmd slots[3]; // [0]=node6, [1]=node7, [2]=node8
};
static_assert(sizeof(SwarmSafetyPkt) <= 250, "SwarmSafetyPkt exceeds ESP-NOW MTU");

#pragma pack(pop)

inline void initHeader(PacketHeader& h, MsgType type, uint8_t src_node) {
    h.magic = kMagic;
    h.version = kVersion;
    h.type = static_cast<uint8_t>(type);
    h.src_node = src_node;
    h.reserved = 0;
}

} // namespace uwb_proto
