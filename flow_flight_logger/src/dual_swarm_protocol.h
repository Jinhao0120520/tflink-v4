#pragma once

#include <stdint.h>

namespace dual_swarm {

constexpr uint16_t kMagic = 0x5557; // "UW"
constexpr uint8_t kVersion = 3;
constexpr uint8_t kWifiChannel = 1;

enum class MsgType : uint8_t {
    LeaderSync = 21,
    FollowerReply = 22,
    AttitudeTelem = 23,
    VrbFleetCmd = 24,
    VrbPeerState = 25,
    VrbGroundCmd = 26,
};

enum VrbGndFlags : uint8_t {
    kGndVrbEnable = 1U << 0,
    kGndUwbTrimEn = 1U << 1,
    kGndVelActive = 1U << 2,
    kGndHoldZero = 1U << 3,
    kGndLandReq = 1U << 4,
    kGndSlungLoad = 1U << 5,
};

enum VrbCmdFlags : uint8_t {
    kVrbArmed = 1U << 0,
    kVrbEstop = 1U << 1,
    kVrbLandSw = 1U << 2,
    kVrbActive = 1U << 3,      // 1 = GUIDED Virtual Rigid Body active, 0 = legacy LOITER RC relay
    kVrbSlungLoad = 1U << 4,   // 1 = enable slung-load radial outward FF & height coupling
    kVrbOrbitEn = 1U << 5,
    kVrbScaleEn = 1U << 6,
};

enum VrbEstFlags : uint8_t {
    kVrbEstInit = 1U << 0,
    kVrbEstTriValid = 1U << 1,
    kVrbEstStopClose = 1U << 2,
    kVrbEstShapeLocked = 1U << 3,
    kVrbEstHomeLocked = 1U << 4,
};

enum VrbPeerFlags : uint8_t {
    kPeerArmed = 1U << 0,
    kPeerGuided = 1U << 1,
    kPeerLidarOk = 1U << 2,
    kPeerFlowOk = 1U << 3,
    kPeerUwbOk = 1U << 4,
    kPeerEstop = 1U << 5,
    kPeerGroundZeroed = 1U << 6,
    kPeerFcPreArmOk = 1U << 7,
};

enum class GuardState : uint8_t {
    Track = 0,
    SoftDecel = 1,
    HardHold = 2,
    StaleHold = 3,
};

enum LeaderFlags : uint8_t {
    kLeaderArmed = 1U << 0,
    kLeaderEstop = 1U << 1,
    kLeaderCamOk = 1U << 2,
    kLeaderUwbOk = 1U << 3,
    kLeaderUwbValid = 1U << 4,
    kLeaderRcFresh = 1U << 5,
    kLeaderFlowOk = 1U << 6,
};

enum FollowerFlags : uint8_t {
    kFollowerArmed = 1U << 0,
    kFollowerEstop = 1U << 1,
    kFollowerGuided = 1U << 2,
    kFollowerSwarmActive = 1U << 3,
    kFollowerUwbOk = 1U << 4,
    kFollowerUwbValid = 1U << 5,
    kFollowerLidarOk = 1U << 6,
    kFollowerRcRelayActive = 1U << 7,
};

#pragma pack(push, 1)

struct PacketHeader {
    uint16_t magic;
    uint8_t version;
    uint8_t type;      // MsgType
    uint8_t src_node;  // 5 = Leader A, 6 = Follower B
    uint8_t reserved;
};

struct DualSwarmSyncPkt {
    PacketHeader hdr;
    uint32_t seq;
    uint32_t uptime_ms;
    uint8_t leader_fc_sysid;
    uint8_t leader_mode;
    uint8_t flags;             // LeaderFlags bitmask
    uint8_t formation_mode;    // 0 = 2-drone, 1 = 3-drone equilateral 1.00 m triangle
    float cmd_vx_ms;           // FRD body-frame velocity command (+forward)
    float cmd_vy_ms;           // FRD body-frame velocity command (+right)
    float cmd_vz_ms;           // FRD body-frame velocity command (+down, NED)
    float cmd_yaw_rate_rads;   // FRD yaw rate command (+clockwise)
    float leader_z_m;          // Relative altitude above ground (baro datum, +up)
    float leader_yaw_deg;      // Live visual/FC yaw (deg)
    float uwb_raw_m;           // Leader-side raw DW1000 range (m)
    float uwb_filt_m;          // Leader-side RangeFilter distance (m)
    uint16_t uwb_ant_delay;    // Active DW1000 ANTD loaded from NVS
    uint16_t rc_ch[8];         // Full raw RC CH1..CH8 (us)
    float leader_pos_n_m;      // NED local North position (m)
    float leader_pos_e_m;      // NED local East position (m)
    float leader_pos_d_m;      // NED local Down position (m)
    uint8_t leader_pos_src;    // 0=none, 1=fc_ekf, 2=flow_dr
    float uwb_ac_filt_m;       // Leader-side d_AC (NODE 5 <-> 7) filtered distance (m)
    float uwb_bc_filt_m;       // Relayed d_BC (NODE 6 <-> 7) filtered distance (m)
    float target_alt_m;        // Optimal optical-flow hover altitude target (m, e.g. 1.00 m)
};
static_assert(sizeof(DualSwarmSyncPkt) <= 250, "DualSwarmSyncPkt exceeds ESP-NOW MTU");

struct DualSwarmReplyPkt {
    PacketHeader hdr;
    uint32_t seq;
    uint32_t uptime_ms;
    uint8_t follower_fc_sysid;
    uint8_t follower_mode;
    uint8_t flags;             // FollowerFlags bitmask
    uint8_t guard_state;       // GuardState
    float lidar_m;             // Follower TFmini-Plus range (m, NAN if stale/unavailable)
    float uwb_filt_m;          // Follower-side RangeFilter distance (m)
    float horiz_dist_m;        // Height-difference compensated horizontal separation (m)
    uint16_t uwb_ant_delay;    // Active DW1000 ANTD loaded from NVS
    uint16_t reserved1;
    uint32_t guided_tx_cnt;    // Count of SET_POSITION_TARGET_LOCAL_NED sent to Follower H7
    float follower_pos_n_m;    // NED local North position (m)
    float follower_pos_e_m;    // NED local East position (m)
    float follower_pos_d_m;    // NED local Down position (m)
    float follower_yaw_deg;    // Live visual/FC yaw (deg)
    uint32_t rc_ovr_tx_cnt;    // Count of RC_CHANNELS_OVERRIDE sent to Follower H7
    uint16_t rc_echo[8];       // Echo of applied RC CH1..CH8 (us)
    uint8_t follower_pos_src;  // 0=none, 1=fc_ekf, 2=flow_dr
    float uwb_peer_c_m;        // d_BC (NODE 6 <-> 7) filtered distance (m)
    uint8_t cam_ok;            // 1 if camera running
    uint8_t flow_qual;         // Optical flow quality 0..255
};
static_assert(sizeof(DualSwarmReplyPkt) <= 250, "DualSwarmReplyPkt exceeds ESP-NOW MTU");

// Backward-compatible 20 Hz attitude telemetry (ignored cleanly by v3 peers that only parse types 21/22)
struct AttitudeTelemPkt {
    PacketHeader hdr;
    uint32_t seq;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    uint8_t valid;
    uint8_t role;              // 1 = leader_a, 2 = follower_b, 3 = follower_c
    uint16_t reserved;
};
static_assert(sizeof(AttitudeTelemPkt) <= 250, "AttitudeTelemPkt exceeds ESP-NOW MTU");

// v4 Virtual Rigid Body: 50 Hz synchronized fleet broadcast from RC repeater (Node 5 = A, Right-Rear)
struct VrbFleetCmdPkt {
    PacketHeader hdr;
    uint32_t seq;
    uint32_t tx_uptime_us;     // Sender microsecond clock for latency diagnostics
    uint8_t flags;             // VrbCmdFlags bitmask
    uint8_t state;             // 0=Disarmed, 1=Takeoff, 2=Active, 3=Land, 4=Estop
    uint16_t reserved0;
    float v_fleet_n_ms;        // Smoothed fleet translation velocity North (+fwd, m/s)
    float v_fleet_e_ms;        // Smoothed fleet translation velocity East (+right, m/s)
    float a_fleet_n_ms2;       // Feedforward translation accel North (m/s^2, |a|<=1.5)
    float a_fleet_e_ms2;       // Feedforward translation accel East (m/s^2, |a|<=1.5)
    float omega_orbit_rads;    // Fixed-heading orbit angular velocity (+CW around +D, rad/s)
    float alpha_orbit_rads2;   // Orbit angular acceleration feedforward (rad/s^2)
    float target_L_m;          // Target equilateral side length L* (>= 0.95 m)
    float dL_dt_ms;            // Synchronized side-length scaling rate (|dL/dt|<=0.4 m/s)
    float target_z_m;          // Target fleet height above common ground plane (+up, m)
    float payload_mass_kg;     // Slung-load mass mg (0 when unloaded)
    float tether_len_m;        // Rope length l (m, 0 when unloaded)
    float drone_mass_kg;       // Single drone mass (kg, for a_rad_ff scaling)
    uint16_t rc_ch[8];         // Full raw RC CH1..CH8 (us) for synchronized arm/CH5/CH6-LAND/CH7-EStop
    float theta_orbit_rad;     // Authoritative cumulative orbit angle from Leader A (rad, +CW)
    float g_ref_n_m;           // Authoritative fleet centroid target North (m)
    float g_ref_e_m;           // Authoritative fleet centroid target East (m)
    float est_pN[3];           // Leader A authoritative vertex North (0=C, 1=A, 2=B)
    float est_pE[3];           // Leader A authoritative vertex East (0=C, 1=A, 2=B)
    float est_edge_m[3];       // Leader A authoritative horizontal filtered UWB edges (0=AB, 1=AC, 2=BC)
    uint8_t est_flags;         // VrbEstFlags bitmask
};
static_assert(sizeof(VrbFleetCmdPkt) <= 250, "VrbFleetCmdPkt exceeds ESP-NOW MTU");

// v4 Virtual Rigid Body: 50 Hz symmetric peer state broadcast from ALL 3 nodes (C=7, A=5, B=6)
struct VrbPeerStatePkt {
    PacketHeader hdr;
    uint32_t seq;
    uint32_t tx_uptime_us;
    uint8_t node_id;           // 7=C(Front), 5=A(Right-Rear), 6=B(Left-Rear)
    uint8_t flags;             // VrbPeerFlags bitmask
    uint8_t flow_qual;         // Optical flow quality 0..255
    uint8_t cam_pid_short;     // 0x36=OV3660, 0x26=OV2640, 0=unknown
    float z_corr_m;            // Ground-zeroed LiDAR height (+up, m)
    float vz_ms;               // Vertical velocity (+up, m/s)
    float vx_n_ms;             // Shared-heading frame velocity North (m/s)
    float vy_e_ms;             // Shared-heading frame velocity East (m/s)
    float yaw_delta_rad;       // Gyro/visual yaw increment since takeoff (rad)
    float d_ab_m;              // Local filtered UWB distance A<->B (NAN if unknown)
    float d_ac_m;              // Local filtered UWB distance A<->C (NAN if unknown)
    float d_bc_m;              // Local filtered UWB distance B<->C (NAN if unknown)
    uint16_t ab_cnt;           // Monotonic filtered sample counter for A<->B edge
    uint16_t ac_cnt;           // Monotonic filtered sample counter for A<->C edge
    uint16_t bc_cnt;           // Monotonic filtered sample counter for B<->C edge
    float odom_n_m;            // Continuous takeoff-frame visual+EKF position North (bias-free)
    float odom_e_m;            // Continuous takeoff-frame visual+EKF position East (bias-free)
    float home_err_n_m;        // Ground-absolute floor-anchor residual North (m)
    float home_err_e_m;        // Ground-absolute floor-anchor residual East (m)
    uint8_t home_qual;         // Floor-anchor match quality 0..255 (0=invalid/stale, fuse >=75)
};
static_assert(sizeof(VrbPeerStatePkt) <= 250, "VrbPeerStatePkt exceeds ESP-NOW MTU");

// v4.1 Ground Bridge (src_node = 9) wireless command packet over ESP-NOW Ch1
struct VrbGroundCmdPkt {
    PacketHeader hdr;
    uint32_t seq;
    uint32_t tx_uptime_ms;
    uint8_t flags;             // VrbGndFlags bitmask
    uint8_t reserved0[3];
    float v_n_ms;              // Desired fleet velocity North (+fwd, m/s)
    float v_e_ms;              // Desired fleet velocity East (+right, m/s)
    float omega_rads;          // Fixed-heading orbit rate (+CW, rad/s)
    float target_L_m;          // Target equilateral side length L* (m)
    float target_z_m;          // Target fleet height z* (m)
    float payload_kg;          // Slung-load mass (kg)
    float tether_len_m;        // Tether length (m)
    float drone_mass_kg;       // Single drone mass (kg)
};
static_assert(sizeof(VrbGroundCmdPkt) <= 250, "VrbGroundCmdPkt exceeds ESP-NOW MTU");

#pragma pack(pop)

inline void initHeader(PacketHeader& h, MsgType type, uint8_t src_node) {
    h.magic = kMagic;
    h.version = kVersion;
    h.type = static_cast<uint8_t>(type);
    h.src_node = src_node;
    h.reserved = 0;
}

inline const char* guardStateName(uint8_t g) {
    switch (static_cast<GuardState>(g)) {
    case GuardState::Track: return "Track";
    case GuardState::SoftDecel: return "SoftDecel";
    case GuardState::HardHold: return "HardHold";
    case GuardState::StaleHold: return "StaleHold";
    default: return "Unknown";
    }
}

} // namespace dual_swarm
