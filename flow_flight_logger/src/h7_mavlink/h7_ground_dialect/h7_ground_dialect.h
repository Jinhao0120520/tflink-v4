/** @file
 *  @brief MAVLink comm protocol generated from h7_ground_dialect.xml
 *  @see http://mavlink.org
 */
#pragma once
#ifndef MAVLINK_H7_GROUND_DIALECT_H
#define MAVLINK_H7_GROUND_DIALECT_H

#ifndef MAVLINK_H
    #error Wrong include order: MAVLINK_H7_GROUND_DIALECT.H MUST NOT BE DIRECTLY USED. Include mavlink.h from the same directory instead or set ALL AND EVERY defines from MAVLINK.H manually accordingly, including the #define MAVLINK_H call.
#endif

#define MAVLINK_H7_GROUND_DIALECT_XML_HASH -5940549634039406823

#ifdef __cplusplus
extern "C" {
#endif

// MESSAGE LENGTHS AND CRCS

#ifndef MAVLINK_MESSAGE_LENGTHS
#define MAVLINK_MESSAGE_LENGTHS {}
#endif

#ifndef MAVLINK_MESSAGE_CRCS
#define MAVLINK_MESSAGE_CRCS {{0, 50, 9, 9, 0, 0, 0}, {4, 237, 14, 14, 3, 12, 13}, {29, 115, 14, 16, 0, 0, 0}, {31, 246, 32, 48, 0, 0, 0}, {32, 185, 28, 28, 0, 0, 0}, {65, 118, 42, 42, 0, 0, 0}, {76, 152, 33, 33, 3, 30, 31}, {84, 143, 53, 53, 3, 50, 51}, {100, 175, 26, 34, 0, 0, 0}, {102, 158, 32, 117, 0, 0, 0}, {173, 83, 8, 8, 0, 0, 0}, {331, 91, 230, 233, 0, 0, 0}}
#endif

#include "../protocol.h"

#define MAVLINK_ENABLED_H7_GROUND_DIALECT

// ENUM DEFINITIONS



// MAVLINK VERSION

#ifndef MAVLINK_VERSION
#define MAVLINK_VERSION 3
#endif

#if (MAVLINK_VERSION == 0)
#undef MAVLINK_VERSION
#define MAVLINK_VERSION 3
#endif

// MESSAGE DEFINITIONS
#include "./mavlink_msg_heartbeat.h"
#include "./mavlink_msg_ping.h"
#include "./mavlink_msg_attitude_quaternion.h"
#include "./mavlink_msg_command_long.h"
#include "./mavlink_msg_odometry.h"
#include "./mavlink_msg_vision_position_estimate.h"
#include "./mavlink_msg_optical_flow.h"
#include "./mavlink_msg_scaled_pressure.h"
#include "./mavlink_msg_rc_channels.h"
#include "./mavlink_msg_set_position_target_local_ned.h"

// base include



#if MAVLINK_H7_GROUND_DIALECT_XML_HASH == MAVLINK_PRIMARY_XML_HASH
# define MAVLINK_MESSAGE_INFO {MAVLINK_MESSAGE_INFO_HEARTBEAT, MAVLINK_MESSAGE_INFO_PING, MAVLINK_MESSAGE_INFO_SCALED_PRESSURE, MAVLINK_MESSAGE_INFO_ATTITUDE_QUATERNION, MAVLINK_MESSAGE_INFO_RC_CHANNELS, MAVLINK_MESSAGE_INFO_COMMAND_LONG, MAVLINK_MESSAGE_INFO_SET_POSITION_TARGET_LOCAL_NED, MAVLINK_MESSAGE_INFO_OPTICAL_FLOW, MAVLINK_MESSAGE_INFO_VISION_POSITION_ESTIMATE, MAVLINK_MESSAGE_INFO_ODOMETRY}
# define MAVLINK_MESSAGE_NAMES {{ "ATTITUDE_QUATERNION", 31 }, { "COMMAND_LONG", 76 }, { "HEARTBEAT", 0 }, { "ODOMETRY", 331 }, { "OPTICAL_FLOW", 100 }, { "PING", 4 }, { "RC_CHANNELS", 65 }, { "SCALED_PRESSURE", 29 }, { "SET_POSITION_TARGET_LOCAL_NED", 84 }, { "VISION_POSITION_ESTIMATE", 102 }}
# if MAVLINK_COMMAND_24BIT
#  include "../mavlink_get_info.h"
# endif
#endif

#ifdef __cplusplus
}
#endif // __cplusplus
#endif // MAVLINK_H7_GROUND_DIALECT_H
