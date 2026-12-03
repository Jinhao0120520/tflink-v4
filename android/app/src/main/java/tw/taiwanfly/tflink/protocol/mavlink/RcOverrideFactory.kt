@file:OptIn(ExperimentalUnsignedTypes::class)

package tw.taiwanfly.tflink.protocol.mavlink

import tw.taiwanfly.tflink.domain.flight.FlightMode
import tw.taiwanfly.tflink.domain.flight.RcFrame

object RcOverrideFactory {
    const val GCS_SYS_ID: UByte = 255u
    const val GCS_COMP_ID: UByte = 190u // 0xBE (MAV_COMP_ID_MISSIONPLANNER)
    const val FC_TARGET_SYS_ID: UByte = 1u
    const val FC_TARGET_COMP_ID: UByte = 1u

    /**
     * Builds a MAVLink 2 RC_CHANNELS_OVERRIDE (msg_id=70) frame:
     * - CH1..4: actual PWM microseconds
     * - CH5..8: 65535 (UINT16_MAX ignore, never overriding CH5 mode or CH7 emergency stop)
     * - CH9..18: 0 (ignore, zero-trimmed by MAVLink 2 encoder to 18-byte payload / 30-byte frame)
     */
    fun createRcOverrideBytes(
        rcFrame: RcFrame,
        mavlinkSeq: UByte,
        gcsSysId: UByte = GCS_SYS_ID,
        gcsCompId: UByte = GCS_COMP_ID,
        targetSysId: UByte = FC_TARGET_SYS_ID,
        targetCompId: UByte = FC_TARGET_COMP_ID
    ): ByteArray {
        val msg = MavlinkMessage.RcChannelsOverride(
            sysId = gcsSysId,
            compId = gcsCompId,
            targetSystem = targetSysId,
            targetComponent = targetCompId,
            chan1Raw = rcFrame.rollUs.toUShort(),
            chan2Raw = rcFrame.pitchUs.toUShort(),
            chan3Raw = rcFrame.throttleUs.toUShort(),
            chan4Raw = rcFrame.yawUs.toUShort()
        )
        return MavlinkCodec.encodeRcChannelsOverride(msg, mavlinkSeq)
    }

    /**
     * Clean shutdown release frame (CH1..4 = 0 release to radio, CH5..8 = 65535 ignore, CH9..18 = 0).
     */
    fun createReleaseOverrideBytes(mavlinkSeq: UByte): ByteArray {
        val msg = MavlinkMessage.RcChannelsOverride(
            sysId = GCS_SYS_ID,
            compId = GCS_COMP_ID,
            targetSystem = FC_TARGET_SYS_ID,
            targetComponent = FC_TARGET_COMP_ID,
            chan1Raw = MavlinkMessage.RELEASE_CH1_TO_8,
            chan2Raw = MavlinkMessage.RELEASE_CH1_TO_8,
            chan3Raw = MavlinkMessage.RELEASE_CH1_TO_8,
            chan4Raw = MavlinkMessage.RELEASE_CH1_TO_8
        )
        return MavlinkCodec.encodeRcChannelsOverride(msg, mavlinkSeq)
    }
}

object CommandFactory {
    const val MAV_CMD_DO_SET_MODE: UShort = 176u
    const val MAV_CMD_COMPONENT_ARM_DISARM: UShort = 400u
    const val FORCE_DISARM_MAGIC: Float = 21196.0f

    fun createArmCommandBytes(
        mavlinkSeq: UByte,
        gcsSysId: UByte = RcOverrideFactory.GCS_SYS_ID,
        gcsCompId: UByte = RcOverrideFactory.GCS_COMP_ID,
        targetSysId: UByte = RcOverrideFactory.FC_TARGET_SYS_ID,
        targetCompId: UByte = RcOverrideFactory.FC_TARGET_COMP_ID
    ): ByteArray {
        val cmd = MavlinkMessage.CommandLong(
            sysId = gcsSysId,
            compId = gcsCompId,
            targetSystem = targetSysId,
            targetComponent = targetCompId,
            command = MAV_CMD_COMPONENT_ARM_DISARM,
            confirmation = 0u,
            param1 = 1.0f,
            param2 = 0.0f
        )
        return MavlinkCodec.encodeCommandLong(cmd, mavlinkSeq)
    }

    fun createForceDisarmCommandBytes(
        mavlinkSeq: UByte,
        gcsSysId: UByte = RcOverrideFactory.GCS_SYS_ID,
        gcsCompId: UByte = RcOverrideFactory.GCS_COMP_ID,
        targetSysId: UByte = RcOverrideFactory.FC_TARGET_SYS_ID,
        targetCompId: UByte = RcOverrideFactory.FC_TARGET_COMP_ID
    ): ByteArray {
        val cmd = MavlinkMessage.CommandLong(
            sysId = gcsSysId,
            compId = gcsCompId,
            targetSystem = targetSysId,
            targetComponent = targetCompId,
            command = MAV_CMD_COMPONENT_ARM_DISARM,
            confirmation = 0u,
            param1 = 0.0f,
            param2 = FORCE_DISARM_MAGIC
        )
        return MavlinkCodec.encodeCommandLong(cmd, mavlinkSeq)
    }

    /**
     * Builds MAV_CMD_DO_SET_MODE (176) with param1 = 1.0f (MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
     * param2 = targetMode.customMode.toFloat() (§7.2).
     */
    fun createSetModeCommandBytes(
        targetMode: FlightMode,
        mavlinkSeq: UByte,
        gcsSysId: UByte = RcOverrideFactory.GCS_SYS_ID,
        gcsCompId: UByte = RcOverrideFactory.GCS_COMP_ID,
        targetSysId: UByte = RcOverrideFactory.FC_TARGET_SYS_ID,
        targetCompId: UByte = RcOverrideFactory.FC_TARGET_COMP_ID
    ): ByteArray {
        val cmd = MavlinkMessage.CommandLong(
            sysId = gcsSysId,
            compId = gcsCompId,
            targetSystem = targetSysId,
            targetComponent = targetCompId,
            command = MAV_CMD_DO_SET_MODE,
            confirmation = 0u,
            param1 = MavlinkMessage.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            param2 = targetMode.customMode.toFloat()
        )
        return MavlinkCodec.encodeCommandLong(cmd, mavlinkSeq)
    }

    fun createGcsHeartbeatBytes(mavlinkSeq: UByte): ByteArray {
        val hb = MavlinkMessage.Heartbeat(
            sysId = RcOverrideFactory.GCS_SYS_ID,
            compId = RcOverrideFactory.GCS_COMP_ID,
            customMode = 0u,
            type = 6u, // MAV_TYPE_GCS
            autopilot = 8u, // MAV_AUTOPILOT_INVALID
            baseMode = 0u,
            systemStatus = 4u // MAV_STATE_ACTIVE
        )
        return MavlinkCodec.encodeHeartbeat(hb, mavlinkSeq)
    }
}
