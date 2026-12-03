@file:OptIn(ExperimentalUnsignedTypes::class)

package tw.taiwanfly.tflink.protocol.mavlink

import tw.taiwanfly.tflink.protocol.tflink.CrcX25
import java.nio.ByteBuffer
import java.nio.ByteOrder

data class MavlinkRawFrame(
    val seq: UByte,
    val sysId: UByte,
    val compId: UByte,
    val msgId: Int,
    val trimmedPayload: ByteArray,
    val wireBytes: ByteArray
)

sealed interface MavlinkMessage {
    val sysId: UByte
    val compId: UByte

    data class Heartbeat(
        override val sysId: UByte,
        override val compId: UByte,
        val customMode: UInt,
        val type: UByte,
        val autopilot: UByte,
        val baseMode: UByte,
        val systemStatus: UByte,
        val mavlinkVersion: UByte = 3u
    ) : MavlinkMessage {
        val isArmed: Boolean
            get() = (baseMode.toInt() and MAV_MODE_FLAG_SAFETY_ARMED) != 0
    }

    data class RcChannelsOverride(
        override val sysId: UByte,
        override val compId: UByte,
        val targetSystem: UByte,
        val targetComponent: UByte,
        val chan1Raw: UShort,
        val chan2Raw: UShort,
        val chan3Raw: UShort,
        val chan4Raw: UShort,
        val chan5Raw: UShort = IGNORE_CH1_TO_8,
        val chan6Raw: UShort = IGNORE_CH1_TO_8,
        val chan7Raw: UShort = IGNORE_CH1_TO_8,
        val chan8Raw: UShort = IGNORE_CH1_TO_8,
        val chan9To18Raw: UShortArray = UShortArray(10) { IGNORE_CH9_TO_18 }
    ) : MavlinkMessage

    data class CommandLong(
        override val sysId: UByte,
        override val compId: UByte,
        val targetSystem: UByte,
        val targetComponent: UByte,
        val command: UShort,
        val confirmation: UByte = 0u,
        val param1: Float = 0f,
        val param2: Float = 0f,
        val param3: Float = 0f,
        val param4: Float = 0f,
        val param5: Float = 0f,
        val param6: Float = 0f,
        val param7: Float = 0f
    ) : MavlinkMessage

    data class CommandAck(
        override val sysId: UByte,
        override val compId: UByte,
        val command: UShort,
        val result: UByte
    ) : MavlinkMessage

    data class GlobalPositionInt(
        override val sysId: UByte,
        override val compId: UByte,
        val timeBootMs: UInt,
        val latDegE7: Int,
        val lonDegE7: Int,
        val altMm: Int,
        val relativeAltMm: Int,
        val vxCmPerSec: Short,
        val vyCmPerSec: Short,
        val vzCmPerSec: Short,
        val hdgCdeg: UShort
    ) : MavlinkMessage

    data class GpsRawInt(
        override val sysId: UByte,
        override val compId: UByte,
        val timeUsec: ULong,
        val fixType: UByte,
        val latDegE7: Int,
        val lonDegE7: Int,
        val altMm: Int,
        val satellitesVisible: UByte
    ) : MavlinkMessage

    data class VfrHud(
        override val sysId: UByte,
        override val compId: UByte,
        val airspeed: Float,
        val groundspeed: Float,
        val altMeters: Float,
        val climbRate: Float,
        val headingDeg: Short,
        val throttlePercent: UShort
    ) : MavlinkMessage

    data class BatteryStatus(
        override val sysId: UByte,
        override val compId: UByte,
        val cellVoltagesMv: UShortArray,
        val currentBatteryCa: Short,
        val batteryRemainingPercent: Byte
    ) : MavlinkMessage

    data class ExtendedSysState(
        override val sysId: UByte,
        override val compId: UByte,
        val vtolState: UByte,
        val landedState: UByte
    ) : MavlinkMessage

    data class StatusText(
        override val sysId: UByte,
        override val compId: UByte,
        val severity: UByte,
        val text: String
    ) : MavlinkMessage

    companion object {
        const val MAV_MODE_FLAG_SAFETY_ARMED: Int = 0x80
        const val MAV_MODE_FLAG_CUSTOM_MODE_ENABLED: Float = 1.0f
        val IGNORE_CH1_TO_8: UShort = 65535u
        val RELEASE_CH1_TO_8: UShort = 0u
        val IGNORE_CH9_TO_18: UShort = 0u
    }
}

/**
 * MAVLink 2 deterministic encoder/decoder implementing strict Payload Zero-Trimming on encode
 * and Zero-Extension on decode (§8.1).
 * Matches `shared/fixtures/tf_contract_vectors.json` golden frames byte-for-byte.
 */
object MavlinkCodec {
    const val STX_MAVLINK2: Byte = 0xFD.toByte()

    const val MSG_ID_HEARTBEAT: Int = 0
    const val MSG_ID_SYS_STATUS: Int = 1
    const val MSG_ID_GPS_RAW_INT: Int = 24
    const val MSG_ID_GLOBAL_POSITION_INT: Int = 33
    const val MSG_ID_RC_CHANNELS: Int = 65
    const val MSG_ID_RC_CHANNELS_OVERRIDE: Int = 70
    const val MSG_ID_VFR_HUD: Int = 74
    const val MSG_ID_COMMAND_LONG: Int = 76
    const val MSG_ID_COMMAND_ACK: Int = 77
    const val MSG_ID_BATTERY_STATUS: Int = 147
    const val MSG_ID_AUTOPILOT_VERSION: Int = 148
    const val MSG_ID_EXTENDED_SYS_STATE: Int = 245
    const val MSG_ID_STATUSTEXT: Int = 253

    private val CRC_EXTRA_MAP = mapOf(
        MSG_ID_HEARTBEAT to 50u.toUByte(),
        MSG_ID_SYS_STATUS to 124u.toUByte(),
        MSG_ID_GPS_RAW_INT to 24u.toUByte(),
        MSG_ID_GLOBAL_POSITION_INT to 104u.toUByte(),
        MSG_ID_RC_CHANNELS to 118u.toUByte(),
        MSG_ID_RC_CHANNELS_OVERRIDE to 124u.toUByte(),
        MSG_ID_VFR_HUD to 20u.toUByte(),
        MSG_ID_COMMAND_LONG to 152u.toUByte(),
        MSG_ID_COMMAND_ACK to 143u.toUByte(),
        MSG_ID_BATTERY_STATUS to 154u.toUByte(),
        MSG_ID_AUTOPILOT_VERSION to 178u.toUByte(),
        MSG_ID_EXTENDED_SYS_STATE to 130u.toUByte(),
        MSG_ID_STATUSTEXT to 83u.toUByte()
    )

    fun crcExtraFor(msgId: Int): UByte? = CRC_EXTRA_MAP[msgId]

    /**
     * Strips trailing 0x00 bytes from a MAVLink 2 payload, keeping at least 1 byte (§8.1).
     */
    fun trimMavlink2Payload(fullPayload: ByteArray): ByteArray {
        if (fullPayload.isEmpty()) return ByteArray(1)
        var len = fullPayload.size
        while (len > 1 && fullPayload[len - 1] == 0.toByte()) {
            len--
        }
        return fullPayload.copyOf(len)
    }

    /**
     * Zero-extends a received MAVLink 2 payload to its full structure size before field extraction (§8.1).
     */
    fun zeroExtendPayload(trimmedPayload: ByteArray, fullSize: Int): ByteArray {
        if (trimmedPayload.size >= fullSize) return trimmedPayload
        val padded = ByteArray(fullSize)
        trimmedPayload.copyInto(padded, destinationOffset = 0)
        return padded
    }

    fun packFrame(
        msgId: Int,
        seq: UByte,
        sysId: UByte,
        compId: UByte,
        fullPayload: ByteArray
    ): ByteArray {
        val crcExtra = CRC_EXTRA_MAP[msgId] ?: error("Unsupported MAVLink msgId=$msgId")
        val trimmed = trimMavlink2Payload(fullPayload)
        val out = ByteArray(12 + trimmed.size)
        out[0] = STX_MAVLINK2
        out[1] = trimmed.size.toByte()
        out[2] = 0 // incompat_flags
        out[3] = 0 // compat_flags
        out[4] = seq.toByte()
        out[5] = sysId.toByte()
        out[6] = compId.toByte()
        out[7] = (msgId and 0xFF).toByte()
        out[8] = ((msgId ushr 8) and 0xFF).toByte()
        out[9] = ((msgId ushr 16) and 0xFF).toByte()
        trimmed.copyInto(out, destinationOffset = 10)

        // MAVLink 2 CRC covers bytes[1 .. 10 + trimmed.size - 1] + crcExtra, NO final 0xFFFF XOR
        val crc = CrcX25.mavlinkCrc(out, offset = 1, length = 9 + trimmed.size, crcExtra = crcExtra)
        out[10 + trimmed.size] = (crc.toInt() and 0xFF).toByte()
        out[11 + trimmed.size] = ((crc.toInt() ushr 8) and 0xFF).toByte()
        return out
    }

    fun encodeRcChannelsOverride(msg: MavlinkMessage.RcChannelsOverride, seq: UByte): ByteArray {
        val buf = ByteBuffer.allocate(38).order(ByteOrder.LITTLE_ENDIAN)
        buf.putShort(msg.chan1Raw.toShort())
        buf.putShort(msg.chan2Raw.toShort())
        buf.putShort(msg.chan3Raw.toShort())
        buf.putShort(msg.chan4Raw.toShort())
        buf.putShort(msg.chan5Raw.toShort())
        buf.putShort(msg.chan6Raw.toShort())
        buf.putShort(msg.chan7Raw.toShort())
        buf.putShort(msg.chan8Raw.toShort())
        buf.put(msg.targetSystem.toByte())
        buf.put(msg.targetComponent.toByte())
        for (i in 0 until 10) {
            val v = if (i < msg.chan9To18Raw.size) msg.chan9To18Raw[i] else 0u
            buf.putShort(v.toShort())
        }
        return packFrame(MSG_ID_RC_CHANNELS_OVERRIDE, seq, msg.sysId, msg.compId, buf.array())
    }

    fun encodeCommandLong(msg: MavlinkMessage.CommandLong, seq: UByte): ByteArray {
        val buf = ByteBuffer.allocate(33).order(ByteOrder.LITTLE_ENDIAN)
        buf.putFloat(msg.param1)
        buf.putFloat(msg.param2)
        buf.putFloat(msg.param3)
        buf.putFloat(msg.param4)
        buf.putFloat(msg.param5)
        buf.putFloat(msg.param6)
        buf.putFloat(msg.param7)
        buf.putShort(msg.command.toShort())
        buf.put(msg.targetSystem.toByte())
        buf.put(msg.targetComponent.toByte())
        buf.put(msg.confirmation.toByte())
        return packFrame(MSG_ID_COMMAND_LONG, seq, msg.sysId, msg.compId, buf.array())
    }

    fun encodeHeartbeat(msg: MavlinkMessage.Heartbeat, seq: UByte): ByteArray {
        val buf = ByteBuffer.allocate(9).order(ByteOrder.LITTLE_ENDIAN)
        buf.putInt(msg.customMode.toInt())
        buf.put(msg.type.toByte())
        buf.put(msg.autopilot.toByte())
        buf.put(msg.baseMode.toByte())
        buf.put(msg.systemStatus.toByte())
        buf.put(msg.mavlinkVersion.toByte())
        return packFrame(MSG_ID_HEARTBEAT, seq, msg.sysId, msg.compId, buf.array())
    }

    fun encodeCommandAck(msg: MavlinkMessage.CommandAck, seq: UByte): ByteArray {
        val buf = ByteBuffer.allocate(10).order(ByteOrder.LITTLE_ENDIAN)
        buf.putShort(msg.command.toShort())
        buf.put(msg.result.toByte())
        return packFrame(MSG_ID_COMMAND_ACK, seq, msg.sysId, msg.compId, buf.array())
    }

    fun encodeGlobalPositionInt(msg: MavlinkMessage.GlobalPositionInt, seq: UByte): ByteArray {
        val buf = ByteBuffer.allocate(28).order(ByteOrder.LITTLE_ENDIAN)
        buf.putInt(msg.timeBootMs.toInt())
        buf.putInt(msg.latDegE7)
        buf.putInt(msg.lonDegE7)
        buf.putInt(msg.altMm)
        buf.putInt(msg.relativeAltMm)
        buf.putShort(msg.vxCmPerSec)
        buf.putShort(msg.vyCmPerSec)
        buf.putShort(msg.vzCmPerSec)
        buf.putShort(msg.hdgCdeg.toShort())
        return packFrame(MSG_ID_GLOBAL_POSITION_INT, seq, msg.sysId, msg.compId, buf.array())
    }

    fun encodeExtendedSysState(msg: MavlinkMessage.ExtendedSysState, seq: UByte): ByteArray {
        val buf = ByteBuffer.allocate(2).order(ByteOrder.LITTLE_ENDIAN)
        buf.put(msg.vtolState.toByte())
        buf.put(msg.landedState.toByte())
        return packFrame(MSG_ID_EXTENDED_SYS_STATE, seq, msg.sysId, msg.compId, buf.array())
    }

    fun decodeMessage(raw: MavlinkRawFrame): MavlinkMessage? {
        return when (raw.msgId) {
            MSG_ID_HEARTBEAT -> {
                val p = ByteBuffer.wrap(zeroExtendPayload(raw.trimmedPayload, 9)).order(ByteOrder.LITTLE_ENDIAN)
                MavlinkMessage.Heartbeat(
                    sysId = raw.sysId,
                    compId = raw.compId,
                    customMode = p.int.toUInt(),
                    type = p.get().toUByte(),
                    autopilot = p.get().toUByte(),
                    baseMode = p.get().toUByte(),
                    systemStatus = p.get().toUByte(),
                    mavlinkVersion = p.get().toUByte()
                )
            }
            MSG_ID_RC_CHANNELS_OVERRIDE -> {
                val p = ByteBuffer.wrap(zeroExtendPayload(raw.trimmedPayload, 38)).order(ByteOrder.LITTLE_ENDIAN)
                val c1 = p.short.toUShort()
                val c2 = p.short.toUShort()
                val c3 = p.short.toUShort()
                val c4 = p.short.toUShort()
                val c5 = p.short.toUShort()
                val c6 = p.short.toUShort()
                val c7 = p.short.toUShort()
                val c8 = p.short.toUShort()
                val targetSys = p.get().toUByte()
                val targetComp = p.get().toUByte()
                val ext = UShortArray(10) { p.short.toUShort() }
                MavlinkMessage.RcChannelsOverride(
                    sysId = raw.sysId,
                    compId = raw.compId,
                    targetSystem = targetSys,
                    targetComponent = targetComp,
                    chan1Raw = c1,
                    chan2Raw = c2,
                    chan3Raw = c3,
                    chan4Raw = c4,
                    chan5Raw = c5,
                    chan6Raw = c6,
                    chan7Raw = c7,
                    chan8Raw = c8,
                    chan9To18Raw = ext
                )
            }
            MSG_ID_COMMAND_LONG -> {
                val p = ByteBuffer.wrap(zeroExtendPayload(raw.trimmedPayload, 33)).order(ByteOrder.LITTLE_ENDIAN)
                val p1 = p.float
                val p2 = p.float
                val p3 = p.float
                val p4 = p.float
                val p5 = p.float
                val p6 = p.float
                val p7 = p.float
                val cmd = p.short.toUShort()
                val tSys = p.get().toUByte()
                val tComp = p.get().toUByte()
                val conf = p.get().toUByte()
                MavlinkMessage.CommandLong(
                    sysId = raw.sysId,
                    compId = raw.compId,
                    targetSystem = tSys,
                    targetComponent = tComp,
                    command = cmd,
                    confirmation = conf,
                    param1 = p1,
                    param2 = p2,
                    param3 = p3,
                    param4 = p4,
                    param5 = p5,
                    param6 = p6,
                    param7 = p7
                )
            }
            MSG_ID_COMMAND_ACK -> {
                val p = ByteBuffer.wrap(zeroExtendPayload(raw.trimmedPayload, 10)).order(ByteOrder.LITTLE_ENDIAN)
                MavlinkMessage.CommandAck(
                    sysId = raw.sysId,
                    compId = raw.compId,
                    command = p.short.toUShort(),
                    result = p.get().toUByte()
                )
            }
            MSG_ID_GLOBAL_POSITION_INT -> {
                val p = ByteBuffer.wrap(zeroExtendPayload(raw.trimmedPayload, 28)).order(ByteOrder.LITTLE_ENDIAN)
                MavlinkMessage.GlobalPositionInt(
                    sysId = raw.sysId,
                    compId = raw.compId,
                    timeBootMs = p.int.toUInt(),
                    latDegE7 = p.int,
                    lonDegE7 = p.int,
                    altMm = p.int,
                    relativeAltMm = p.int,
                    vxCmPerSec = p.short,
                    vyCmPerSec = p.short,
                    vzCmPerSec = p.short,
                    hdgCdeg = p.short.toUShort()
                )
            }
            MSG_ID_GPS_RAW_INT -> {
                val p = ByteBuffer.wrap(zeroExtendPayload(raw.trimmedPayload, 30)).order(ByteOrder.LITTLE_ENDIAN)
                val timeUsec = p.long.toULong()
                val lat = p.int
                val lon = p.int
                val alt = p.int
                p.short // eph
                p.short // epv
                p.short // vel
                p.short // cog
                val fixType = p.get().toUByte()
                val sats = p.get().toUByte()
                MavlinkMessage.GpsRawInt(
                    sysId = raw.sysId,
                    compId = raw.compId,
                    timeUsec = timeUsec,
                    fixType = fixType,
                    latDegE7 = lat,
                    lonDegE7 = lon,
                    altMm = alt,
                    satellitesVisible = sats
                )
            }
            MSG_ID_VFR_HUD -> {
                val p = ByteBuffer.wrap(zeroExtendPayload(raw.trimmedPayload, 20)).order(ByteOrder.LITTLE_ENDIAN)
                val airspeed = p.float
                val groundspeed = p.float
                val alt = p.float
                val climb = p.float
                val heading = p.short
                val throttle = p.short.toUShort()
                MavlinkMessage.VfrHud(
                    sysId = raw.sysId,
                    compId = raw.compId,
                    airspeed = airspeed,
                    groundspeed = groundspeed,
                    altMeters = alt,
                    climbRate = climb,
                    headingDeg = heading,
                    throttlePercent = throttle
                )
            }
            MSG_ID_BATTERY_STATUS -> {
                val p = ByteBuffer.wrap(zeroExtendPayload(raw.trimmedPayload, 36)).order(ByteOrder.LITTLE_ENDIAN)
                p.int // current_consumed
                p.int // energy_consumed
                p.short // temperature
                val voltages = UShortArray(10) { p.short.toUShort() }
                val currentCa = p.short
                p.get() // id
                p.get() // battery_function
                p.get() // type
                val remaining = p.get()
                MavlinkMessage.BatteryStatus(
                    sysId = raw.sysId,
                    compId = raw.compId,
                    cellVoltagesMv = voltages,
                    currentBatteryCa = currentCa,
                    batteryRemainingPercent = remaining
                )
            }
            MSG_ID_EXTENDED_SYS_STATE -> {
                val p = ByteBuffer.wrap(zeroExtendPayload(raw.trimmedPayload, 2)).order(ByteOrder.LITTLE_ENDIAN)
                MavlinkMessage.ExtendedSysState(
                    sysId = raw.sysId,
                    compId = raw.compId,
                    vtolState = p.get().toUByte(),
                    landedState = p.get().toUByte()
                )
            }
            MSG_ID_STATUSTEXT -> {
                val padded = zeroExtendPayload(raw.trimmedPayload, 50)
                val severity = padded[0].toUByte()
                val textBytes = padded.copyOfRange(1, 50)
                val nullIdx = textBytes.indexOf(0.toByte()).let { if (it < 0) textBytes.size else it }
                val text = String(textBytes, 0, nullIdx, Charsets.UTF_8)
                MavlinkMessage.StatusText(
                    sysId = raw.sysId,
                    compId = raw.compId,
                    severity = severity,
                    text = text
                )
            }
            else -> null
        }
    }
}
