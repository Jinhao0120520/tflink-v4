package com.dronecontrol.app.protocol

import com.dronecontrol.app.model.Telemetry
import kotlin.math.sqrt

class MavlinkTelemetryParser {
    private var pending = ByteArray(0)
    var lastHeartbeatElapsedMs: Long = 0L
        private set

    fun feed(input: ByteArray, nowElapsedMs: Long): Telemetry? {
        if (input.isEmpty()) return null
        pending = (pending + input).takeLast(MAX_PENDING).toByteArray()
        var offset = 0
        var latest: Telemetry? = null
        while (offset < pending.size) {
            val magic = pending[offset].u8()
            if (magic != MAVLINK_V1 && magic != MAVLINK_V2) {
                offset++
                continue
            }
            val minimumHeader = if (magic == MAVLINK_V1) 6 else 10
            if (pending.size - offset < minimumHeader) break
            val payloadLength = pending[offset + 1].u8()
            val signedLength = if (magic == MAVLINK_V2 && pending[offset + 2].u8() and 1 != 0) 13 else 0
            val frameLength = if (magic == MAVLINK_V1) payloadLength + 8 else payloadLength + 12 + signedLength
            if (pending.size - offset < frameLength) break
            val payloadOffset = offset + minimumHeader
            val messageId = if (magic == MAVLINK_V1) {
                pending[offset + 5].u8()
            } else {
                pending[offset + 7].u8() or
                    (pending[offset + 8].u8() shl 8) or
                    (pending[offset + 9].u8() shl 16)
            }
            val payload = pending.copyOfRange(payloadOffset, payloadOffset + payloadLength)
            parse(messageId, payload, nowElapsedMs)?.let { latest = it }
            offset += frameLength
        }
        pending = pending.copyOfRange(offset, pending.size)
        return latest
    }

    private var state = Telemetry()

    private fun parse(messageId: Int, payload: ByteArray, nowElapsedMs: Long): Telemetry? {
        state = when (messageId) {
            0 -> {
                if (payload.size < 9) return null
                lastHeartbeatElapsedMs = nowElapsedMs
                state.copy(
                    connected = true,
                    flightMode = copterMode(payload.u32(0).toInt()),
                    latencyMs = 0,
                )
            }
            1 -> {
                if (payload.size < 19) return null
                val remaining = payload[18].toInt()
                state.copy(batteryPercent = if (remaining in 0..100) remaining else state.batteryPercent)
            }
            24 -> {
                if (payload.size < 30) return null
                state.copy(gpsSatellites = payload[29].u8())
            }
            33 -> {
                if (payload.size < 28) return null
                val vx = payload.i16(20) / 100f
                val vy = payload.i16(22) / 100f
                state.copy(
                    altitudeMeters = payload.i32(16) / 1000f,
                    speedMetersPerSecond = sqrt(vx * vx + vy * vy),
                )
            }
            74 -> {
                if (payload.size < 20) return null
                state.copy(
                    speedMetersPerSecond = payload.f32(4),
                    altitudeMeters = payload.f32(12),
                )
            }
            147 -> {
                if (payload.size < 36) return null
                val remaining = payload[35].toInt()
                state.copy(batteryPercent = if (remaining in 0..100) remaining else state.batteryPercent)
            }
            else -> return null
        }
        return state
    }

    fun disconnected(): Telemetry {
        state = state.copy(connected = false, flightMode = "DISCONNECTED", latencyMs = 0)
        return state
    }

    private fun copterMode(customMode: Int): String = when (customMode) {
        0 -> "STABILIZE"
        1 -> "ACRO"
        2 -> "ALT_HOLD"
        3 -> "AUTO"
        4 -> "GUIDED"
        5 -> "LOITER"
        6 -> "RTL"
        7 -> "CIRCLE"
        9 -> "LAND"
        11 -> "DRIFT"
        13 -> "SPORT"
        14 -> "FLIP"
        15 -> "AUTOTUNE"
        16 -> "POSHOLD"
        17 -> "BRAKE"
        18 -> "THROW"
        19 -> "AVOID_ADSB"
        20 -> "GUIDED_NOGPS"
        21 -> "SMART_RTL"
        23 -> "FOLLOW"
        24 -> "ZIGZAG"
        25 -> "SYSTEMID"
        26 -> "AUTOROTATE"
        27 -> "AUTO_RTL"
        else -> "MODE $customMode"
    }

    private fun Byte.u8() = toInt() and 0xFF
    private fun ByteArray.u32(at: Int): Long =
        (this[at].u8().toLong()) or
            (this[at + 1].u8().toLong() shl 8) or
            (this[at + 2].u8().toLong() shl 16) or
            (this[at + 3].u8().toLong() shl 24)
    private fun ByteArray.i32(at: Int) = u32(at).toInt()
    private fun ByteArray.i16(at: Int) =
        ((this[at].u8()) or (this[at + 1].u8() shl 8)).toShort().toInt()
    private fun ByteArray.f32(at: Int) = Float.fromBits(i32(at))

    companion object {
        private const val MAVLINK_V1 = 0xFE
        private const val MAVLINK_V2 = 0xFD
        private const val MAX_PENDING = 16 * 1024
    }
}
