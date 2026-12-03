@file:OptIn(ExperimentalUnsignedTypes::class)

package tw.taiwanfly.tflink.protocol.mavlink

import tw.taiwanfly.tflink.data.FlightLogRepository
import tw.taiwanfly.tflink.data.TelemetryRepository
import tw.taiwanfly.tflink.domain.flight.FlightMode
import tw.taiwanfly.tflink.domain.flight.LandedState
import tw.taiwanfly.tflink.protocol.tflink.CrcX25
import kotlin.math.hypot

/**
 * Stateful streaming MAVLink 2 byte parser (§8.3, T07):
 * Survives arbitrary chunk splits across TELEMETRY_RAW packets, noise bytes, and bad CRCs
 * by resynchronizing on the next 0xFD byte when CRC or msgId validation fails.
 */
class MavlinkStreamParser {
    private val buffer = ByteArray(2048)
    private var size: Int = 0

    var framesParsedOk: Long = 0L
        private set
    var parseErrorsAndResyncs: Long = 0L
        private set

    @Synchronized
    fun feed(chunk: ByteArray, offset: Int = 0, length: Int = chunk.size - offset): List<MavlinkMessage> {
        require(offset >= 0 && length >= 0 && offset + length <= chunk.size)
        val out = mutableListOf<MavlinkMessage>()

        var idx = offset
        val end = offset + length
        while (idx < end) {
            val space = buffer.size - size
            if (space <= 0) {
                // Drop oldest byte to recover from full buffer
                System.arraycopy(buffer, 1, buffer, 0, size - 1)
                size--
                parseErrorsAndResyncs++
            }
            val copyCount = minOf(end - idx, buffer.size - size)
            System.arraycopy(chunk, idx, buffer, size, copyCount)
            size += copyCount
            idx += copyCount

            drainValidFrames(out)
        }
        return out
    }

    private fun drainValidFrames(out: MutableList<MavlinkMessage>) {
        while (size > 0) {
            // Find first STX (0xFD)
            var stxPos = -1
            for (i in 0 until size) {
                if (buffer[i] == MavlinkCodec.STX_MAVLINK2) {
                    stxPos = i
                    break
                }
            }
            if (stxPos < 0) {
                parseErrorsAndResyncs += size
                size = 0
                return
            }
            if (stxPos > 0) {
                parseErrorsAndResyncs += stxPos
                discardPrefix(stxPos)
            }
            if (size < 12) {
                return // Wait for full 10B header + 2B CRC minimum
            }

            val payloadLen = buffer[1].toInt() and 0xFF
            val incompatFlags = buffer[2].toInt() and 0xFF
            if ((incompatFlags and 0xFE) != 0) {
                parseErrorsAndResyncs++
                discardPrefix(1)
                continue
            }
            val signatureBytes = if ((incompatFlags and 0x01) != 0) 13 else 0
            val totalFrameLen = 12 + payloadLen + signatureBytes

            if (totalFrameLen > 280) {
                parseErrorsAndResyncs++
                discardPrefix(1)
                continue
            }

            val msgId = (buffer[7].toInt() and 0xFF) or
                ((buffer[8].toInt() and 0xFF) shl 8) or
                ((buffer[9].toInt() and 0xFF) shl 16)

            val crcExtra = MavlinkCodec.crcExtraFor(msgId)
            if (crcExtra == null) {
                parseErrorsAndResyncs++
                discardPrefix(1)
                continue
            }

            if (size < totalFrameLen) {
                return // Wait for remainder of frame
            }

            val wireCrcLo = buffer[10 + payloadLen].toInt() and 0xFF
            val wireCrcHi = buffer[11 + payloadLen].toInt() and 0xFF
            val wireCrc = ((wireCrcHi shl 8) or wireCrcLo).toUShort()
            val calcCrc = CrcX25.mavlinkCrc(buffer, offset = 1, length = 9 + payloadLen, crcExtra = crcExtra)

            if (wireCrc != calcCrc) {
                parseErrorsAndResyncs++
                discardPrefix(1)
                continue
            }

            val rawFrame = MavlinkRawFrame(
                seq = buffer[4].toUByte(),
                sysId = buffer[5].toUByte(),
                compId = buffer[6].toUByte(),
                msgId = msgId,
                trimmedPayload = buffer.copyOfRange(10, 10 + payloadLen),
                wireBytes = buffer.copyOfRange(0, totalFrameLen)
            )
            discardPrefix(totalFrameLen)

            val decoded = MavlinkCodec.decodeMessage(rawFrame)
            if (decoded != null) {
                framesParsedOk++
                out.add(decoded)
            }
        }
    }

    private fun discardPrefix(count: Int) {
        if (count >= size) {
            size = 0
        } else {
            System.arraycopy(buffer, count, buffer, 0, size - count)
            size -= count
        }
    }
}

/**
 * Maps decoded MAVLink messages from target FC (SYSID_THISMAV=1) into TelemetryRepository and FlightLogRepository (§8.2, §8.3).
 */
class TelemetryMapper(
    private val telemetryRepository: TelemetryRepository,
    private val flightLogRepository: FlightLogRepository? = null,
    private val expectedFcSysId: UByte = 1u
) {
    fun apply(message: MavlinkMessage, nowElapsedMs: Long): Boolean {
        // Cross-check FC sysId so non-aircraft heartbeats (e.g. GCS 255) are ignored (§8.3)
        if (message.sysId != expectedFcSysId) {
            return false
        }

        when (message) {
            is MavlinkMessage.Heartbeat -> {
                val mode = FlightMode.fromCustomMode(message.customMode.toInt())
                telemetryRepository.updateSnapshot { cur ->
                    cur.copy(
                        connected = true,
                        isStale = false,
                        mode = mode,
                        armed = message.isArmed,
                        lastHeartbeatElapsedMs = nowElapsedMs,
                        telemetryAgeMs = 0L
                    )
                }
            }
            is MavlinkMessage.GlobalPositionInt -> {
                telemetryRepository.updateSnapshot { cur ->
                    cur.copy(
                        isStale = false,
                        relativeAltitudeMeters = message.relativeAltMm / 1000.0,
                        latitudeDeg = message.latDegE7 / 1e7,
                        longitudeDeg = message.lonDegE7 / 1e7,
                        groundSpeedMetersPerSec = hypot(message.vxCmPerSec.toDouble(), message.vyCmPerSec.toDouble()) / 100.0
                    )
                }
            }
            is MavlinkMessage.GpsRawInt -> {
                telemetryRepository.updateSnapshot { cur ->
                    cur.copy(
                        gpsFixType = message.fixType.toInt(),
                        gpsSatellitesVisible = if (message.satellitesVisible.toInt() == 255) null else message.satellitesVisible.toInt(),
                        latitudeDeg = if (message.fixType >= 3u) message.latDegE7 / 1e7 else cur.latitudeDeg,
                        longitudeDeg = if (message.fixType >= 3u) message.lonDegE7 / 1e7 else cur.longitudeDeg
                    )
                }
            }
            is MavlinkMessage.VfrHud -> {
                telemetryRepository.updateSnapshot { cur ->
                    cur.copy(
                        groundSpeedMetersPerSec = message.groundspeed.toDouble()
                    )
                }
            }
            is MavlinkMessage.BatteryStatus -> {
                val validCells = message.cellVoltagesMv.filter { it != UShort.MAX_VALUE && it > 0u }
                val totalVolts = if (validCells.isNotEmpty()) validCells.sumOf { it.toInt() } / 1000.0 else null
                val rem = message.batteryRemainingPercent.toInt().let { if (it < 0) null else it }
                telemetryRepository.updateSnapshot { cur ->
                    cur.copy(
                        batteryVoltageVolts = totalVolts ?: cur.batteryVoltageVolts,
                        batteryRemainingPercent = rem ?: cur.batteryRemainingPercent
                    )
                }
            }
            is MavlinkMessage.ExtendedSysState -> {
                val landed = when (message.landedState.toInt()) {
                    1 -> LandedState.ON_GROUND
                    2 -> LandedState.IN_AIR
                    3 -> LandedState.TAKEOFF
                    4 -> LandedState.LANDING
                    else -> LandedState.UNDEFINED
                }
                telemetryRepository.updateSnapshot { cur ->
                    cur.copy(landedState = landed)
                }
            }
            is MavlinkMessage.StatusText -> {
                flightLogRepository?.append(
                    severity = "FC-${message.severity}",
                    message = message.text,
                    timestampMs = nowElapsedMs
                )
            }
            is MavlinkMessage.CommandAck -> {
                flightLogRepository?.append(
                    severity = "ACK",
                    message = "COMMAND_ACK cmd=${message.command} result=${message.result}",
                    timestampMs = nowElapsedMs
                )
            }
            else -> Unit
        }
        return true
    }
}
