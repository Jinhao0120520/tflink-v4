package com.dronecontrol.app.protocol

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class MavlinkTelemetryParserTest {
    @Test
    fun parsesArduPilotHeartbeatGpsBatteryAndMotionAcrossChunks() {
        val parser = MavlinkTelemetryParser()
        val heartbeat = v2(0, ByteArray(9).apply { putI32(0, 5) })
        val gps = v2(24, ByteArray(30).apply { this[29] = 12 })
        val system = v2(1, ByteArray(19).apply { this[18] = 87.toByte() })
        val position = v2(33, ByteArray(28).apply {
            putI32(16, 12_340)
            putI16(20, 300)
            putI16(22, 400)
        })
        val all = heartbeat + gps + system + position

        parser.feed(all.copyOfRange(0, 13), 1_000)
        val result = parser.feed(all.copyOfRange(13, all.size), 1_010)!!

        assertTrue(result.connected)
        assertEquals("LOITER", result.flightMode)
        assertEquals(12, result.gpsSatellites)
        assertEquals(87, result.batteryPercent)
        assertEquals(12.34f, result.altitudeMeters, 0.001f)
        assertEquals(5f, result.speedMetersPerSecond, 0.001f)
    }

    private fun v2(messageId: Int, payload: ByteArray): ByteArray =
        byteArrayOf(
            0xFD.toByte(), payload.size.toByte(), 0, 0, 1, 1, 1,
            (messageId and 0xFF).toByte(),
            ((messageId ushr 8) and 0xFF).toByte(),
            ((messageId ushr 16) and 0xFF).toByte(),
        ) + payload + byteArrayOf(0, 0)

    private fun ByteArray.putI16(at: Int, value: Int) {
        this[at] = value.toByte()
        this[at + 1] = (value ushr 8).toByte()
    }

    private fun ByteArray.putI32(at: Int, value: Int) {
        this[at] = value.toByte()
        this[at + 1] = (value ushr 8).toByte()
        this[at + 2] = (value ushr 16).toByte()
        this[at + 3] = (value ushr 24).toByte()
    }
}
