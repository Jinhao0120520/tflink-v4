package com.dronecontrol.app.protocol

import com.dronecontrol.app.model.ControlState
import com.dronecontrol.app.model.StickVector
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.zip.CRC32

class ControlPacketEncoderTest {
    @Test
    fun encodesFixedSizePacketWithValidCrc() {
        val packet = ControlPacketEncoder.encode(
            sequence = 42u,
            timestampMs = 1234L,
            state = ControlState(StickVector(0.25f, -0.5f), verticalLevel = 3, yaw = -0.75f),
        )

        assertEquals(36, packet.size)
        assertEquals(0x44, packet[0].toInt() and 0xFF)
        assertEquals(0x52, packet[1].toInt() and 0xFF)
        val expected = CRC32().apply { update(packet, 0, packet.size - 4) }.value.toInt()
        val actual = ByteBuffer.wrap(packet, packet.size - 4, 4).order(ByteOrder.BIG_ENDIAN).int
        assertEquals(expected, actual)
        assertTrue(packet[24].toInt() in -8..8)
    }

    @Test
    fun preservesEightLevelsAndControlFlags() {
        val moving = ControlPacketEncoder.encode(
            1u, 1L, ControlState(verticalLevel = 8, controlEnabled = true),
        )
        assertEquals(8, moving[24].toInt())
        assertEquals(2, ByteBuffer.wrap(moving, 30, 2).order(ByteOrder.BIG_ENDIAN).short.toInt())

        val hold = ControlPacketEncoder.encode(
            2u, 2L, ControlState(controlEnabled = true),
        )
        assertEquals(3, ByteBuffer.wrap(hold, 30, 2).order(ByteOrder.BIG_ENDIAN).short.toInt())
    }
}
