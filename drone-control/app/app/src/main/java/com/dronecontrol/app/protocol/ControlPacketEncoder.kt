package com.dronecontrol.app.protocol

import com.dronecontrol.app.model.ControlState
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.zip.CRC32

object ControlPacketEncoder {
    private const val MAGIC: Short = 0x4452
    private const val VERSION: Byte = 1
    private const val TYPE_CONTROL: Byte = 1
    private const val PAYLOAD_SIZE = 32
    private const val FLAG_HOLD = 1
    private const val FLAG_CONTROL_ENABLED = 2

    fun encode(sequence: UInt, timestampMs: Long, state: ControlState): ByteArray {
        val data = ByteBuffer.allocate(PAYLOAD_SIZE).order(ByteOrder.BIG_ENDIAN)
            .putShort(MAGIC)
            .put(VERSION)
            .put(TYPE_CONTROL)
            .putInt(sequence.toInt())
            .putLong(timestampMs)
            .putFloat(state.horizontal.x.coerceIn(-1f, 1f))
            .putFloat(state.horizontal.y.coerceIn(-1f, 1f))
            .put(state.verticalLevel.coerceIn(-8, 8).toByte())
            .putFloat(state.yaw.coerceIn(-1f, 1f))
            .put(1.toByte()) // GUIDED_BODY_VELOCITY
            .putShort(flags(state).toShort())
            .array()

        val crc = CRC32().apply { update(data) }.value
        return ByteBuffer.allocate(data.size + Int.SIZE_BYTES)
            .order(ByteOrder.BIG_ENDIAN)
            .put(data)
            .putInt(crc.toInt())
            .array()
    }

    private fun flags(state: ControlState): Int {
        val neutral = state.horizontal.x == 0f && state.horizontal.y == 0f &&
            state.verticalLevel == 0 && state.yaw == 0f
        return (if (neutral) FLAG_HOLD else 0) or
            (if (state.controlEnabled) FLAG_CONTROL_ENABLED else 0)
    }
}
