package tw.taiwanfly.tflink.protocol.tflink

sealed class TfCodecError(override val message: String) : IllegalArgumentException(message) {
    class TooShort(actual: Int) : TfCodecError("Frame too short: $actual < ${TfFrame.OVERHEAD_BYTES}")
    class BadMagic(b0: Byte, b1: Byte) : TfCodecError("Bad magic: 0x${b0.toUByte().toString(16)}, 0x${b1.toUByte().toString(16)}")
    class BadVersion(version: UByte) : TfCodecError("Unsupported TFLink version: $version")
    class BadType(typeId: Int) : TfCodecError("Unknown TFLink msg_type: 0x${typeId.toString(16)}")
    class BadFlags(flags: UByte) : TfCodecError("Unsupported non-zero flags: 0x${flags.toString(16)}")
    class BadSender(sender: UByte) : TfCodecError("Invalid sender_id: $sender")
    class LengthMismatch(expected: Int, actual: Int) : TfCodecError("Frame length mismatch: expected=$expected actual=$actual")
    class PayloadBounds(type: TfType, len: Int) : TfCodecError("Payload length $len out of bounds for ${type.name}")
    class BadCrc(expected: UShort, actual: UShort) : TfCodecError(
        "CRC16/X25 mismatch: wire=0x${actual.toString(16)} calc=0x${expected.toString(16)}"
    )
    class BadSession : TfCodecError("Invalid zero session_id")
    class InvalidTypeLayout(reason: String) : TfCodecError("Invalid type payload layout: $reason")
}

object TfFrameCodec {

    fun readU16Le(buf: ByteArray, offset: Int): UShort {
        val b0 = buf[offset].toInt() and 0xFF
        val b1 = buf[offset + 1].toInt() and 0xFF
        return ((b1 shl 8) or b0).toUShort()
    }

    fun readU32Le(buf: ByteArray, offset: Int): UInt {
        val b0 = buf[offset].toUInt() and 0xFFu
        val b1 = (buf[offset + 1].toUInt() and 0xFFu) shl 8
        val b2 = (buf[offset + 2].toUInt() and 0xFFu) shl 16
        val b3 = (buf[offset + 3].toUInt() and 0xFFu) shl 24
        return b0 or b1 or b2 or b3
    }

    fun writeU16Le(buf: ByteArray, offset: Int, value: UShort) {
        val v = value.toInt()
        buf[offset] = (v and 0xFF).toByte()
        buf[offset + 1] = ((v ushr 8) and 0xFF).toByte()
    }

    fun writeU32Le(buf: ByteArray, offset: Int, value: UInt) {
        buf[offset] = (value and 0xFFu).toByte()
        buf[offset + 1] = ((value shr 8) and 0xFFu).toByte()
        buf[offset + 2] = ((value shr 16) and 0xFFu).toByte()
        buf[offset + 3] = ((value shr 24) and 0xFFu).toByte()
    }

    fun encode(frame: TfFrame, espNowOnly: Boolean = false): Result<ByteArray> = runCatching {
        if (frame.sessionId == 0u) {
            throw TfCodecError.BadSession()
        }
        if (espNowOnly) {
            if (frame.type == TfType.VIDEO_FRAME_CHUNK || frame.payload.size + TfFrame.OVERHEAD_BYTES > TfFrame.MAX_CONTROL_FRAME_BYTES) {
                throw TfCodecError.PayloadBounds(frame.type, frame.payload.size)
            }
        }
        validateTypeSpecificPayload(frame.type, frame.payload)

        val payloadLen = frame.payload.size
        val out = ByteArray(TfFrame.OVERHEAD_BYTES + payloadLen)
        out[0] = TfFrame.MAGIC_0
        out[1] = TfFrame.MAGIC_1
        out[2] = frame.version.toByte()
        out[3] = frame.type.id.toByte()
        out[4] = frame.flags.toByte()
        out[5] = frame.senderId.toByte()
        writeU16Le(out, 6, payloadLen.toUShort())
        writeU32Le(out, 8, frame.sequence)
        writeU32Le(out, 12, frame.sessionId)
        writeU32Le(out, 16, frame.senderMonoMs)
        frame.payload.copyInto(out, destinationOffset = TfFrame.HEADER_BYTES)

        val crc = CrcX25.compute(out, 0, TfFrame.HEADER_BYTES + payloadLen)
        writeU16Le(out, TfFrame.HEADER_BYTES + payloadLen, crc)
        out
    }

    fun decode(bytes: ByteArray, espNowOnly: Boolean = false): Result<TfFrame> = runCatching {
        if (bytes.size < TfFrame.OVERHEAD_BYTES) {
            throw TfCodecError.TooShort(bytes.size)
        }
        if (bytes[0] != TfFrame.MAGIC_0 || bytes[1] != TfFrame.MAGIC_1) {
            throw TfCodecError.BadMagic(bytes[0], bytes[1])
        }
        val version = bytes[2].toUByte()
        if (version != TfFrame.PROTOCOL_VERSION) {
            throw TfCodecError.BadVersion(version)
        }
        val typeId = bytes[3].toInt() and 0xFF
        val type = TfType.fromId(typeId) ?: throw TfCodecError.BadType(typeId)
        val flags = bytes[4].toUByte()
        if (flags != 0u.toUByte()) {
            throw TfCodecError.BadFlags(flags)
        }
        val senderId = bytes[5].toUByte()
        if (!TfSenderId.isValid(senderId)) {
            throw TfCodecError.BadSender(senderId)
        }
        val payloadLen = readU16Le(bytes, 6).toInt()
        val expectedTotal = TfFrame.OVERHEAD_BYTES + payloadLen
        if (bytes.size != expectedTotal) {
            throw TfCodecError.LengthMismatch(expectedTotal, bytes.size)
        }
        if (espNowOnly && (bytes.size > TfFrame.MAX_CONTROL_FRAME_BYTES || type == TfType.VIDEO_FRAME_CHUNK)) {
            throw TfCodecError.PayloadBounds(type, payloadLen)
        }
        if (payloadLen <= 0 || payloadLen > type.maxPayloadBytes) {
            throw TfCodecError.PayloadBounds(type, payloadLen)
        }

        val wireCrc = readU16Le(bytes, TfFrame.HEADER_BYTES + payloadLen)
        val calcCrc = CrcX25.compute(bytes, 0, TfFrame.HEADER_BYTES + payloadLen)
        if (wireCrc != calcCrc) {
            throw TfCodecError.BadCrc(expected = calcCrc, actual = wireCrc)
        }

        val sessionId = readU32Le(bytes, 12)
        if (sessionId == 0u) {
            throw TfCodecError.BadSession()
        }

        val payload = bytes.copyOfRange(TfFrame.HEADER_BYTES, TfFrame.HEADER_BYTES + payloadLen)
        validateTypeSpecificPayload(type, payload)

        TfFrame(
            version = version,
            type = type,
            flags = flags,
            senderId = senderId,
            payload = payload,
            sequence = readU32Le(bytes, 8),
            sessionId = sessionId,
            senderMonoMs = readU32Le(bytes, 16)
        )
    }

    fun encodeModeEventPayload(actionId: UInt, cmdFrame: ByteArray, rcFrame: ByteArray): ByteArray {
        requireValidMavlink2Envelope(cmdFrame, "MODE_EVENT.cmd_frame")
        requireValidMavlink2Envelope(rcFrame, "MODE_EVENT.rc_frame")
        val out = ByteArray(8 + cmdFrame.size + rcFrame.size)
        writeU32Le(out, 0, actionId)
        writeU16Le(out, 4, cmdFrame.size.toUShort())
        writeU16Le(out, 6, rcFrame.size.toUShort())
        cmdFrame.copyInto(out, destinationOffset = 8)
        rcFrame.copyInto(out, destinationOffset = 8 + cmdFrame.size)
        return out
    }

    fun decodeModeEventPayload(payload: ByteArray): Result<TfModeEventPayload> = runCatching {
        if (payload.size <= 8) {
            throw TfCodecError.InvalidTypeLayout("MODE_EVENT payload too short: ${payload.size}")
        }
        val actionId = readU32Le(payload, 0)
        val cmdLen = readU16Le(payload, 4).toInt()
        val rcLen = readU16Le(payload, 6).toInt()
        if (cmdLen <= 0 || rcLen <= 0 || payload.size != 8 + cmdLen + rcLen) {
            throw TfCodecError.InvalidTypeLayout("MODE_EVENT lengths invalid: total=${payload.size} cmd=$cmdLen rc=$rcLen")
        }
        val cmdFrame = payload.copyOfRange(8, 8 + cmdLen)
        val rcFrame = payload.copyOfRange(8 + cmdLen, 8 + cmdLen + rcLen)
        requireValidMavlink2Envelope(cmdFrame, "MODE_EVENT.cmd_frame")
        requireValidMavlink2Envelope(rcFrame, "MODE_EVENT.rc_frame")
        TfModeEventPayload(actionId, cmdFrame, rcFrame)
    }

    fun encodeActionEventPayload(actionId: UInt, cmdFrame: ByteArray): ByteArray {
        requireValidMavlink2Envelope(cmdFrame, "ACTION_EVENT.cmd_frame")
        val out = ByteArray(4 + cmdFrame.size)
        writeU32Le(out, 0, actionId)
        cmdFrame.copyInto(out, destinationOffset = 4)
        return out
    }

    fun decodeActionEventPayload(payload: ByteArray): Result<TfActionEventPayload> = runCatching {
        if (payload.size <= 4) {
            throw TfCodecError.InvalidTypeLayout("ACTION_EVENT payload too short: ${payload.size}")
        }
        val actionId = readU32Le(payload, 0)
        val cmdFrame = payload.copyOfRange(4, payload.size)
        requireValidMavlink2Envelope(cmdFrame, "ACTION_EVENT.cmd_frame")
        TfActionEventPayload(actionId, cmdFrame)
    }

    fun encodeVideoChunkPayload(
        frameId: UInt,
        chunkIndex: UShort,
        chunkCount: UShort,
        jpegTotalLength: UInt,
        captureMonoMs: UInt,
        jpegSlice: ByteArray
    ): ByteArray {
        require(jpegSlice.isNotEmpty() && jpegSlice.size <= TfFrame.MAX_VIDEO_SLICE_BYTES) {
            "Invalid video slice size: ${jpegSlice.size}"
        }
        val out = ByteArray(TfFrame.VIDEO_HEADER_BYTES + jpegSlice.size)
        writeU32Le(out, 0, frameId)
        writeU16Le(out, 4, chunkIndex)
        writeU16Le(out, 6, chunkCount)
        writeU32Le(out, 8, jpegTotalLength)
        writeU32Le(out, 12, captureMonoMs)
        jpegSlice.copyInto(out, destinationOffset = TfFrame.VIDEO_HEADER_BYTES)
        return out
    }

    fun decodeVideoChunkPayload(payload: ByteArray): Result<TfVideoChunkPayload> = runCatching {
        if (payload.size <= TfFrame.VIDEO_HEADER_BYTES || payload.size > TfType.VIDEO_FRAME_CHUNK.maxPayloadBytes) {
            throw TfCodecError.InvalidTypeLayout("VIDEO_FRAME_CHUNK payload size invalid: ${payload.size}")
        }
        val frameId = readU32Le(payload, 0)
        val chunkIndex = readU16Le(payload, 4)
        val chunkCount = readU16Le(payload, 6)
        val jpegTotalLength = readU32Le(payload, 8)
        val captureMonoMs = readU32Le(payload, 12)
        val sliceLen = payload.size - TfFrame.VIDEO_HEADER_BYTES
        if (chunkCount == 0u.toUShort() || chunkIndex >= chunkCount || jpegTotalLength == 0u || sliceLen > TfFrame.MAX_VIDEO_SLICE_BYTES) {
            throw TfCodecError.InvalidTypeLayout(
                "VIDEO_FRAME_CHUNK header invalid: idx=$chunkIndex count=$chunkCount total=$jpegTotalLength slice=$sliceLen"
            )
        }
        TfVideoChunkPayload(
            frameId = frameId,
            chunkIndex = chunkIndex,
            chunkCount = chunkCount,
            jpegTotalLength = jpegTotalLength,
            captureMonoMs = captureMonoMs,
            jpegSlice = payload.copyOfRange(TfFrame.VIDEO_HEADER_BYTES, payload.size)
        )
    }

    private fun validateTypeSpecificPayload(type: TfType, payload: ByteArray) {
        when (type) {
            TfType.RC_DATA -> requireValidMavlink2Envelope(payload, "RC_DATA")
            TfType.MODE_EVENT -> decodeModeEventPayload(payload).getOrThrow()
            TfType.ACTION_EVENT, TfType.EMERGENCY_STOP -> decodeActionEventPayload(payload).getOrThrow()
            TfType.TELEMETRY_RAW -> {
                if (payload.isEmpty() || payload.size > type.maxPayloadBytes) {
                    throw TfCodecError.PayloadBounds(type, payload.size)
                }
            }
            TfType.VIDEO_FRAME_CHUNK -> decodeVideoChunkPayload(payload).getOrThrow()
        }
    }

    private fun requireValidMavlink2Envelope(frame: ByteArray, label: String) {
        if (frame.size < 13 || frame[0] != 0xFD.toByte()) {
            throw TfCodecError.InvalidTypeLayout("$label is not a MAVLink 2 frame")
        }
        val mavPayloadLen = frame[1].toInt() and 0xFF
        if (frame.size != 12 + mavPayloadLen) {
            throw TfCodecError.InvalidTypeLayout("$label MAVLink 2 length mismatch: expected=${12 + mavPayloadLen} actual=${frame.size}")
        }
    }
}
