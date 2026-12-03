package tw.taiwanfly.tflink.protocol.tflink

/**
 * Binary framing for Android <-> Ground ESP32-S3 USB CDC (§9.6):
 * u16 LE total_TFLink_frame_length (22..250) + N bytes TFLink frame.
 */
class UsbCdcFrameCodec(
    private val frameTimeoutMs: Long = 100L
) {
    private enum class State {
        READ_LEN_0,
        READ_LEN_1,
        READ_PAYLOAD
    }

    private var state: State = State.READ_LEN_0
    private var lenLo: Int = 0
    private var expectedLen: Int = 0
    private var receivedLen: Int = 0
    private var startedAtMonoMs: Long = 0L
    private val buffer = ByteArray(TfFrame.MAX_CONTROL_FRAME_BYTES)

    var invalidLengthResets: Long = 0L
        private set
    var crcOrParseDrops: Long = 0L
        private set
    var timeoutResets: Long = 0L
        private set
    var emittedFrames: Long = 0L
        private set

    fun reset() {
        state = State.READ_LEN_0
        lenLo = 0
        expectedLen = 0
        receivedLen = 0
    }

    fun checkTimeout(nowMonoMs: Long) {
        if (state != State.READ_LEN_0 && (nowMonoMs - startedAtMonoMs) >= frameTimeoutMs) {
            timeoutResets++
            reset()
        }
    }

    fun feed(bytes: ByteArray, offset: Int = 0, length: Int = bytes.size - offset, nowMonoMs: Long): List<TfFrame> {
        require(offset >= 0 && length >= 0 && offset + length <= bytes.size)
        checkTimeout(nowMonoMs)
        val out = mutableListOf<TfFrame>()
        for (i in offset until (offset + length)) {
            val b = bytes[i].toInt() and 0xFF
            when (state) {
                State.READ_LEN_0 -> {
                    lenLo = b
                    startedAtMonoMs = nowMonoMs
                    state = State.READ_LEN_1
                }
                State.READ_LEN_1 -> {
                    val frameLen = lenLo or (b shl 8)
                    if (frameLen < TfFrame.OVERHEAD_BYTES || frameLen > TfFrame.MAX_CONTROL_FRAME_BYTES) {
                        invalidLengthResets++
                        reset()
                    } else {
                        expectedLen = frameLen
                        receivedLen = 0
                        state = State.READ_PAYLOAD
                    }
                }
                State.READ_PAYLOAD -> {
                    buffer[receivedLen++] = b.toByte()
                    if (receivedLen == expectedLen) {
                        val rawFrame = buffer.copyOfRange(0, expectedLen)
                        val parsed = TfFrameCodec.decode(rawFrame, espNowOnly = true)
                        parsed.fold(
                            onSuccess = { frame ->
                                emittedFrames++
                                out.add(frame)
                            },
                            onFailure = {
                                crcOrParseDrops++
                            }
                        )
                        reset()
                    }
                }
            }
        }
        return out
    }

    companion object {
        fun encodeUsbCdcFrame(frame: TfFrame): Result<ByteArray> = runCatching {
            val rawTf = TfFrameCodec.encode(frame, espNowOnly = true).getOrThrow()
            if (rawTf.size < TfFrame.OVERHEAD_BYTES || rawTf.size > TfFrame.MAX_CONTROL_FRAME_BYTES) {
                throw TfCodecError.PayloadBounds(frame.type, frame.payload.size)
            }
            val out = ByteArray(2 + rawTf.size)
            TfFrameCodec.writeU16Le(out, 0, rawTf.size.toUShort())
            rawTf.copyInto(out, destinationOffset = 2)
            out
        }
    }
}
