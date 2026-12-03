package tw.taiwanfly.tflink.protocol.tflink

enum class TfType(val id: Int, val maxPayloadBytes: Int) {
    RC_DATA(0x01, 228),
    MODE_EVENT(0x02, 228),
    ACTION_EVENT(0x03, 228),
    EMERGENCY_STOP(0x04, 228),
    TELEMETRY_RAW(0x10, 228),
    VIDEO_FRAME_CHUNK(0x20, 1178);

    companion object {
        fun fromId(id: Int): TfType? = entries.firstOrNull { it.id == id }
    }
}

enum class TfSenderId(val id: UByte) {
    APP(1u),
    AIR(2u),
    GROUND_DIAGNOSTIC(3u);

    companion object {
        fun isValid(id: UByte): Boolean = entries.any { it.id == id }
    }
}

data class TfFrame(
    val version: UByte = PROTOCOL_VERSION,
    val type: TfType,
    val flags: UByte = 0u,
    val senderId: UByte,
    val payload: ByteArray,
    val sequence: UInt,
    val sessionId: UInt,
    val senderMonoMs: UInt
) {
    init {
        // Defensive copy is enforced in factory/codec methods; validate core invariants
        require(version == PROTOCOL_VERSION) { "Unsupported TFLink version: $version" }
        require(flags == 0u.toUByte()) { "Unsupported TFLink flags: $flags" }
        require(TfSenderId.isValid(senderId)) { "Invalid senderId: $senderId" }
        require(payload.isNotEmpty() && payload.size <= type.maxPayloadBytes) {
            "Payload length ${payload.size} out of bounds for ${type.name} (1..${type.maxPayloadBytes})"
        }
    }

    fun copyPayload(): ByteArray = payload.copyOf()

    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is TfFrame) return false
        return version == other.version &&
            type == other.type &&
            flags == other.flags &&
            senderId == other.senderId &&
            payload.contentEquals(other.payload) &&
            sequence == other.sequence &&
            sessionId == other.sessionId &&
            senderMonoMs == other.senderMonoMs
    }

    override fun hashCode(): Int {
        var result = version.hashCode()
        result = 31 * result + type.hashCode()
        result = 31 * result + flags.hashCode()
        result = 31 * result + senderId.hashCode()
        result = 31 * result + payload.contentHashCode()
        result = 31 * result + sequence.hashCode()
        result = 31 * result + sessionId.hashCode()
        result = 31 * result + senderMonoMs.hashCode()
        return result
    }

    companion object {
        const val MAGIC_0: Byte = 0x54 // 'T'
        const val MAGIC_1: Byte = 0x46 // 'F'
        val PROTOCOL_VERSION: UByte = 3u
        const val HEADER_BYTES: Int = 20
        const val CRC_BYTES: Int = 2
        const val OVERHEAD_BYTES: Int = HEADER_BYTES + CRC_BYTES
        const val MAX_CONTROL_FRAME_BYTES: Int = 250
        const val MAX_VIDEO_FRAME_BYTES: Int = 1200
        const val VIDEO_HEADER_BYTES: Int = 16
        const val MAX_VIDEO_SLICE_BYTES: Int = 1162
    }
}

data class TfModeEventPayload(
    val actionId: UInt,
    val commandFrame: ByteArray,
    val rcFrame: ByteArray
) {
    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is TfModeEventPayload) return false
        return actionId == other.actionId &&
            commandFrame.contentEquals(other.commandFrame) &&
            rcFrame.contentEquals(other.rcFrame)
    }

    override fun hashCode(): Int {
        var result = actionId.hashCode()
        result = 31 * result + commandFrame.contentHashCode()
        result = 31 * result + rcFrame.contentHashCode()
        return result
    }
}

data class TfActionEventPayload(
    val actionId: UInt,
    val commandFrame: ByteArray
) {
    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is TfActionEventPayload) return false
        return actionId == other.actionId && commandFrame.contentEquals(other.commandFrame)
    }

    override fun hashCode(): Int = 31 * actionId.hashCode() + commandFrame.contentHashCode()
}

data class TfVideoChunkPayload(
    val frameId: UInt,
    val chunkIndex: UShort,
    val chunkCount: UShort,
    val jpegTotalLength: UInt,
    val captureMonoMs: UInt,
    val jpegSlice: ByteArray
) {
    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is TfVideoChunkPayload) return false
        return frameId == other.frameId &&
            chunkIndex == other.chunkIndex &&
            chunkCount == other.chunkCount &&
            jpegTotalLength == other.jpegTotalLength &&
            captureMonoMs == other.captureMonoMs &&
            jpegSlice.contentEquals(other.jpegSlice)
    }

    override fun hashCode(): Int {
        var result = frameId.hashCode()
        result = 31 * result + chunkIndex.hashCode()
        result = 31 * result + chunkCount.hashCode()
        result = 31 * result + jpegTotalLength.hashCode()
        result = 31 * result + captureMonoMs.hashCode()
        result = 31 * result + jpegSlice.contentHashCode()
        return result
    }
}
