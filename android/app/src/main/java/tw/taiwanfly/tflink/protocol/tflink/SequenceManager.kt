package tw.taiwanfly.tflink.protocol.tflink

class SequenceManager(
    val sessionId: UInt,
    private val maxSeqJump: UInt = DEFAULT_MAX_SEQ_JUMP
) {
    init {
        require(sessionId != 0u) { "sessionId must be non-zero" }
    }

    private data class StreamKey(val sessionId: UInt, val senderId: UByte, val type: TfType)

    private val outboundCounters = mutableMapOf<TfType, UInt>()
    private val inboundLastSeq = mutableMapOf<StreamKey, UInt>()

    @Synchronized
    fun nextOutboundSequence(type: TfType): UInt {
        val next = (outboundCounters[type] ?: 0u) + 1u
        outboundCounters[type] = next
        return next
    }

    @Synchronized
    fun acceptInbound(sessionId: UInt, senderId: UByte, type: TfType, candidateSeq: UInt): Boolean {
        val isAirReadOnlyBroadcast = (senderId == TfSenderId.AIR.id && sessionId == READONLY_BROADCAST_SESSION_ID)
        if (sessionId == 0u || (sessionId != this.sessionId && !isAirReadOnlyBroadcast)) {
            return false
        }
        val key = StreamKey(sessionId, senderId, type)
        val previous = inboundLastSeq[key]
        if (previous == null) {
            inboundLastSeq[key] = candidateSeq
            return true
        }
        if (isStrictlyNewer(candidateSeq, previous, maxSeqJump)) {
            inboundLastSeq[key] = candidateSeq
            return true
        }
        return false
    }

    @Synchronized
    fun isDuplicateSequence(sessionId: UInt, senderId: UByte, type: TfType, candidateSeq: UInt): Boolean {
        val isAirReadOnlyBroadcast = (senderId == TfSenderId.AIR.id && sessionId == READONLY_BROADCAST_SESSION_ID)
        if (sessionId == 0u || (sessionId != this.sessionId && !isAirReadOnlyBroadcast)) return false
        val key = StreamKey(sessionId, senderId, type)
        return inboundLastSeq[key] == candidateSeq
    }

    companion object {
        const val DEFAULT_MAX_SEQ_JUMP: UInt = 65536u
        const val READONLY_BROADCAST_SESSION_ID: UInt = 0x01020304u

        fun isStrictlyNewer(candidateSeq: UInt, lastSeq: UInt, maxJump: UInt = DEFAULT_MAX_SEQ_JUMP): Boolean {
            val diffU = candidateSeq - lastSeq
            val diffS = diffU.toInt()
            return diffS > 0 && diffU <= maxJump
        }
    }
}
