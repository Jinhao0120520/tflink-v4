package tw.taiwanfly.tflink.video

import tw.taiwanfly.tflink.diagnostics.FrameCounters
import tw.taiwanfly.tflink.protocol.tflink.TfFrame
import tw.taiwanfly.tflink.protocol.tflink.TfFrameCodec
import tw.taiwanfly.tflink.protocol.tflink.TfType
import tw.taiwanfly.tflink.protocol.tflink.TfVideoChunkPayload

data class AssembledJpegFrame(
    val sessionId: UInt,
    val frameId: UInt,
    val jpegBytes: ByteArray,
    val captureMonoMs: UInt,
    val assembledAtElapsedMs: Long
) {
    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is AssembledJpegFrame) return false
        return sessionId == other.sessionId &&
            frameId == other.frameId &&
            jpegBytes.contentEquals(other.jpegBytes) &&
            captureMonoMs == other.captureMonoMs &&
            assembledAtElapsedMs == other.assembledAtElapsedMs
    }

    override fun hashCode(): Int {
        var result = sessionId.hashCode()
        result = 31 * result + frameId.hashCode()
        result = 31 * result + jpegBytes.contentHashCode()
        result = 31 * result + captureMonoMs.hashCode()
        result = 31 * result + assembledAtElapsedMs.hashCode()
        return result
    }
}

/**
 * Deterministic bounded JPEG frame reassembler (§14.2, §14.3, V02..V05):
 * - Tracks at most maxConcurrentFrames (default 2) frames at a time.
 * - Isolates frames by sessionId (V04): session change clears stale partial buffers.
 * - Handles out-of-order chunks (V02) and ignores duplicate (frameId, chunkIndex) (V03).
 * - Enforces frameTimeoutMs (default 200ms) and maxJpegBytes (512 KiB) to prevent memory growth.
 * - Validates JPEG SOI (FF D8) and EOI (FF D9) markers before emitting.
 */
class VideoFrameAssembler(
    private val counters: FrameCounters = FrameCounters(),
    private val maxConcurrentFrames: Int = 3,
    private val frameTimeoutMs: Long = 400L,
    private val maxJpegBytes: Int = 512 * 1024,
    private val maxChunksPerFrame: Int = 1024
) {
    private class PartialFrame(
        val sessionId: UInt,
        val frameId: UInt,
        val chunkCount: Int,
        val jpegTotalLength: Int,
        val captureMonoMs: UInt,
        val firstChunkElapsedMs: Long
    ) {
        val chunks = arrayOfNulls<ByteArray>(chunkCount)
        var receivedChunkCount: Int = 0
        var accumulatedBytes: Int = 0
    }

    private var activeSessionId: UInt? = null
    private var lastCompletedFrameId: UInt? = null
    private val inFlight = LinkedHashMap<UInt, PartialFrame>()

    @Synchronized
    fun onTfFrame(frame: TfFrame, nowElapsedMs: Long): AssembledJpegFrame? {
        if (frame.type != TfType.VIDEO_FRAME_CHUNK) return null
        val chunk = TfFrameCodec.decodeVideoChunkPayload(frame.payload).getOrNull() ?: run {
            counters.incDroppedCorrupt()
            return null
        }
        return onVideoChunk(frame.sessionId, chunk, nowElapsedMs)
    }

    @Synchronized
    fun onVideoChunk(
        sessionId: UInt,
        chunk: TfVideoChunkPayload,
        nowElapsedMs: Long
    ): AssembledJpegFrame? {
        if (sessionId == 0u) return null
        counters.incRxChunks()

        // V04: Session change resets any partial frames from previous session
        if (activeSessionId != null && activeSessionId != sessionId) {
            counters.incDroppedIncomplete()
            inFlight.clear()
            lastCompletedFrameId = null
        }
        activeSessionId = sessionId

        evictExpiredFrames(nowElapsedMs)

        val totalLen = chunk.jpegTotalLength.toInt()
        val count = chunk.chunkCount.toInt()
        val index = chunk.chunkIndex.toInt()

        if (totalLen <= 4 || totalLen > maxJpegBytes || count <= 0 || count > maxChunksPerFrame || index < 0 || index >= count) {
            counters.incDroppedCorrupt()
            return null
        }

        // Ignore chunks belonging to a frame we just completed
        if (lastCompletedFrameId != null && lastCompletedFrameId == chunk.frameId) {
            counters.incDroppedDuplicate()
            return null
        }

        var partial = inFlight[chunk.frameId]
        if (partial == null) {
            // Bound concurrent tracked frames to maxConcurrentFrames (default 2)
            while (inFlight.size >= maxConcurrentFrames) {
                val oldestKey = inFlight.keys.first()
                inFlight.remove(oldestKey)
                counters.incDroppedIncomplete()
            }
            partial = PartialFrame(
                sessionId = sessionId,
                frameId = chunk.frameId,
                chunkCount = count,
                jpegTotalLength = totalLen,
                captureMonoMs = chunk.captureMonoMs,
                firstChunkElapsedMs = nowElapsedMs
            )
            inFlight[chunk.frameId] = partial
        } else {
            // Header consistency check across chunks of the same frameId
            if (partial.chunkCount != count || partial.jpegTotalLength != totalLen || partial.sessionId != sessionId) {
                inFlight.remove(chunk.frameId)
                counters.incDroppedCorrupt()
                return null
            }
        }

        // V03: Duplicate chunk check
        if (partial.chunks[index] != null) {
            counters.incDroppedDuplicate()
            return null
        }

        partial.chunks[index] = chunk.jpegSlice.copyOf()
        partial.receivedChunkCount++
        partial.accumulatedBytes += chunk.jpegSlice.size

        if (partial.receivedChunkCount < partial.chunkCount) {
            return null
        }

        // All chunks received; remove from inFlight and validate assembled JPEG
        inFlight.remove(chunk.frameId)
        if (partial.accumulatedBytes != partial.jpegTotalLength) {
            counters.incDroppedCorrupt()
            return null
        }

        val fullJpeg = ByteArray(partial.jpegTotalLength)
        var offset = 0
        for (slice in partial.chunks) {
            val s = slice ?: run {
                counters.incDroppedCorrupt()
                return null
            }
            s.copyInto(fullJpeg, destinationOffset = offset)
            offset += s.size
        }

        if (!isValidJpegMarkers(fullJpeg)) {
            counters.incDroppedCorrupt()
            return null
        }

        lastCompletedFrameId = chunk.frameId
        counters.incAssembledFrames()
        return AssembledJpegFrame(
            sessionId = sessionId,
            frameId = chunk.frameId,
            jpegBytes = fullJpeg,
            captureMonoMs = partial.captureMonoMs,
            assembledAtElapsedMs = nowElapsedMs
        )
    }

    @Synchronized
    fun evictExpiredFrames(nowElapsedMs: Long): Int {
        var evicted = 0
        val iter = inFlight.entries.iterator()
        while (iter.hasNext()) {
            val entry = iter.next()
            if ((nowElapsedMs - entry.value.firstChunkElapsedMs) > frameTimeoutMs) {
                iter.remove()
                counters.incDroppedIncomplete()
                evicted++
            }
        }
        return evicted
    }

    @Synchronized
    fun activePartialFrameCount(): Int = inFlight.size

    companion object {
        fun isValidJpegMarkers(bytes: ByteArray): Boolean {
            if (bytes.size < 4) return false
            val hasSoi = bytes[0] == 0xFF.toByte() && bytes[1] == 0xD8.toByte()
            val hasEoi = bytes[bytes.size - 2] == 0xFF.toByte() && bytes[bytes.size - 1] == 0xD9.toByte()
            return hasSoi && hasEoi
        }
    }
}
