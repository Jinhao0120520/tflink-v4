package tw.taiwanfly.tflink.video

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import tw.taiwanfly.tflink.diagnostics.FrameCounters

data class DecodedVideoFrame(
    val frameId: UInt,
    val width: Int,
    val height: Int,
    val jpegBytes: ByteArray,
    val lumaPixels: ByteArray? = null,
    val captureMonoMs: UInt,
    val decodedAtElapsedMs: Long
) {
    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is DecodedVideoFrame) return false
        return frameId == other.frameId &&
            width == other.width &&
            height == other.height &&
            jpegBytes.contentEquals(other.jpegBytes) &&
            captureMonoMs == other.captureMonoMs &&
            decodedAtElapsedMs == other.decodedAtElapsedMs
    }

    override fun hashCode(): Int {
        var result = frameId.hashCode()
        result = 31 * result + width
        result = 31 * result + height
        result = 31 * result + jpegBytes.contentHashCode()
        result = 31 * result + captureMonoMs.hashCode()
        result = 31 * result + decodedAtElapsedMs.hashCode()
        return result
    }
}

interface JpegDecoder {
    fun decode(assembled: AssembledJpegFrame, nowElapsedMs: Long): DecodedVideoFrame?
}

/**
 * Extracts JPEG SOF0/SOF2 dimensions in pure Kotlin so JVM unit tests and Android runtime
 * can inspect imageWidth/imageHeight without requiring Android BitmapFactory in unit tests.
 */
class DefaultJpegDecoder : JpegDecoder {
    override fun decode(assembled: AssembledJpegFrame, nowElapsedMs: Long): DecodedVideoFrame? {
        val bytes = assembled.jpegBytes
        if (!VideoFrameAssembler.isValidJpegMarkers(bytes)) return null
        val (w, h) = parseJpegDimensions(bytes) ?: Pair(320, 240)
        return DecodedVideoFrame(
            frameId = assembled.frameId,
            width = w,
            height = h,
            jpegBytes = bytes,
            lumaPixels = null,
            captureMonoMs = assembled.captureMonoMs,
            decodedAtElapsedMs = nowElapsedMs
        )
    }

    companion object {
        fun parseJpegDimensions(jpeg: ByteArray): Pair<Int, Int>? {
            var i = 2
            while (i + 8 < jpeg.size) {
                if (jpeg[i] != 0xFF.toByte()) {
                    i++
                    continue
                }
                while (i < jpeg.size && jpeg[i] == 0xFF.toByte()) {
                    i++
                }
                if (i >= jpeg.size) break
                val marker = jpeg[i].toInt() and 0xFF
                i++
                if (marker == 0xD8 || marker == 0xD9 || (marker in 0xD0..0xD7) || marker == 0x01) {
                    continue
                }
                if (i + 1 >= jpeg.size) break
                val segLen = ((jpeg[i].toInt() and 0xFF) shl 8) or (jpeg[i + 1].toInt() and 0xFF)
                if (segLen < 2 || i + segLen > jpeg.size) break
                if (marker == 0xC0 || marker == 0xC2) {
                    if (i + 6 < jpeg.size) {
                        val height = ((jpeg[i + 3].toInt() and 0xFF) shl 8) or (jpeg[i + 4].toInt() and 0xFF)
                        val width = ((jpeg[i + 5].toInt() and 0xFF) shl 8) or (jpeg[i + 6].toInt() and 0xFF)
                        if (width > 0 && height > 0) return Pair(width, height)
                    }
                }
                i += segLen
            }
            return null
        }
    }
}

/**
 * Single-latest-frame VideoRepository (§10.3, §14.3, V05):
 * Newer frames overwrite older unprocessed frames immediately so video never backpressures RC control.
 */
class VideoRepository(
    val counters: FrameCounters = FrameCounters(),
    private val assembler: VideoFrameAssembler = VideoFrameAssembler(counters),
    private val decoder: JpegDecoder = DefaultJpegDecoder()
) {
    private val _latestFrame = MutableStateFlow<DecodedVideoFrame?>(null)
    val latestFrame: StateFlow<DecodedVideoFrame?> = _latestFrame.asStateFlow()

    private val _videoConnected = MutableStateFlow(false)
    val videoConnected: StateFlow<Boolean> = _videoConnected.asStateFlow()

    fun onAssembledFrame(assembled: AssembledJpegFrame, nowElapsedMs: Long) {
        val decoded = decoder.decode(assembled, nowElapsedMs) ?: run {
            counters.incDroppedCorrupt()
            return
        }
        if (_latestFrame.value != null) {
            counters.incDroppedBackpressure()
        }
        _latestFrame.value = decoded
        _videoConnected.value = true
    }

    fun submitDecodedFrame(frame: DecodedVideoFrame) {
        _latestFrame.value = frame
        _videoConnected.value = true
    }

    fun setVideoConnected(connected: Boolean) {
        _videoConnected.value = connected
    }
}
