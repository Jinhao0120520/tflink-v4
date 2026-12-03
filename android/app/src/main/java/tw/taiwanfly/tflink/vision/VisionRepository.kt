package tw.taiwanfly.tflink.vision

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import tw.taiwanfly.tflink.diagnostics.FrameCounters
import tw.taiwanfly.tflink.video.DecodedVideoFrame

data class VisionStateSnapshot(
    val openCvReady: Boolean = false,
    val backendName: String = "UNINITIALIZED",
    val activeMarkers: List<MarkerObservation> = emptyList(),
    val lastProcessedFrameId: UInt? = null,
    val lastProcessingDurationMs: Long = 0L,
    val lastDetectionElapsedMs: Long = 0L,
    val isStale: Boolean = true,
    val errorBanner: String? = null
)

/**
 * VisionRepository (§15.1-§15.5, V06..V10):
 * - Subscribes to latest video frame without blocking ControlScheduler.
 * - Clears expired detections immediately when a frame has no markers or exceeds staleTimeoutMs (V07).
 * - Isolates any ArucoEngine exception so video playback and 50Hz RC control continue unaffected (V10).
 */
class VisionRepository(
    private val engine: ArucoEngine = ArucoEngine(),
    private val counters: FrameCounters = FrameCounters(),
    private val staleTimeoutMs: Long = 500L
) {
    private val _state = MutableStateFlow(
        VisionStateSnapshot(
            openCvReady = OpenCvRuntime.ensureInitialized(),
            backendName = OpenCvRuntime.runtimeBackendDescription
        )
    )
    val state: StateFlow<VisionStateSnapshot> = _state.asStateFlow()

    @Volatile
    var calibration: CameraCalibration? = null

    @Volatile
    var markerSizeMeters: Double? = null

    @Synchronized
    fun processFrame(
        frame: DecodedVideoFrame,
        nowElapsedMs: Long,
        detectorOverride: ((DecodedVideoFrame) -> List<MarkerObservation>)? = null
    ) {
        val startMs = nowElapsedMs
        try {
            val luma = frame.lumaPixels ?: extractLumaFromJpegIfAvailable(frame.jpegBytes, frame.width, frame.height)
            val markers = when {
                detectorOverride != null -> detectorOverride(frame)
                luma != null -> engine.detectMarkersLuma(
                    luma = luma,
                    width = frame.width,
                    height = frame.height,
                    frameId = frame.frameId,
                    captureAgeMs = (nowElapsedMs - frame.decodedAtElapsedMs).coerceAtLeast(0L),
                    calibration = calibration,
                    markerSizeMeters = markerSizeMeters
                )
                else -> emptyList()
            }
            counters.incArucoFrames()
            _state.value = _state.value.copy(
                openCvReady = OpenCvRuntime.isInitialized,
                backendName = OpenCvRuntime.runtimeBackendDescription,
                activeMarkers = markers,
                lastProcessedFrameId = frame.frameId,
                lastProcessingDurationMs = (nowElapsedMs - startMs).coerceAtLeast(0L),
                lastDetectionElapsedMs = nowElapsedMs,
                isStale = markers.isEmpty(),
                errorBanner = null
            )
        } catch (t: Throwable) {
            // V10: Catch any vision exception, expose errorBanner, clear stale markers, never crash RC/video
            _state.value = _state.value.copy(
                activeMarkers = emptyList(),
                isStale = true,
                errorBanner = "Vision error: ${t.message ?: t::class.simpleName}"
            )
        }
    }

    @Synchronized
    fun checkStale(nowElapsedMs: Long) {
        val cur = _state.value
        if (cur.activeMarkers.isNotEmpty() && (nowElapsedMs - cur.lastDetectionElapsedMs) > staleTimeoutMs) {
            _state.value = cur.copy(activeMarkers = emptyList(), isStale = true)
        }
    }

    private fun extractLumaFromJpegIfAvailable(jpegBytes: ByteArray, expectedWidth: Int, expectedHeight: Int): ByteArray? {
        return runCatching {
            val bmp = android.graphics.BitmapFactory.decodeByteArray(jpegBytes, 0, jpegBytes.size) ?: return null
            val w = bmp.width
            val h = bmp.height
            if (w <= 0 || h <= 0 || w != expectedWidth || h != expectedHeight) {
                bmp.recycle()
                return null
            }
            val argb = IntArray(w * h)
            bmp.getPixels(argb, 0, w, 0, 0, w, h)
            bmp.recycle()
            val out = ByteArray(w * h)
            for (i in argb.indices) {
                val c = argb[i]
                val r = (c ushr 16) and 0xFF
                val g = (c ushr 8) and 0xFF
                val b = c and 0xFF
                out[i] = ((77 * r + 150 * g + 29 * b) ushr 8).toByte()
            }
            out
        }.getOrNull()
    }
}
