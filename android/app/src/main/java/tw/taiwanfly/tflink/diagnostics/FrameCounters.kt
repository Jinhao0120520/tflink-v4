package tw.taiwanfly.tflink.diagnostics

import java.util.concurrent.atomic.AtomicLong

data class FrameCounterSnapshot(
    val rxVideoChunks: Long = 0L,
    val assembledJpegFrames: Long = 0L,
    val droppedIncompleteFrames: Long = 0L,
    val droppedDuplicateChunks: Long = 0L,
    val droppedCorruptJpegs: Long = 0L,
    val droppedVisionBackpressureFrames: Long = 0L,
    val arucoProcessedFrames: Long = 0L,
    val videoFps: Double = 0.0,
    val arucoFps: Double = 0.0
)

class FrameCounters {
    private val rxChunks = AtomicLong(0L)
    private val assembledFrames = AtomicLong(0L)
    private val droppedIncomplete = AtomicLong(0L)
    private val droppedDuplicate = AtomicLong(0L)
    private val droppedCorrupt = AtomicLong(0L)
    private val droppedBackpressure = AtomicLong(0L)
    private val arucoFrames = AtomicLong(0L)

    @Volatile
    var videoFps: Double = 0.0

    @Volatile
    var arucoFps: Double = 0.0

    fun incRxChunks() = rxChunks.incrementAndGet()
    fun incAssembledFrames() = assembledFrames.incrementAndGet()
    fun incDroppedIncomplete() = droppedIncomplete.incrementAndGet()
    fun incDroppedDuplicate() = droppedDuplicate.incrementAndGet()
    fun incDroppedCorrupt() = droppedCorrupt.incrementAndGet()
    fun incDroppedBackpressure() = droppedBackpressure.incrementAndGet()
    fun incArucoFrames() = arucoFrames.incrementAndGet()

    fun snapshot(): FrameCounterSnapshot = FrameCounterSnapshot(
        rxVideoChunks = rxChunks.get(),
        assembledJpegFrames = assembledFrames.get(),
        droppedIncompleteFrames = droppedIncomplete.get(),
        droppedDuplicateChunks = droppedDuplicate.get(),
        droppedCorruptJpegs = droppedCorrupt.get(),
        droppedVisionBackpressureFrames = droppedBackpressure.get(),
        arucoProcessedFrames = arucoFrames.get(),
        videoFps = videoFps,
        arucoFps = arucoFps
    )
}
