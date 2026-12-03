package tw.taiwanfly.tflink.service

import android.app.Service
import android.content.Intent
import android.os.Binder
import android.os.IBinder
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import tw.taiwanfly.tflink.data.FlightLogRepository
import tw.taiwanfly.tflink.data.LiveTelemetryRepository
import tw.taiwanfly.tflink.data.TelemetryRepository
import tw.taiwanfly.tflink.diagnostics.FrameCounters
import tw.taiwanfly.tflink.diagnostics.LinkCounters
import tw.taiwanfly.tflink.diagnostics.SystemMonotonicClock
import tw.taiwanfly.tflink.domain.flight.Clock
import tw.taiwanfly.tflink.protocol.mavlink.MavlinkMessage
import tw.taiwanfly.tflink.protocol.mavlink.MavlinkStreamParser
import tw.taiwanfly.tflink.protocol.mavlink.TelemetryMapper
import tw.taiwanfly.tflink.protocol.tflink.SequenceManager
import tw.taiwanfly.tflink.protocol.tflink.TfFrame
import tw.taiwanfly.tflink.protocol.tflink.TfFrameCodec
import tw.taiwanfly.tflink.protocol.tflink.TfType
import tw.taiwanfly.tflink.video.VideoFrameAssembler
import tw.taiwanfly.tflink.video.VideoRepository

/**
 * Coordinates incoming TFLink TELEMETRY_RAW (0x10) and VIDEO_FRAME_CHUNK (0x20) streams,
 * feeding the stateful MavlinkStreamParser and VideoFrameAssembler without blocking 50Hz control (§11.5).
 */
class TelemetryVideoIngestPipeline(
    val sessionId: UInt,
    private val clock: Clock = SystemMonotonicClock,
    val telemetryRepository: TelemetryRepository = LiveTelemetryRepository(),
    val flightLogRepository: FlightLogRepository = FlightLogRepository(),
    val linkCounters: LinkCounters = LinkCounters(),
    val frameCounters: FrameCounters = FrameCounters(),
    val videoRepository: VideoRepository = VideoRepository(frameCounters)
) {
    private val seqManager = SequenceManager(sessionId = sessionId)
    private val mavParser = MavlinkStreamParser()
    private val telemetryMapper = TelemetryMapper(telemetryRepository, flightLogRepository)
    private val videoAssembler = VideoFrameAssembler(frameCounters)

    fun processIncomingWireBytes(
        rawTfBytes: ByteArray,
        espNowConstrained: Boolean = false,
        onFcMessage: ((MavlinkMessage) -> Unit)? = null
    ): TfFrame? {
        val frame = TfFrameCodec.decode(rawTfBytes, espNowOnly = espNowConstrained).getOrElse {
            linkCounters.incRxCrcDrops()
            return null
        }
        val isVideoChunk = (frame.type == TfType.VIDEO_FRAME_CHUNK)
        if (!isVideoChunk && !seqManager.acceptInbound(frame.sessionId, frame.senderId, frame.type, frame.sequence)) {
            if (!seqManager.isDuplicateSequence(frame.sessionId, frame.senderId, frame.type, frame.sequence)) {
                linkCounters.incRxSeqDrops()
            }
            return null
        }

        val nowMs = clock.elapsedMs()
        when (frame.type) {
            TfType.TELEMETRY_RAW -> {
                linkCounters.incRxTelemetry()
                val prevErrs = mavParser.parseErrorsAndResyncs
                val messages = mavParser.feed(frame.payload)
                val newErrs = mavParser.parseErrorsAndResyncs - prevErrs
                repeat(newErrs.toInt().coerceAtLeast(0)) { linkCounters.incRxMavDrops() }
                for (msg in messages) {
                    linkCounters.incRxMavOk()
                    telemetryMapper.apply(msg, nowMs)
                    onFcMessage?.invoke(msg)
                }
            }
            TfType.VIDEO_FRAME_CHUNK -> {
                val assembled = videoAssembler.onTfFrame(frame, nowMs)
                if (assembled != null) {
                    videoRepository.onAssembledFrame(assembled, nowMs)
                }
            }
            else -> Unit
        }
        return frame
    }
}

class FlightLinkService : Service() {
    inner class LocalBinder : Binder() {
        fun getService(): FlightLinkService = this@FlightLinkService
    }

    private val binder = LocalBinder()
    private val serviceScope = CoroutineScope(SupervisorJob() + Dispatchers.Default)

    override fun onBind(intent: Intent?): IBinder = binder

    override fun onDestroy() {
        serviceScope.cancel()
        super.onDestroy()
    }
}
