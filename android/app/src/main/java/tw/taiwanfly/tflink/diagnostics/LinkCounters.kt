package tw.taiwanfly.tflink.diagnostics

import java.util.concurrent.atomic.AtomicLong

data class LinkCounterSnapshot(
    val txControlFrames: Long = 0L,
    val txModeEvents: Long = 0L,
    val txActionEvents: Long = 0L,
    val txEmergencyEvents: Long = 0L,
    val rxTelemetryFragments: Long = 0L,
    val rxMavlinkFramesOk: Long = 0L,
    val rxMavlinkParseDrops: Long = 0L,
    val rxTfCrcDrops: Long = 0L,
    val rxTfSeqDrops: Long = 0L,
    val replacedStaleRcCount: Long = 0L,
    val maxSchedulerDriftMs: Double = 0.0,
    val lastSchedulerRateHz: Double = 0.0
)

class LinkCounters {
    private val txControl = AtomicLong(0L)
    private val txMode = AtomicLong(0L)
    private val txAction = AtomicLong(0L)
    private val txEmergency = AtomicLong(0L)
    private val rxTelemetry = AtomicLong(0L)
    private val rxMavOk = AtomicLong(0L)
    private val rxMavDrops = AtomicLong(0L)
    private val rxCrcDrops = AtomicLong(0L)
    private val rxSeqDrops = AtomicLong(0L)
    private val replacedRc = AtomicLong(0L)

    @Volatile
    var maxSchedulerDriftMs: Double = 0.0
        private set

    @Volatile
    var lastSchedulerRateHz: Double = 0.0

    fun incTxControl() = txControl.incrementAndGet()
    fun incTxMode() = txMode.incrementAndGet()
    fun incTxAction() = txAction.incrementAndGet()
    fun incTxEmergency() = txEmergency.incrementAndGet()
    fun incRxTelemetry() = rxTelemetry.incrementAndGet()
    fun incRxMavOk() = rxMavOk.incrementAndGet()
    fun incRxMavDrops() = rxMavDrops.incrementAndGet()
    fun incRxCrcDrops() = rxCrcDrops.incrementAndGet()
    fun incRxSeqDrops() = rxSeqDrops.incrementAndGet()
    fun incReplacedRc() = replacedRc.incrementAndGet()

    @Synchronized
    fun recordSchedulerDrift(driftMs: Double) {
        if (driftMs > maxSchedulerDriftMs) {
            maxSchedulerDriftMs = driftMs
        }
    }

    fun snapshot(): LinkCounterSnapshot = LinkCounterSnapshot(
        txControlFrames = txControl.get(),
        txModeEvents = txMode.get(),
        txActionEvents = txAction.get(),
        txEmergencyEvents = txEmergency.get(),
        rxTelemetryFragments = rxTelemetry.get(),
        rxMavlinkFramesOk = rxMavOk.get(),
        rxMavlinkParseDrops = rxMavDrops.get(),
        rxTfCrcDrops = rxCrcDrops.get(),
        rxTfSeqDrops = rxSeqDrops.get(),
        replacedStaleRcCount = replacedRc.get(),
        maxSchedulerDriftMs = maxSchedulerDriftMs,
        lastSchedulerRateHz = lastSchedulerRateHz
    )
}
