package tw.taiwanfly.tflink.service

import tw.taiwanfly.tflink.data.TelemetryRepository
import tw.taiwanfly.tflink.domain.flight.Clock

data class LinkHealthAssessment(
    val inputLost: Boolean,
    val controlLinkLost: Boolean,
    val fcTelemetryStale: Boolean,
    val telemetryAgeMs: Long?
)

/**
 * Separates inputLost, controlLinkLost, and fcTelemetryStale per §6.4 and §17.1:
 * Never conflates UI touch inactivity, transport disconnection, and FC telemetry staleness.
 */
class LinkHealthMonitor(
    private val clock: Clock,
    private val telemetryRepository: TelemetryRepository,
    private val telemetryStaleThresholdMs: Long = 1500L
) {
    @Volatile
    var isActivityInForeground: Boolean = true

    @Volatile
    var isControlTransportConnected: Boolean = false

    fun evaluate(): LinkHealthAssessment {
        val nowMs = clock.elapsedMs()
        val snap = telemetryRepository.telemetry.value
        val age = if (snap.lastHeartbeatElapsedMs > 0L) {
            (nowMs - snap.lastHeartbeatElapsedMs).coerceAtLeast(0L)
        } else {
            null
        }
        val fcStale = age == null || age > telemetryStaleThresholdMs
        if (fcStale && !snap.isStale && !snap.isDemoMode) {
            telemetryRepository.markStale(nowMs)
        }
        return LinkHealthAssessment(
            inputLost = !isActivityInForeground,
            controlLinkLost = !isControlTransportConnected && !snap.isDemoMode,
            fcTelemetryStale = fcStale && !snap.isDemoMode,
            telemetryAgeMs = age
        )
    }
}
