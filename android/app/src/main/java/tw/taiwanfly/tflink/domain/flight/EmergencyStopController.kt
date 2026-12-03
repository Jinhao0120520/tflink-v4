package tw.taiwanfly.tflink.domain.flight

import tw.taiwanfly.tflink.protocol.tflink.ActionIdGenerator

/**
 * Four-tap emergency motor stop controller (§7.3, A01..A03):
 * - Taps 1..3 only update UI tap count and never emit an EMERGENCY_STOP command.
 * - Adjacent taps must be <= maxInterTapMs (default 650ms) and total span across 4 taps <= maxTotalSpanMs (default 2000ms).
 * - Tap 4 generates a single unique actionId and latches EMERGENCY_LOCK.
 * - Further taps while already latched do not generate new actionIds.
 */
class EmergencyStopController(
    private val actionIdGenerator: ActionIdGenerator,
    private val maxInterTapMs: Long = DEFAULT_MAX_INTER_TAP_MS,
    private val maxTotalSpanMs: Long = DEFAULT_MAX_TOTAL_SPAN_MS
) {
    private val tapTimestamps = mutableListOf<Long>()

    var isEmergencyLatched: Boolean = false
        private set

    var latchedActionId: UInt? = null
        private set

    val currentTapCount: Int
        get() = if (isEmergencyLatched) REQUIRED_TAPS else tapTimestamps.size

    data class TapEvaluation(
        val tapCount: Int,
        val triggeredNow: Boolean,
        val actionId: UInt?
    )

    @Synchronized
    fun onTap(nowElapsedMs: Long): TapEvaluation {
        if (isEmergencyLatched) {
            return TapEvaluation(
                tapCount = REQUIRED_TAPS,
                triggeredNow = false,
                actionId = null
            )
        }

        if (tapTimestamps.isNotEmpty()) {
            val prevTap = tapTimestamps.last()
            val firstTap = tapTimestamps.first()
            if (nowElapsedMs < prevTap ||
                (nowElapsedMs - prevTap) > maxInterTapMs ||
                (nowElapsedMs - firstTap) > maxTotalSpanMs
            ) {
                tapTimestamps.clear()
            }
        }

        tapTimestamps.add(nowElapsedMs)

        // Check total span across accumulated taps
        if (tapTimestamps.size > 1 && (nowElapsedMs - tapTimestamps.first()) > maxTotalSpanMs) {
            tapTimestamps.clear()
            tapTimestamps.add(nowElapsedMs)
        }

        if (tapTimestamps.size >= REQUIRED_TAPS) {
            isEmergencyLatched = true
            val id = actionIdGenerator.nextActionId()
            latchedActionId = id
            return TapEvaluation(
                tapCount = REQUIRED_TAPS,
                triggeredNow = true,
                actionId = id
            )
        }

        return TapEvaluation(
            tapCount = tapTimestamps.size,
            triggeredNow = false,
            actionId = null
        )
    }

    @Synchronized
    fun checkTapTimeout(nowElapsedMs: Long): Int {
        if (isEmergencyLatched) return REQUIRED_TAPS
        if (tapTimestamps.isNotEmpty()) {
            val lastTap = tapTimestamps.last()
            val firstTap = tapTimestamps.first()
            if ((nowElapsedMs - lastTap) > maxInterTapMs || (nowElapsedMs - firstTap) > maxTotalSpanMs) {
                tapTimestamps.clear()
            }
        }
        return tapTimestamps.size
    }

    @Synchronized
    fun resetAfterConfirmedDisarm() {
        tapTimestamps.clear()
        isEmergencyLatched = false
        latchedActionId = null
    }

    companion object {
        const val REQUIRED_TAPS: Int = 4
        const val DEFAULT_MAX_INTER_TAP_MS: Long = 650L
        const val DEFAULT_MAX_TOTAL_SPAN_MS: Long = 2000L
    }
}
