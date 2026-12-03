package tw.taiwanfly.tflink.domain.flight

import tw.taiwanfly.tflink.domain.input.LeftStickStartZone
import kotlin.math.abs

/**
 * CenterLatch state guard (§4.2, §6.3, §6.4):
 * - Before ARM and immediately after ARM (ARMED_LOW): unlatched (CH3 = 1105).
 * - Rejects any gesture that was already held down before ARM succeeded (F02).
 * - Requires a fresh pointerDown starting in BOTTOM_TAKEOFF_ROI after ARMED_LOW.
 * - Releasing before reaching the center band (|y| <= 0.05 or crossing 0.0) returns to 1105 (F03).
 * - Entering the center band ([-0.05, +0.05] or crossing >= -0.05 from bottom) permanently latches
 *   center return (1580) until disarm, even while still on the ground (F04).
 */
class CenterLatch {
    var isLatched: Boolean = false
        private set

    var isApproachingCenter: Boolean = false
        private set

    private var activeSweepPointerId: Int? = null
    private var armedReadyForNewTouch: Boolean = false
    private var preArmTouchHeldPointerId: Int? = null

    fun onPreArmTouchDown(pointerId: Int) {
        if (!armedReadyForNewTouch) {
            preArmTouchHeldPointerId = pointerId
        }
    }

    fun onPreArmTouchUp(pointerId: Int) {
        if (preArmTouchHeldPointerId == pointerId) {
            preArmTouchHeldPointerId = null
        }
    }

    fun onArmedConfirmed() {
        armedReadyForNewTouch = true
    }

    fun onDisarmed() {
        isLatched = false
        isApproachingCenter = false
        activeSweepPointerId = null
        armedReadyForNewTouch = false
        preArmTouchHeldPointerId = null
    }

    fun forceLatchedForAbortLanding() {
        armedReadyForNewTouch = true
        isApproachingCenter = false
        activeSweepPointerId = null
        isLatched = true
    }

    fun onTakeoffTouchDown(pointerId: Int, startZone: LeftStickStartZone, normY: Double): Boolean {
        if (isLatched) return true
        if (!armedReadyForNewTouch) {
            preArmTouchHeldPointerId = pointerId
            return false
        }
        // Reject if this pointer was held down prior to ARM confirmation (F02)
        if (preArmTouchHeldPointerId == pointerId) {
            return false
        }
        if (startZone != LeftStickStartZone.BOTTOM_TAKEOFF_ROI || normY > BOTTOM_START_MAX_Y) {
            return false
        }
        activeSweepPointerId = pointerId
        isApproachingCenter = true
        return true
    }

    fun onTakeoffTouchMove(pointerId: Int, normY: Double): Boolean {
        if (isLatched) return true
        if (!isApproachingCenter || activeSweepPointerId != pointerId) {
            return false
        }
        if (normY >= -CENTER_BAND_HALF_WIDTH || abs(normY) <= CENTER_BAND_HALF_WIDTH) {
            isLatched = true
            isApproachingCenter = false
        }
        return isLatched
    }

    fun onTakeoffTouchReleaseOrCancel(pointerId: Int) {
        if (preArmTouchHeldPointerId == pointerId) {
            preArmTouchHeldPointerId = null
        }
        if (activeSweepPointerId == pointerId) {
            activeSweepPointerId = null
            isApproachingCenter = false
        }
    }

    companion object {
        const val CENTER_BAND_HALF_WIDTH: Double = 0.05
        const val BOTTOM_START_MAX_Y: Double = -0.65
    }
}
