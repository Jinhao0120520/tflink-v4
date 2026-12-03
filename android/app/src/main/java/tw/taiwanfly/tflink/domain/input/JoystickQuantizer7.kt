package tw.taiwanfly.tflink.domain.input

import kotlin.math.abs

/**
 * Locked seven-tier discrete joystick quantizer (§4.4):
 * [0.00, 0.05) -> 0%
 * [0.05, 0.18) -> 1%
 * [0.18, 0.30) -> 5%
 * [0.30, 0.42) -> 10%
 * [0.42, 0.54) -> 20%
 * [0.54, 0.70) -> 40%
 * [0.70, 0.85) -> 50%
 * [0.85, 1.00] -> 70%
 *
 * Supports spatial hysteresis (default 0.01 = 1% R) with zero time delay.
 */
class JoystickQuantizer7(
    private val spatialHysteresis: Double = DEFAULT_HYSTERESIS
) {
    var currentTierIndex: Int = 0
        private set

    val currentLevelPercent: Int
        get() = TIER_LEVELS[currentTierIndex]

    fun reset() {
        currentTierIndex = 0
    }

    /**
     * Updates the stateful quantizer with normalized distance r in [0.0, 1.0].
     * Returns QuantizeStep with the new levelPercent and whether a tier transition occurred (for haptics).
     */
    fun updateMagnitude(rawDistance: Double): QuantizeStep {
        val r = rawDistance.coerceIn(0.0, 1.0)
        val previousTier = currentTierIndex
        val rawTier = statelessTierIndex(r)

        currentTierIndex = when {
            rawTier > previousTier -> rawTier
            rawTier < previousTier -> {
                // Step down only across thresholds where r dropped below (threshold - spatialHysteresis)
                var targetTier = previousTier
                while (targetTier > rawTier) {
                    val lowerThreshold = TIER_LOWER_BOUNDS[targetTier] - spatialHysteresis
                    if (r < lowerThreshold - EPSILON) {
                        targetTier--
                    } else {
                        break
                    }
                }
                targetTier
            }
            else -> previousTier
        }

        val level = TIER_LEVELS[currentTierIndex]
        return QuantizeStep(
            tierIndex = currentTierIndex,
            levelPercent = level,
            levelChanged = currentTierIndex != previousTier
        )
    }

    data class QuantizeStep(
        val tierIndex: Int,
        val levelPercent: Int,
        val levelChanged: Boolean
    )

    companion object {
        const val DEFAULT_HYSTERESIS: Double = 0.01
        private const val EPSILON: Double = 1e-9

        val TIER_LEVELS = intArrayOf(0, 1, 5, 10, 20, 40, 50, 70)
        val TIER_LOWER_BOUNDS = doubleArrayOf(0.00, 0.05, 0.18, 0.30, 0.42, 0.54, 0.70, 0.85)

        fun statelessTierIndex(rawDistance: Double): Int {
            val r = rawDistance.coerceIn(0.0, 1.0)
            for (i in TIER_LOWER_BOUNDS.indices.reversed()) {
                if (r + EPSILON >= TIER_LOWER_BOUNDS[i]) {
                    return i
                }
            }
            return 0
        }

        fun quantizeMagnitude(rawDistance: Double): Int =
            TIER_LEVELS[statelessTierIndex(rawDistance)]

        fun quantizeSigned1D(signedOffset: Double): Int {
            val mag = abs(signedOffset).coerceIn(0.0, 1.0)
            val level = quantizeMagnitude(mag)
            return when {
                level == 0 -> 0
                signedOffset > 0.0 -> level
                else -> -level
            }
        }
    }
}
