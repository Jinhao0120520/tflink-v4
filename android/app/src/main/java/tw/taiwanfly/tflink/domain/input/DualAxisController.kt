package tw.taiwanfly.tflink.domain.input

import kotlin.math.hypot
import kotlin.math.min

data class RightStickOutput(
    val magnitudeLevelPercent: Int,
    val rollRatio: Double,
    val pitchRatio: Double,
    val rawNormalizedX: Double,
    val rawNormalizedY: Double,
    val isActive: Boolean,
    val levelChanged: Boolean
)

/**
 * Right joystick simultaneous Roll/Pitch controller (§4.3):
 * - r = min(hypot(dx, dy), 1.0) determines the 7-tier scalar level (0..70%).
 * - If r > 0 and level > 0, vectorizes the quantized scalar:
 *   rollRatio  = (level / 100.0) * (dx / hypot(dx, dy))
 *   pitchRatio = (level / 100.0) * (dy / hypot(dx, dy))
 *   Example (Q04): 45° diagonal at 40% tier -> rollRatio ≈ 0.2828427, pitchRatio ≈ 0.2828427,
 *   vector magnitude = 0.40 (never 40% on both axes independently).
 */
class DualAxisController(
    private val quantizer: JoystickQuantizer7 = JoystickQuantizer7(),
    var vectorMode: Boolean = true
) {
    private var activePointerId: Int? = null

    fun onPointerDown(pointerId: Int, normalizedX: Double, normalizedY: Double): RightStickOutput {
        activePointerId = pointerId
        quantizer.reset()
        return evaluate(normalizedX, normalizedY)
    }

    fun onPointerMove(pointerId: Int, normalizedX: Double, normalizedY: Double): RightStickOutput? {
        if (activePointerId != pointerId) return null
        return evaluate(normalizedX, normalizedY)
    }

    fun onPointerUpOrCancel(pointerId: Int): RightStickOutput? {
        if (activePointerId != pointerId) return null
        return resetToNeutral()
    }

    fun forceRelease(): RightStickOutput = resetToNeutral()

    private fun resetToNeutral(): RightStickOutput {
        activePointerId = null
        quantizer.reset()
        return RightStickOutput(
            magnitudeLevelPercent = 0,
            rollRatio = 0.0,
            pitchRatio = 0.0,
            rawNormalizedX = 0.0,
            rawNormalizedY = 0.0,
            isActive = false,
            levelChanged = false
        )
    }

    private fun evaluate(dx: Double, dy: Double): RightStickOutput {
        val rawDist = hypot(dx, dy)
        val clampedR = min(rawDist, 1.0)
        val step = quantizer.updateMagnitude(clampedR)
        val levelFraction = step.levelPercent / 100.0

        val (rollRatio, pitchRatio) = if (rawDist > 1e-9 && step.levelPercent > 0) {
            if (vectorMode) {
                val unitX = dx / rawDist
                val unitY = dy / rawDist
                Pair(levelFraction * unitX, levelFraction * unitY)
            } else {
                if (kotlin.math.abs(dx) >= kotlin.math.abs(dy)) {
                    Pair(if (dx >= 0.0) levelFraction else -levelFraction, 0.0)
                } else {
                    Pair(0.0, if (dy >= 0.0) levelFraction else -levelFraction)
                }
            }
        } else {
            Pair(0.0, 0.0)
        }

        return RightStickOutput(
            magnitudeLevelPercent = step.levelPercent,
            rollRatio = rollRatio,
            pitchRatio = pitchRatio,
            rawNormalizedX = if (rawDist > 1.0) dx / rawDist else dx,
            rawNormalizedY = if (rawDist > 1.0) dy / rawDist else dy,
            isActive = true,
            levelChanged = step.levelChanged
        )
    }
}
