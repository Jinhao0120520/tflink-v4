package tw.taiwanfly.tflink.domain.aircraft

import java.math.BigDecimal
import java.math.RoundingMode
import kotlin.math.abs

/**
 * Maps signed normalized axis ratios p in [-0.70, +0.70] to RC PWM microseconds per §5.1:
 * - if p == 0: pwm = trim
 * - if p > 0:  pwm = trim + round_half_up(p * (max - trim))
 * - if p < 0:  pwm = trim - round_half_up(abs(p) * (trim - min))
 * Result is clamped to [min, max].
 */
object RcMapper {

    fun mapSignedRatioToPwm(calibration: RcCalibration, signedRatio: Double): Int {
        val clampedRatio = signedRatio.coerceIn(-0.70, 0.70)
        if (abs(clampedRatio) < 1e-9) {
            return calibration.trim
        }
        val raw = if (clampedRatio > 0.0) {
            val delta = roundHalfUp(clampedRatio * (calibration.max - calibration.trim))
            calibration.trim + delta
        } else {
            val delta = roundHalfUp(abs(clampedRatio) * (calibration.trim - calibration.min))
            calibration.trim - delta
        }
        return raw.coerceIn(calibration.min, calibration.max)
    }

    fun mapSignedLevelPercentToPwm(calibration: RcCalibration, signedLevelPercent: Int): Int {
        val clampedPercent = signedLevelPercent.coerceIn(-70, 70)
        if (clampedPercent == 0) {
            return calibration.trim
        }
        val raw = if (clampedPercent > 0) {
            val numerator = clampedPercent * (calibration.max - calibration.trim)
            val delta = (numerator + 50) / 100
            calibration.trim + delta
        } else {
            val numerator = abs(clampedPercent) * (calibration.trim - calibration.min)
            val delta = (numerator + 50) / 100
            calibration.trim - delta
        }
        return raw.coerceIn(calibration.min, calibration.max)
    }

    private fun roundHalfUp(value: Double): Int =
        BigDecimal.valueOf(value).setScale(0, RoundingMode.HALF_UP).toInt()
}
