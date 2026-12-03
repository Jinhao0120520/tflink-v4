package tw.taiwanfly.tflink.domain.input

import kotlin.math.abs

enum class LockedSingleAxis {
    UNDETERMINED,
    THROTTLE_VERTICAL,
    YAW_HORIZONTAL
}

enum class LeftStickStartZone {
    CENTER_REGION,
    BOTTOM_TAKEOFF_ROI,
    HORIZONTAL_YAW_ROI
}

data class LeftStickOutput(
    val lockedAxis: LockedSingleAxis,
    val startZone: LeftStickStartZone,
    val throttleLevelPercent: Int,
    val yawLevelPercent: Int,
    val rawNormalizedX: Double,
    val rawNormalizedY: Double,
    val isActive: Boolean,
    val levelChanged: Boolean
)

/**
 * Left joystick single-axis lock controller (§4.2):
 * - Once movement exceeds deadzone (5%), locks onto either THROTTLE_VERTICAL or YAW_HORIZONTAL
 *   for the remainder of the gesture until pointer release/cancel.
 * - The non-locked axis is strictly forced to 0 (Q03).
 * - Separates non-overlapping start hit regions for bottom takeoff sweep vs horizontal Yaw when unlatched.
 */
class AxisLockController(
    private val quantizer: JoystickQuantizer7 = JoystickQuantizer7()
) {
    private var activePointerId: Int? = null
    private var lockedAxis: LockedSingleAxis = LockedSingleAxis.UNDETERMINED
    private var startZone: LeftStickStartZone = LeftStickStartZone.CENTER_REGION
    private var originX: Double = 0.0
    private var originY: Double = 0.0

    fun onPointerDown(
        pointerId: Int,
        normalizedX: Double,
        normalizedY: Double,
        isCenterLatched: Boolean
    ): LeftStickOutput {
        activePointerId = pointerId
        quantizer.reset()
        val x = normalizedX.coerceIn(-1.0, 1.0)
        val y = normalizedY.coerceIn(-1.0, 1.0)

        startZone = if (isCenterLatched) {
            LeftStickStartZone.CENTER_REGION
        } else {
            classifyUnlatchedStartZone(x, y)
        }

        // When unlatched and starting in BOTTOM_TAKEOFF_ROI, lock immediately to vertical axis
        // and measure y directly in [-1.0 (bottom), +1.0 (top)]
        lockedAxis = when (startZone) {
            LeftStickStartZone.BOTTOM_TAKEOFF_ROI -> LockedSingleAxis.THROTTLE_VERTICAL
            LeftStickStartZone.HORIZONTAL_YAW_ROI -> LockedSingleAxis.YAW_HORIZONTAL
            LeftStickStartZone.CENTER_REGION -> LockedSingleAxis.UNDETERMINED
        }
        originX = if (isCenterLatched) 0.0 else x
        originY = if (isCenterLatched) 0.0 else y

        return evaluate(x, y, isCenterLatched)
    }

    fun onPointerMove(
        pointerId: Int,
        normalizedX: Double,
        normalizedY: Double,
        isCenterLatched: Boolean
    ): LeftStickOutput? {
        if (activePointerId != pointerId) return null
        val x = normalizedX.coerceIn(-1.0, 1.0)
        val y = normalizedY.coerceIn(-1.0, 1.0)
        return evaluate(x, y, isCenterLatched)
    }

    fun onPointerUpOrCancel(pointerId: Int): LeftStickOutput? {
        if (activePointerId != pointerId) return null
        return resetToNeutral()
    }

    fun forceRelease(): LeftStickOutput = resetToNeutral()

    private fun resetToNeutral(): LeftStickOutput {
        activePointerId = null
        lockedAxis = LockedSingleAxis.UNDETERMINED
        startZone = LeftStickStartZone.CENTER_REGION
        quantizer.reset()
        return LeftStickOutput(
            lockedAxis = LockedSingleAxis.UNDETERMINED,
            startZone = LeftStickStartZone.CENTER_REGION,
            throttleLevelPercent = 0,
            yawLevelPercent = 0,
            rawNormalizedX = 0.0,
            rawNormalizedY = 0.0,
            isActive = false,
            levelChanged = false
        )
    }

    private fun evaluate(x: Double, y: Double, isCenterLatched: Boolean): LeftStickOutput {
        val dx = x
        val dy = y

        if (lockedAxis == LockedSingleAxis.UNDETERMINED) {
            val ax = abs(dx)
            val ay = abs(dy)
            if (maxOf(ax, ay) >= DEADZONE_RADIUS) {
                lockedAxis = if (ay >= ax) {
                    LockedSingleAxis.THROTTLE_VERTICAL
                } else {
                    LockedSingleAxis.YAW_HORIZONTAL
                }
            }
        }

        return when (lockedAxis) {
            LockedSingleAxis.UNDETERMINED -> {
                val step = quantizer.updateMagnitude(0.0)
                LeftStickOutput(
                    lockedAxis = LockedSingleAxis.UNDETERMINED,
                    startZone = startZone,
                    throttleLevelPercent = if (isCenterLatched) 0 else -70,
                    yawLevelPercent = 0,
                    rawNormalizedX = x,
                    rawNormalizedY = y,
                    isActive = true,
                    levelChanged = step.levelChanged
                )
            }
            LockedSingleAxis.THROTTLE_VERTICAL -> {
                val step = quantizer.updateMagnitude(abs(dy))
                val signedLevel = when {
                    step.levelPercent == 0 -> 0
                    dy > 0.0 -> step.levelPercent
                    else -> -step.levelPercent
                }
                LeftStickOutput(
                    lockedAxis = LockedSingleAxis.THROTTLE_VERTICAL,
                    startZone = startZone,
                    throttleLevelPercent = signedLevel,
                    yawLevelPercent = 0,
                    rawNormalizedX = x,
                    rawNormalizedY = y,
                    isActive = true,
                    levelChanged = step.levelChanged
                )
            }
            LockedSingleAxis.YAW_HORIZONTAL -> {
                val step = quantizer.updateMagnitude(abs(dx))
                val signedYaw = when {
                    step.levelPercent == 0 -> 0
                    dx > 0.0 -> step.levelPercent
                    else -> -step.levelPercent
                }
                LeftStickOutput(
                    lockedAxis = LockedSingleAxis.YAW_HORIZONTAL,
                    startZone = startZone,
                    throttleLevelPercent = if (isCenterLatched) 0 else -70,
                    yawLevelPercent = signedYaw,
                    rawNormalizedX = x,
                    rawNormalizedY = y,
                    isActive = true,
                    levelChanged = step.levelChanged
                )
            }
        }
    }

    companion object {
        const val DEADZONE_RADIUS: Double = 0.05
        const val BOTTOM_ROI_MAX_Y: Double = -0.65
        const val BOTTOM_ROI_MAX_ABS_X: Double = 0.35
        const val HORIZONTAL_YAW_BAND_MAX_ABS_Y: Double = 0.35

        /**
         * Non-overlapping hit regions when unlatched (§4.2):
         * - Bottom takeoff ROI: y <= -0.65 and |x| <= 0.35
         * - Horizontal Yaw ROI: |y| <= 0.35 and |x| >= 0.05
         */
        fun classifyUnlatchedStartZone(x: Double, y: Double): LeftStickStartZone {
            return when {
                y <= BOTTOM_ROI_MAX_Y && abs(x) <= BOTTOM_ROI_MAX_ABS_X ->
                    LeftStickStartZone.BOTTOM_TAKEOFF_ROI
                abs(y) <= HORIZONTAL_YAW_BAND_MAX_ABS_Y && abs(x) >= DEADZONE_RADIUS ->
                    LeftStickStartZone.HORIZONTAL_YAW_ROI
                else ->
                    LeftStickStartZone.CENTER_REGION
            }
        }
    }
}
