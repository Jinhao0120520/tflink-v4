package tw.taiwanfly.tflink.domain.input

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

data class DualJoystickState(
    val left: LeftStickOutput = LeftStickOutput(
        lockedAxis = LockedSingleAxis.UNDETERMINED,
        startZone = LeftStickStartZone.CENTER_REGION,
        throttleLevelPercent = -70,
        yawLevelPercent = 0,
        rawNormalizedX = 0.0,
        rawNormalizedY = -1.0,
        isActive = false,
        levelChanged = false
    ),
    val right: RightStickOutput = RightStickOutput(
        magnitudeLevelPercent = 0,
        rollRatio = 0.0,
        pitchRatio = 0.0,
        rawNormalizedX = 0.0,
        rawNormalizedY = 0.0,
        isActive = false,
        levelChanged = false
    )
)

class InputRepository(
    private val pointerTracker: PointerTracker = PointerTracker(),
    private val leftController: AxisLockController = AxisLockController(),
    private val rightController: DualAxisController = DualAxisController()
) {
    private val _state = MutableStateFlow(DualJoystickState())
    val state: StateFlow<DualJoystickState> = _state.asStateFlow()

    @Synchronized
    fun onLeftDown(pointerId: Int, normX: Double, normY: Double, isCenterLatched: Boolean): Boolean {
        if (!pointerTracker.claimLeft(pointerId)) return false
        val out = leftController.onPointerDown(pointerId, normX, normY, isCenterLatched)
        _state.value = _state.value.copy(left = out)
        return true
    }

    @Synchronized
    fun onLeftMove(pointerId: Int, normX: Double, normY: Double, isCenterLatched: Boolean): Boolean {
        if (!pointerTracker.isLeftOwner(pointerId)) return false
        val out = leftController.onPointerMove(pointerId, normX, normY, isCenterLatched) ?: return false
        _state.value = _state.value.copy(left = out)
        return true
    }

    @Synchronized
    fun onLeftUpOrCancel(pointerId: Int, isCenterLatched: Boolean): Boolean {
        if (!pointerTracker.releaseLeft(pointerId)) return false
        val out = leftController.onPointerUpOrCancel(pointerId) ?: leftController.forceRelease()
        val settled = out.copy(
            throttleLevelPercent = if (isCenterLatched) 0 else -70,
            rawNormalizedY = if (isCenterLatched) 0.0 else -1.0
        )
        _state.value = _state.value.copy(left = settled)
        return true
    }

    @Synchronized
    fun onRightDown(pointerId: Int, normX: Double, normY: Double): Boolean {
        if (!pointerTracker.claimRight(pointerId)) return false
        val out = rightController.onPointerDown(pointerId, normX, normY)
        _state.value = _state.value.copy(right = out)
        return true
    }

    @Synchronized
    fun onRightMove(pointerId: Int, normX: Double, normY: Double): Boolean {
        if (!pointerTracker.isRightOwner(pointerId)) return false
        val out = rightController.onPointerMove(pointerId, normX, normY) ?: return false
        _state.value = _state.value.copy(right = out)
        return true
    }

    @Synchronized
    fun onRightUpOrCancel(pointerId: Int): Boolean {
        if (!pointerTracker.releaseRight(pointerId)) return false
        val out = rightController.onPointerUpOrCancel(pointerId) ?: rightController.forceRelease()
        _state.value = _state.value.copy(right = out)
        return true
    }

    @Synchronized
    fun setRightStickVectorMode(vectorMode: Boolean) {
        rightController.vectorMode = vectorMode
    }

    @Synchronized
    fun releaseAllTouches(isCenterLatched: Boolean) {
        pointerTracker.releaseAll()
        val leftOut = leftController.forceRelease().copy(
            throttleLevelPercent = if (isCenterLatched) 0 else -70,
            rawNormalizedY = if (isCenterLatched) 0.0 else -1.0
        )
        val rightOut = rightController.forceRelease()
        _state.value = DualJoystickState(left = leftOut, right = rightOut)
    }
}
