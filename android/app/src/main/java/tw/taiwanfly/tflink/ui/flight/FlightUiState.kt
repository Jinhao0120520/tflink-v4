package tw.taiwanfly.tflink.ui.flight

import tw.taiwanfly.tflink.data.ConnectionConfig
import tw.taiwanfly.tflink.data.FlightLogEntry
import tw.taiwanfly.tflink.data.PreferredControlTransport
import tw.taiwanfly.tflink.data.TelemetrySnapshot
import tw.taiwanfly.tflink.diagnostics.FrameCounterSnapshot
import tw.taiwanfly.tflink.diagnostics.LinkCounterSnapshot
import tw.taiwanfly.tflink.domain.flight.FlightMode
import tw.taiwanfly.tflink.domain.flight.FlightPhase
import tw.taiwanfly.tflink.domain.flight.RcFrame
import tw.taiwanfly.tflink.domain.input.DualJoystickState
import tw.taiwanfly.tflink.video.DecodedVideoFrame
import tw.taiwanfly.tflink.vision.VisionStateSnapshot

data class FlightUiState(
    val phase: FlightPhase = FlightPhase.DISARMED,
    val rcFrame: RcFrame = RcFrame(1511, 1505, 1105, 1515),
    val centerLatched: Boolean = false,
    val emergencyTapCount: Int = 0,
    val emergencyConfirmedByFc: Boolean = false,
    val statusBanner: String = "待命 (CH3=1105μs)",
    val joysticks: DualJoystickState = DualJoystickState(),
    val telemetry: TelemetrySnapshot = TelemetrySnapshot(isDemoMode = true),
    val logs: List<FlightLogEntry> = emptyList(),
    val latestVideoFrame: DecodedVideoFrame? = null,
    val vision: VisionStateSnapshot = VisionStateSnapshot(),
    val linkCounters: LinkCounterSnapshot = LinkCounterSnapshot(),
    val frameCounters: FrameCounterSnapshot = FrameCounterSnapshot(),
    val connectionConfig: ConnectionConfig = ConnectionConfig(),
    val showSettingsModal: Boolean = false
)

sealed interface FlightUiAction {
    data class LeftTouchDown(val pointerId: Int, val normX: Double, val normY: Double) : FlightUiAction
    data class LeftTouchMove(val pointerId: Int, val normX: Double, val normY: Double) : FlightUiAction
    data class LeftTouchUpOrCancel(val pointerId: Int) : FlightUiAction
    data class RightTouchDown(val pointerId: Int, val normX: Double, val normY: Double) : FlightUiAction
    data class RightTouchMove(val pointerId: Int, val normX: Double, val normY: Double) : FlightUiAction
    data class RightTouchUpOrCancel(val pointerId: Int) : FlightUiAction
    data object PressArm : FlightUiAction
    data object PressLand : FlightUiAction
    data class PressMode(val mode: FlightMode) : FlightUiAction
    data object PressEmergencyStopTap : FlightUiAction
    data object ResetEmergencyLock : FlightUiAction
    data object ToggleSettingsModal : FlightUiAction
    data class ToggleDemoMode(val enabled: Boolean) : FlightUiAction
    data class SelectTransport(val transport: PreferredControlTransport) : FlightUiAction
    data class ToggleRightStickVectorMode(val vectorMode: Boolean) : FlightUiAction
    data class ToggleArucoEnabled(val enabled: Boolean) : FlightUiAction
    data object OnActivityPaused : FlightUiAction
}
