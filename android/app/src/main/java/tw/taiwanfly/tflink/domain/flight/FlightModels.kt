package tw.taiwanfly.tflink.domain.flight

import kotlinx.coroutines.flow.StateFlow
import tw.taiwanfly.tflink.domain.input.LeftStickStartZone

enum class FlightPhase {
    DISCONNECTED,
    DISARMED,
    ARMING,
    ARMED_LOW,
    CENTER_APPROACH,
    CENTER_LATCHED,
    CLIMB_REQUEST,
    FLYING,
    LANDING,
    LINK_LOST,
    EMERGENCY_LOCK
}

enum class FlightMode(val customMode: Int, val isAltitudeHoldCapable: Boolean) {
    STABILIZE(0, false),
    ALT_HOLD(2, true),
    LOITER(5, true),
    LAND(9, false),
    UNKNOWN(-1, false);

    companion object {
        fun fromCustomMode(code: Int): FlightMode =
            entries.firstOrNull { it.customMode == code } ?: UNKNOWN
    }
}

enum class LandedState {
    UNDEFINED,
    ON_GROUND,
    IN_AIR,
    TAKEOFF,
    LANDING
}

data class RcFrame(
    val rollUs: Int,
    val pitchUs: Int,
    val throttleUs: Int,
    val yawUs: Int
)

data class FlightObservation(
    val armed: Boolean?,
    val mode: FlightMode?,
    val landed: LandedState?,
    val receivedAtElapsedMs: Long,
    val isFresh: Boolean
)

sealed interface PilotEvent {
    data class TelemetryHeartbeat(val mode: FlightMode, val armed: Boolean, val timeMs: Long) : PilotEvent
    data class TelemetryLandedState(val state: LandedState, val timeMs: Long) : PilotEvent
    data object TelemetryStale : PilotEvent
    data object ArmPressed : PilotEvent
    data object ArmAccepted : PilotEvent
    data class ArmRejected(val reason: String) : PilotEvent
    data object ArmTimeout : PilotEvent
    data class TakeoffTouchDown(val pointerId: Int, val startZone: LeftStickStartZone, val normY: Double) : PilotEvent
    data class TakeoffTouchMove(val pointerId: Int, val normY: Double) : PilotEvent
    data class TakeoffTouchUp(val pointerId: Int) : PilotEvent
    data class TakeoffTouchCancel(val pointerId: Int) : PilotEvent
    data object LandPressed : PilotEvent
    data class ModePressed(val targetMode: FlightMode) : PilotEvent
    data class EmergencyTap(val tapTimeMs: Long) : PilotEvent
    data object ActivityPaused : PilotEvent
    data object LinkLost : PilotEvent
    data object LinkRestored : PilotEvent
    data object DisarmedConfirmed : PilotEvent
    data object ManualResetEmergencyLock : PilotEvent
}

sealed interface OutboundFlightCommand {
    data object RequestArm : OutboundFlightCommand
    data class RequestModeFiveCycle(val targetMode: FlightMode, val actionId: UInt) : OutboundFlightCommand
    data class TriggerEmergencyStop(val actionId: UInt) : OutboundFlightCommand
}

data class FlightDecision(
    val phase: FlightPhase,
    val rcFrame: RcFrame,
    val suppressNormalRc: Boolean,
    val centerLatched: Boolean,
    val emergencyTapCount: Int,
    val emergencyConfirmedByFc: Boolean,
    val outboundCommand: OutboundFlightCommand? = null,
    val statusMessage: String = ""
)

interface Clock {
    fun elapsedMs(): Long
}

interface FlightStateMachine {
    val state: StateFlow<FlightPhase>
    fun reduce(event: PilotEvent, observation: FlightObservation): FlightDecision
}

interface ThrottleMapper {
    fun map(phase: FlightPhase, signedLevelPercent: Int): Int
}

data class JoystickInput(
    val rollRatio: Double = 0.0,
    val pitchRatio: Double = 0.0,
    val throttleLevelPercent: Int = 0,
    val yawLevelPercent: Int = 0
)

data class ControlSnapshot(
    val phase: FlightPhase,
    val rcFrame: RcFrame,
    val centerLatched: Boolean,
    val suppressNormalRc: Boolean,
    val updatedAtElapsedMs: Long
)

interface ControlRepository {
    fun snapshot(): ControlSnapshot
    fun submitJoystick(input: JoystickInput)
}
