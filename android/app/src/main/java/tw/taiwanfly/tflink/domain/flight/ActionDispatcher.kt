package tw.taiwanfly.tflink.domain.flight

/**
 * Coordinates one-shot commands and 5-cycle redundant mode switches (§7.2, M01):
 * - When a mode switch (or LAND) is requested, schedules 5 consecutive control ticks
 *   carrying the same actionId and targetMode alongside each tick's fresh RcFrame.
 * - When Emergency Stop is triggered, pre-empts any pending mode or arm requests.
 */
class ActionDispatcher {

    data class PendingModeBurst(
        val actionId: UInt,
        val targetMode: FlightMode,
        val remainingCycles: Int
    )

    private var pendingArmActionId: UInt? = null
    private var pendingModeBurst: PendingModeBurst? = null
    private var emergencyActionId: UInt? = null
    private var emergencyRemainingRedundancy: Int = 0

    @Synchronized
    fun enqueueCommand(command: OutboundFlightCommand, armActionIdProvider: () -> UInt) {
        when (command) {
            is OutboundFlightCommand.TriggerEmergencyStop -> {
                pendingArmActionId = null
                pendingModeBurst = null
                emergencyActionId = command.actionId
                emergencyRemainingRedundancy = EMERGENCY_REDUNDANT_SENDS
            }
            is OutboundFlightCommand.RequestArm -> {
                if (emergencyActionId == null) {
                    pendingArmActionId = armActionIdProvider()
                }
            }
            is OutboundFlightCommand.RequestModeFiveCycle -> {
                if (emergencyActionId == null) {
                    pendingModeBurst = PendingModeBurst(
                        actionId = command.actionId,
                        targetMode = command.targetMode,
                        remainingCycles = MODE_EVENT_BURST_CYCLES
                    )
                }
            }
        }
    }

    sealed interface TickDispatchPlan {
        data class SendEmergency(val actionId: UInt) : TickDispatchPlan
        data class SendArm(val actionId: UInt, val rcFrame: RcFrame) : TickDispatchPlan
        data class SendModeWithRc(val actionId: UInt, val targetMode: FlightMode, val rcFrame: RcFrame) : TickDispatchPlan
        data class SendNormalRc(val rcFrame: RcFrame) : TickDispatchPlan
        data object IdleAfterEmergency : TickDispatchPlan
    }

    @Synchronized
    fun nextTickPlan(currentRc: RcFrame): TickDispatchPlan {
        val emgId = emergencyActionId
        if (emgId != null) {
            return if (emergencyRemainingRedundancy > 0) {
                emergencyRemainingRedundancy--
                TickDispatchPlan.SendEmergency(emgId)
            } else {
                TickDispatchPlan.IdleAfterEmergency
            }
        }

        val armId = pendingArmActionId
        if (armId != null) {
            pendingArmActionId = null
            return TickDispatchPlan.SendArm(armId, currentRc)
        }

        val burst = pendingModeBurst
        if (burst != null && burst.remainingCycles > 0) {
            val nextRemaining = burst.remainingCycles - 1
            pendingModeBurst = if (nextRemaining > 0) {
                burst.copy(remainingCycles = nextRemaining)
            } else {
                null
            }
            return TickDispatchPlan.SendModeWithRc(
                actionId = burst.actionId,
                targetMode = burst.targetMode,
                rcFrame = currentRc
            )
        }

        return TickDispatchPlan.SendNormalRc(currentRc)
    }

    @Synchronized
    fun hasPendingCommand(): Boolean {
        val emgId = emergencyActionId
        if (emgId != null && emergencyRemainingRedundancy > 0) return true
        if (pendingArmActionId != null) return true
        val burst = pendingModeBurst
        if (burst != null && burst.remainingCycles > 0) return true
        return false
    }

    @Synchronized
    fun reset() {
        pendingArmActionId = null
        pendingModeBurst = null
        emergencyActionId = null
        emergencyRemainingRedundancy = 0
    }

    companion object {
        const val MODE_EVENT_BURST_CYCLES: Int = 5
        const val EMERGENCY_REDUNDANT_SENDS: Int = 5
    }
}
