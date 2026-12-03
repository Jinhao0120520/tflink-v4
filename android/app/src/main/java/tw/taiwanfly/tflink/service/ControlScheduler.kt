package tw.taiwanfly.tflink.service

import tw.taiwanfly.tflink.diagnostics.LinkCounters
import tw.taiwanfly.tflink.domain.flight.ActionDispatcher
import tw.taiwanfly.tflink.domain.flight.Clock
import tw.taiwanfly.tflink.domain.flight.ControlRepository
import tw.taiwanfly.tflink.domain.flight.FlightMode
import tw.taiwanfly.tflink.domain.flight.OutboundFlightCommand
import tw.taiwanfly.tflink.protocol.mavlink.CommandFactory
import tw.taiwanfly.tflink.protocol.mavlink.RcOverrideFactory
import tw.taiwanfly.tflink.protocol.tflink.ActionIdGenerator
import tw.taiwanfly.tflink.protocol.tflink.SequenceManager
import tw.taiwanfly.tflink.protocol.tflink.TfFrame
import tw.taiwanfly.tflink.protocol.tflink.TfFrameCodec
import tw.taiwanfly.tflink.protocol.tflink.TfSenderId
import tw.taiwanfly.tflink.protocol.tflink.TfType
import tw.taiwanfly.tflink.transport.TfTransport
import java.util.concurrent.atomic.AtomicReference

/**
 * 50Hz fixed-deadline control scheduler (§8.4, §11.5, P03, M01, T01):
 * - Injects Clock, TfTransport, ControlRepository, ActionDispatcher, SequenceManager, LinkCounters.
 * - Uses single-latest-RC slot overwrite if a prior normal RC frame was still pending dispatch.
 * - Emits 5 consecutive MODE_EVENT frames on mode switch/LAND, each embedding the tick's fresh RcFrame.
 * - Sends EMERGENCY_STOP ahead of normal RC and stops normal RC emission once latched.
 */
class ControlScheduler(
    sessionId: UInt,
    private val clock: Clock,
    private val controlRepository: ControlRepository,
    private var transport: TfTransport,
    private var sequenceManager: SequenceManager = SequenceManager(sessionId),
    private var actionIdGenerator: ActionIdGenerator =
        (controlRepository as? tw.taiwanfly.tflink.domain.flight.FlightStateMachineImpl)?.actionIdGenerator
            ?: ActionIdGenerator(sessionId),
    private val actionDispatcher: ActionDispatcher = ActionDispatcher(),
    val counters: LinkCounters = LinkCounters(),
    val targetPeriodMs: Long = 20L // 50 Hz
) {
    var sessionId: UInt = sessionId
        private set

    private var mavlinkSeq: UByte = 0u
    private var nextDeadlineMs: Long = -1L
    private val pendingNormalRcSlot = AtomicReference<ByteArray?>(null)

    fun submitCommand(command: OutboundFlightCommand) {
        actionDispatcher.enqueueCommand(command) {
            actionIdGenerator.nextActionId()
        }
    }

    fun hasPendingCommand(): Boolean = actionDispatcher.hasPendingCommand()

    fun resetEmergencyLock() {
        actionDispatcher.reset()
    }

    fun rotateSessionAndTransport(newSessionId: UInt, newTransport: TfTransport) {
        require(newSessionId != 0u) { "newSessionId must be non-zero" }
        sessionId = newSessionId
        transport = newTransport
        sequenceManager = SequenceManager(newSessionId)
        actionIdGenerator = ActionIdGenerator(newSessionId)
        pendingNormalRcSlot.set(null)
    }

    /**
     * Executes one scheduler tick at clock.elapsedMs(), recording scheduler lateness drift
     * and transmitting the resulting TFLink v0x03 frame over [transport].
     */
    suspend fun runSingleTick(): ByteArray? {
        val nowMs = clock.elapsedMs()
        if (nextDeadlineMs < 0L) {
            nextDeadlineMs = nowMs + targetPeriodMs
        } else {
            val driftMs = (nowMs - nextDeadlineMs).coerceAtLeast(0L).toDouble()
            counters.recordSchedulerDrift(driftMs)
            nextDeadlineMs += targetPeriodMs
            if (nextDeadlineMs < nowMs) {
                nextDeadlineMs = nowMs + targetPeriodMs
            }
        }

        val snap = controlRepository.snapshot()
        val plan = actionDispatcher.nextTickPlan(snap.rcFrame)

        return when (plan) {
            is ActionDispatcher.TickDispatchPlan.SendEmergency -> {
                pendingNormalRcSlot.set(null)
                val forceDisarmMav = CommandFactory.createForceDisarmCommandBytes(mavlinkSeq++)
                val payload = TfFrameCodec.encodeActionEventPayload(plan.actionId, forceDisarmMav)
                val tf = TfFrame(
                    type = TfType.EMERGENCY_STOP,
                    flags = 0u,
                    senderId = TfSenderId.APP.id,
                    payload = payload,
                    sequence = sequenceManager.nextOutboundSequence(TfType.EMERGENCY_STOP),
                    sessionId = sessionId,
                    senderMonoMs = nowMs.toUInt()
                )
                val encoded = TfFrameCodec.encode(tf, espNowOnly = transport.isEspNowConstrained).getOrThrow()
                transport.sendControlFrame(encoded)
                counters.incTxEmergency()
                encoded
            }

            is ActionDispatcher.TickDispatchPlan.SendArm -> {
                val armMav = CommandFactory.createArmCommandBytes(mavlinkSeq++)
                val payload = TfFrameCodec.encodeActionEventPayload(plan.actionId, armMav)
                val tf = TfFrame(
                    type = TfType.ACTION_EVENT,
                    flags = 0u,
                    senderId = TfSenderId.APP.id,
                    payload = payload,
                    sequence = sequenceManager.nextOutboundSequence(TfType.ACTION_EVENT),
                    sessionId = sessionId,
                    senderMonoMs = nowMs.toUInt()
                )
                val encoded = TfFrameCodec.encode(tf, espNowOnly = transport.isEspNowConstrained).getOrThrow()
                transport.sendControlFrame(encoded)
                counters.incTxAction()
                encoded
            }

            is ActionDispatcher.TickDispatchPlan.SendModeWithRc -> {
                val modeMav = CommandFactory.createSetModeCommandBytes(plan.targetMode, mavlinkSeq++)
                val rcMav = RcOverrideFactory.createRcOverrideBytes(plan.rcFrame, mavlinkSeq++)
                val payload = TfFrameCodec.encodeModeEventPayload(plan.actionId, modeMav, rcMav)
                val tf = TfFrame(
                    type = TfType.MODE_EVENT,
                    flags = 0u,
                    senderId = TfSenderId.APP.id,
                    payload = payload,
                    sequence = sequenceManager.nextOutboundSequence(TfType.MODE_EVENT),
                    sessionId = sessionId,
                    senderMonoMs = nowMs.toUInt()
                )
                val encoded = TfFrameCodec.encode(tf, espNowOnly = transport.isEspNowConstrained).getOrThrow()
                transport.sendControlFrame(encoded)
                counters.incTxMode()
                encoded
            }

            is ActionDispatcher.TickDispatchPlan.SendNormalRc -> {
                if (snap.suppressNormalRc) {
                    pendingNormalRcSlot.set(null)
                    return null
                }
                val rcMav = RcOverrideFactory.createRcOverrideBytes(plan.rcFrame, mavlinkSeq++)
                val tf = TfFrame(
                    type = TfType.RC_DATA,
                    flags = 0u,
                    senderId = TfSenderId.APP.id,
                    payload = rcMav,
                    sequence = sequenceManager.nextOutboundSequence(TfType.RC_DATA),
                    sessionId = sessionId,
                    senderMonoMs = nowMs.toUInt()
                )
                val encoded = TfFrameCodec.encode(tf, espNowOnly = transport.isEspNowConstrained).getOrThrow()
                if (pendingNormalRcSlot.getAndSet(encoded) != null) {
                    counters.incReplacedRc()
                }
                val toSend = pendingNormalRcSlot.getAndSet(null) ?: encoded
                transport.sendControlFrame(toSend)
                counters.incTxControl()
                toSend
            }

            is ActionDispatcher.TickDispatchPlan.IdleAfterEmergency -> null
        }
    }

    fun requestModeSwitch(targetMode: FlightMode) {
        val id = actionIdGenerator.nextActionId()
        submitCommand(OutboundFlightCommand.RequestModeFiveCycle(targetMode, id))
    }
}
