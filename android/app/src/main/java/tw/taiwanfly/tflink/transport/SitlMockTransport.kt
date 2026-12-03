package tw.taiwanfly.tflink.transport

import kotlinx.coroutines.channels.BufferOverflow
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import tw.taiwanfly.tflink.domain.flight.FlightMode
import tw.taiwanfly.tflink.protocol.mavlink.CommandFactory
import tw.taiwanfly.tflink.protocol.mavlink.MavlinkCodec
import tw.taiwanfly.tflink.protocol.mavlink.MavlinkMessage
import tw.taiwanfly.tflink.protocol.mavlink.MavlinkStreamParser
import tw.taiwanfly.tflink.protocol.tflink.SequenceManager
import tw.taiwanfly.tflink.protocol.tflink.TfFrame
import tw.taiwanfly.tflink.protocol.tflink.TfFrameCodec
import tw.taiwanfly.tflink.protocol.tflink.TfSenderId
import tw.taiwanfly.tflink.protocol.tflink.TfType
import kotlin.math.abs

/**
 * Deterministic SITL / Air XIAO simulation adapter for P03/P05/P09 automated verification:
 * - Validates outer TFLink v0x03 frames, sessionId, and sequence numbers.
 * - Supports configurable simulated packet loss (e.g. 30% loss for T01).
 * - Decodes inner MAVLink 2 RC_CHANNELS_OVERRIDE and COMMAND_LONG frames.
 * - Emits realistic MAVLink 2 COMMAND_ACK, HEARTBEAT, GLOBAL_POSITION_INT, and EXTENDED_SYS_STATE
 *   wrapped in TFLink TELEMETRY_RAW (0x10) frames.
 */
class SitlMockTransport(
    val sessionId: UInt = 0x01020304u,
    var dropEveryNthControlPacket: Int = 0 // e.g. 3 -> ~33% packet loss for T01
) : TfTransport {

    override val name: String = "SITL_MOCK"
    override val isEspNowConstrained: Boolean = false

    private val _state = MutableStateFlow(TransportState.DISCONNECTED)
    override val state: StateFlow<TransportState> = _state.asStateFlow()

    private val _incoming = MutableSharedFlow<ByteArray>(
        replay = 16,
        extraBufferCapacity = 128,
        onBufferOverflow = BufferOverflow.DROP_OLDEST
    )

    private val seqManager = SequenceManager(sessionId = sessionId)
    private val mavParser = MavlinkStreamParser()
    private val forwardedActions = mutableSetOf<UInt>()

    var fcArmed: Boolean = false
        private set
    var fcMode: FlightMode = FlightMode.ALT_HOLD
        private set
    var fcLandedState: UByte = 1u // 1=ON_GROUND, 2=IN_AIR, 4=LANDING
        private set
    var fcRelativeAltMm: Int = 0
        private set

    var lastRcCh1: Int = 1511
        private set
    var lastRcCh2: Int = 1505
        private set
    var lastRcCh3: Int = 1105
        private set
    var lastRcCh4: Int = 1515
        private set
    var lastRcCh5: Int = 65535
        private set
    var lastRcCh7: Int = 65535
        private set

    var emergencyLatchedOnAir: Boolean = false
        private set

    private var txCount: Int = 0
    private var airMavSeq: UByte = 0u

    override suspend fun open(): Result<Unit> = runCatching {
        _state.value = TransportState.CONNECTED
        emitFcHeartbeat(monoMs = 100u)
    }

    override suspend fun sendControlFrame(bytes: ByteArray): Result<Unit> = runCatching {
        check(_state.value == TransportState.CONNECTED) { "SITL mock transport not connected" }
        txCount++
        if (dropEveryNthControlPacket > 0 && (txCount % dropEveryNthControlPacket) == 0) {
            return@runCatching // Simulated packet loss (T01)
        }

        val frame = TfFrameCodec.decode(bytes).getOrThrow()
        if (!seqManager.acceptInbound(frame.sessionId, frame.senderId, frame.type, frame.sequence)) {
            return@runCatching
        }

        when (frame.type) {
            TfType.RC_DATA -> {
                if (!emergencyLatchedOnAir) {
                    applyMavlinkBytes(frame.payload, frame.senderMonoMs)
                }
            }
            TfType.MODE_EVENT -> {
                if (!emergencyLatchedOnAir) {
                    val modeEvt = TfFrameCodec.decodeModeEventPayload(frame.payload).getOrThrow()
                    // M02: Deduplicate mode command by actionId, but ALWAYS update latest RC!
                    if (forwardedActions.add(modeEvt.actionId)) {
                        applyMavlinkBytes(modeEvt.commandFrame, frame.senderMonoMs)
                    }
                    applyMavlinkBytes(modeEvt.rcFrame, frame.senderMonoMs)
                }
            }
            TfType.ACTION_EVENT -> {
                if (!emergencyLatchedOnAir) {
                    val act = TfFrameCodec.decodeActionEventPayload(frame.payload).getOrThrow()
                    if (forwardedActions.add(act.actionId)) {
                        applyMavlinkBytes(act.commandFrame, frame.senderMonoMs)
                    }
                }
            }
            TfType.EMERGENCY_STOP -> {
                val emg = TfFrameCodec.decodeActionEventPayload(frame.payload).getOrThrow()
                emergencyLatchedOnAir = true
                if (forwardedActions.add(emg.actionId)) {
                    applyMavlinkBytes(emg.commandFrame, frame.senderMonoMs)
                }
            }
            else -> Unit
        }
    }

    private fun applyMavlinkBytes(mavBytes: ByteArray, monoMs: UInt) {
        val messages = mavParser.feed(mavBytes)
        for (msg in messages) {
            when (msg) {
                is MavlinkMessage.RcChannelsOverride -> {
                    lastRcCh1 = msg.chan1Raw.toInt()
                    lastRcCh2 = msg.chan2Raw.toInt()
                    lastRcCh3 = msg.chan3Raw.toInt()
                    lastRcCh4 = msg.chan4Raw.toInt()
                    lastRcCh5 = msg.chan5Raw.toInt()
                    lastRcCh7 = msg.chan7Raw.toInt()

                    if (fcArmed && fcMode.isAltitudeHoldCapable) {
                        // Simulate AltHold/Loiter deadzone [1433..1597]
                        if (lastRcCh3 > 1597) {
                            fcRelativeAltMm += 100
                            fcLandedState = 2u // IN_AIR
                        } else if (lastRcCh3 in 1..1432 && fcRelativeAltMm > 0) {
                            fcRelativeAltMm = (fcRelativeAltMm - 100).coerceAtLeast(0)
                            if (fcRelativeAltMm == 0) fcLandedState = 1u
                        }
                    }
                }
                is MavlinkMessage.CommandLong -> {
                    when (msg.command) {
                        CommandFactory.MAV_CMD_COMPONENT_ARM_DISARM -> {
                            val wantArm = msg.param1 > 0.5f
                            val isForceDisarm = !wantArm && abs(msg.param2 - CommandFactory.FORCE_DISARM_MAGIC) < 1.0f
                            if (wantArm) {
                                // RC_OPTIONS=32 low throttle check (lastRcCh3 == 1105)
                                if (lastRcCh3 <= 1105 && !emergencyLatchedOnAir) {
                                    fcArmed = true
                                    emitCommandAck(msg.command, result = 0u, monoMs = monoMs)
                                    emitFcHeartbeat(monoMs = monoMs)
                                } else {
                                    emitCommandAck(msg.command, result = 4u, monoMs = monoMs)
                                }
                            } else if (isForceDisarm || !wantArm) {
                                fcArmed = false
                                fcLandedState = 1u
                                emitCommandAck(msg.command, result = 0u, monoMs = monoMs)
                                emitFcHeartbeat(monoMs = monoMs)
                            }
                        }
                        CommandFactory.MAV_CMD_DO_SET_MODE -> {
                            val newMode = FlightMode.fromCustomMode(msg.param2.toInt())
                            if (newMode != FlightMode.UNKNOWN) {
                                fcMode = newMode
                                if (newMode == FlightMode.LAND && fcLandedState == 2u.toUByte()) {
                                    fcLandedState = 4u // LANDING
                                }
                                emitCommandAck(msg.command, result = 0u, monoMs = monoMs)
                                emitFcHeartbeat(monoMs = monoMs)
                            }
                        }
                    }
                }
                else -> Unit
            }
        }
    }

    fun emitFcHeartbeat(monoMs: UInt) {
        val baseMode: UByte = if (fcArmed) {
            (MavlinkMessage.MAV_MODE_FLAG_SAFETY_ARMED or 0x01).toUByte()
        } else {
            0x01u
        }
        val hbBytes = MavlinkCodec.encodeHeartbeat(
            MavlinkMessage.Heartbeat(
                sysId = 1u,
                compId = 1u,
                customMode = fcMode.customMode.toUInt(),
                type = 2u,
                autopilot = 3u,
                baseMode = baseMode,
                systemStatus = 4u
            ),
            seq = airMavSeq++
        )
        val extBytes = MavlinkCodec.encodeExtendedSysState(
            MavlinkMessage.ExtendedSysState(
                sysId = 1u,
                compId = 1u,
                vtolState = 0u,
                landedState = fcLandedState
            ),
            seq = airMavSeq++
        )
        emitTelemetryPayload(hbBytes + extBytes, monoMs)
    }

    private fun emitCommandAck(command: UShort, result: UByte, monoMs: UInt) {
        val ackBytes = MavlinkCodec.encodeCommandAck(
            MavlinkMessage.CommandAck(
                sysId = 1u,
                compId = 1u,
                command = command,
                result = result
            ),
            seq = airMavSeq++
        )
        emitTelemetryPayload(ackBytes, monoMs)
    }

    private fun emitTelemetryPayload(rawMavBytes: ByteArray, monoMs: UInt) {
        val tf = TfFrame(
            type = TfType.TELEMETRY_RAW,
            flags = 0u,
            senderId = TfSenderId.AIR.id,
            payload = rawMavBytes,
            sequence = seqManager.nextOutboundSequence(TfType.TELEMETRY_RAW),
            sessionId = sessionId,
            senderMonoMs = monoMs
        )
        TfFrameCodec.encode(tf).onSuccess { wire ->
            _incoming.tryEmit(wire)
        }
    }

    override fun incomingFrames(): Flow<ByteArray> = _incoming.asSharedFlow()

    override suspend fun close() {
        _state.value = TransportState.DISCONNECTED
    }
}
