package tw.taiwanfly.tflink.domain.flight

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import tw.taiwanfly.tflink.domain.aircraft.AircraftProfile
import tw.taiwanfly.tflink.domain.aircraft.AircraftProfiles
import tw.taiwanfly.tflink.domain.aircraft.RcMapper
import tw.taiwanfly.tflink.domain.input.JoystickQuantizer7
import tw.taiwanfly.tflink.protocol.tflink.ActionIdGenerator

/**
 * Pure Kotlin FlightStateMachine implementation (§6.1-§6.5, F01..F09, A01..A05).
 */
class FlightStateMachineImpl(
    private val profile: AircraftProfile = AircraftProfiles.PROFILE_4OO,
    private val throttleMapper: ThrottleMapperImpl = ThrottleMapperImpl(profile),
    private val centerLatch: CenterLatch = CenterLatch(),
    val actionIdGenerator: ActionIdGenerator = ActionIdGenerator(sessionId = 0x01020304u),
    private val emergencyController: EmergencyStopController = EmergencyStopController(actionIdGenerator)
) : FlightStateMachine, ControlRepository {

    private val _state = MutableStateFlow(FlightPhase.DISARMED)
    override val state: StateFlow<FlightPhase> = _state.asStateFlow()

    private var currentJoystick = JoystickInput()
    private var emergencyConfirmedDisarmed: Boolean = false
    private var lastUpdatedMs: Long = 0L

    @Synchronized
    override fun submitJoystick(input: JoystickInput) {
        currentJoystick = input
        val phase = _state.value
        if (phase == FlightPhase.CENTER_LATCHED && input.throttleLevelPercent > 0) {
            _state.value = FlightPhase.CLIMB_REQUEST
        } else if (phase == FlightPhase.CLIMB_REQUEST && input.throttleLevelPercent <= 0) {
            _state.value = FlightPhase.CENTER_LATCHED
        }
    }

    @Synchronized
    override fun snapshot(): ControlSnapshot {
        val phase = _state.value
        val frame = computeCurrentRcFrame(phase)
        return ControlSnapshot(
            phase = phase,
            rcFrame = frame,
            centerLatched = centerLatch.isLatched,
            suppressNormalRc = phase == FlightPhase.EMERGENCY_LOCK || phase == FlightPhase.LINK_LOST,
            updatedAtElapsedMs = lastUpdatedMs
        )
    }

    @Synchronized
    override fun reduce(event: PilotEvent, observation: FlightObservation): FlightDecision {
        lastUpdatedMs = observation.receivedAtElapsedMs
        var outbound: OutboundFlightCommand? = null
        var statusMsg = ""

        // If already in EMERGENCY_LOCK, only Heartbeat(armed=false), DisarmedConfirmed, or ManualReset apply
        if (_state.value == FlightPhase.EMERGENCY_LOCK) {
            when (event) {
                is PilotEvent.TelemetryHeartbeat -> {
                    if (!event.armed) {
                        emergencyConfirmedDisarmed = true
                        statusMsg = "確認停機 (FC Disarmed)"
                    } else {
                        statusMsg = "停機指令已送出／等待飛控確認"
                    }
                }
                is PilotEvent.DisarmedConfirmed -> {
                    emergencyConfirmedDisarmed = true
                    statusMsg = "確認停機 (FC Disarmed)"
                }
                is PilotEvent.ManualResetEmergencyLock -> {
                    if (emergencyConfirmedDisarmed || observation.armed == false) {
                        emergencyController.resetAfterConfirmedDisarm()
                        centerLatch.onDisarmed()
                        emergencyConfirmedDisarmed = false
                        _state.value = FlightPhase.DISARMED
                        statusMsg = "已重置緊急鎖定"
                    } else {
                        statusMsg = "飛控尚未確認 Disarmed，禁止解除緊急鎖定"
                    }
                }
                else -> {
                    statusMsg = if (emergencyConfirmedDisarmed) {
                        "確認停機 (FC Disarmed)"
                    } else {
                        "停機指令已送出／等待飛控確認"
                    }
                }
            }
            return buildDecision(outbound, statusMsg)
        }

        when (event) {
            is PilotEvent.EmergencyTap -> {
                val eval = emergencyController.onTap(event.tapTimeMs)
                if (eval.triggeredNow && eval.actionId != null) {
                    _state.value = FlightPhase.EMERGENCY_LOCK
                    emergencyConfirmedDisarmed = false
                    currentJoystick = JoystickInput()
                    outbound = OutboundFlightCommand.TriggerEmergencyStop(eval.actionId)
                    statusMsg = "停機指令已送出／等待飛控確認"
                } else {
                    statusMsg = "停機連點 ${eval.tapCount}/4"
                }
            }

            is PilotEvent.ArmPressed -> {
                val mode = observation.mode
                if (_state.value != FlightPhase.DISARMED) {
                    statusMsg = "當前狀態 (${_state.value}) 不可重複發起 ARM"
                } else if (!observation.isFresh || mode == null) {
                    statusMsg = "遙測過期或無飛控 HEARTBEAT，拒絕 ARM"
                } else if (!mode.isAltitudeHoldCapable) {
                    statusMsg = "模式 $mode 不支援定高起飛（需 ALT_HOLD 或 LOITER）"
                } else {
                    _state.value = FlightPhase.ARMING
                    currentJoystick = currentJoystick.copy(throttleLevelPercent = -70)
                    outbound = OutboundFlightCommand.RequestArm
                    statusMsg = "解鎖中 (等待飛控 HEARTBEAT 確認)"
                }
            }

            is PilotEvent.ArmAccepted -> {
                // Per §3.5 & §7.1: COMMAND_ACK ACCEPTED alone does NOT transition to ARMED_LOW;
                // must wait for fresh HEARTBEAT with armed=true.
                statusMsg = "飛控已接受 ARM 命令，等待 HEARTBEAT armed=true"
            }

            is PilotEvent.ArmRejected -> {
                if (_state.value == FlightPhase.ARMING) {
                    _state.value = FlightPhase.DISARMED
                    centerLatch.onDisarmed()
                    statusMsg = "ARM 遭拒絕: ${event.reason}"
                }
            }

            is PilotEvent.ArmTimeout -> {
                if (_state.value == FlightPhase.ARMING) {
                    _state.value = FlightPhase.DISARMED
                    centerLatch.onDisarmed()
                    statusMsg = "ARM 逾時未確認"
                }
            }

            is PilotEvent.TelemetryHeartbeat -> {
                if (!event.armed) {
                    centerLatch.onDisarmed()
                    currentJoystick = JoystickInput(throttleLevelPercent = -70)
                    _state.value = FlightPhase.DISARMED
                    statusMsg = "已上鎖 (DISARMED)"
                } else {
                    // FC is armed
                    when (_state.value) {
                        FlightPhase.DISCONNECTED,
                        FlightPhase.DISARMED,
                        FlightPhase.ARMING -> {
                            centerLatch.onArmedConfirmed()
                            currentJoystick = currentJoystick.copy(throttleLevelPercent = -70)
                            _state.value = FlightPhase.ARMED_LOW
                            statusMsg = "已解鎖 (ARMED_LOW 1105μs，請由底部推至中央啟用定高回彈)"
                        }
                        FlightPhase.LANDING -> {
                            if (event.mode.isAltitudeHoldCapable) {
                                // F09: Go-around / abort landing confirmed by FC HEARTBEAT
                                centerLatch.forceLatchedForAbortLanding()
                                currentJoystick = currentJoystick.copy(throttleLevelPercent = 0)
                                _state.value = if (observation.landed == LandedState.IN_AIR) {
                                    FlightPhase.FLYING
                                } else {
                                    FlightPhase.CENTER_LATCHED
                                }
                                statusMsg = "已復飛切回 ${event.mode} (1580μs 中位回彈)"
                            }
                        }
                        else -> {
                            if (event.mode == FlightMode.LAND) {
                                _state.value = FlightPhase.LANDING
                                currentJoystick = currentJoystick.copy(throttleLevelPercent = 0)
                                statusMsg = "降落中 (LANDING)"
                            } else if (!event.mode.isAltitudeHoldCapable) {
                                statusMsg = "警告：飛控切入非定高模式 (${event.mode})"
                            }
                        }
                    }
                }
            }

            is PilotEvent.TelemetryLandedState -> {
                if (event.state == LandedState.IN_AIR &&
                    centerLatch.isLatched &&
                    _state.value != FlightPhase.LANDING &&
                    _state.value != FlightPhase.EMERGENCY_LOCK
                ) {
                    _state.value = FlightPhase.FLYING
                }
            }

            is PilotEvent.TakeoffTouchDown -> {
                if (_state.value == FlightPhase.DISARMED || _state.value == FlightPhase.ARMING) {
                    centerLatch.onPreArmTouchDown(event.pointerId)
                } else if (_state.value == FlightPhase.ARMED_LOW) {
                    val mode = observation.mode
                    if (mode != null && !mode.isAltitudeHoldCapable) {
                        statusMsg = "模式 $mode 不支援定高起飛"
                    } else if (centerLatch.onTakeoffTouchDown(event.pointerId, event.startZone, event.normY)) {
                        _state.value = FlightPhase.CENTER_APPROACH
                        val level = JoystickQuantizer7.quantizeSigned1D(event.normY).coerceAtMost(0)
                        currentJoystick = currentJoystick.copy(throttleLevelPercent = level)
                        statusMsg = "起飛掃桿中 (CENTER_APPROACH)"
                    } else {
                        statusMsg = "請放開並重新由油門底部開始向上推至中央"
                    }
                }
            }

            is PilotEvent.TakeoffTouchMove -> {
                if (_state.value == FlightPhase.CENTER_APPROACH) {
                    val latchedNow = centerLatch.onTakeoffTouchMove(event.pointerId, event.normY)
                    val level = JoystickQuantizer7.quantizeSigned1D(event.normY)
                    if (latchedNow) {
                        currentJoystick = currentJoystick.copy(throttleLevelPercent = level)
                        _state.value = if (level > 0) FlightPhase.CLIMB_REQUEST else FlightPhase.CENTER_LATCHED
                        statusMsg = "中心回彈已鎖定 (1580μs)"
                    } else {
                        currentJoystick = currentJoystick.copy(throttleLevelPercent = level.coerceAtMost(0))
                    }
                } else if (centerLatch.isLatched &&
                    (_state.value == FlightPhase.CENTER_LATCHED ||
                        _state.value == FlightPhase.CLIMB_REQUEST ||
                        _state.value == FlightPhase.FLYING)
                ) {
                    val level = JoystickQuantizer7.quantizeSigned1D(event.normY)
                    currentJoystick = currentJoystick.copy(throttleLevelPercent = level)
                    if (level > 0 && _state.value == FlightPhase.CENTER_LATCHED) {
                        _state.value = FlightPhase.CLIMB_REQUEST
                    } else if (level <= 0 && _state.value == FlightPhase.CLIMB_REQUEST) {
                        _state.value = FlightPhase.CENTER_LATCHED
                    }
                }
            }

            is PilotEvent.TakeoffTouchUp,
            is PilotEvent.TakeoffTouchCancel -> {
                val pid = when (event) {
                    is PilotEvent.TakeoffTouchUp -> event.pointerId
                    is PilotEvent.TakeoffTouchCancel -> event.pointerId
                    else -> -1
                }
                centerLatch.onTakeoffTouchReleaseOrCancel(pid)
                if (_state.value == FlightPhase.CENTER_APPROACH && !centerLatch.isLatched) {
                    _state.value = FlightPhase.ARMED_LOW
                    currentJoystick = currentJoystick.copy(throttleLevelPercent = -70)
                    statusMsg = "未達中央即放手，回復 1105μs"
                } else if (centerLatch.isLatched) {
                    currentJoystick = currentJoystick.copy(throttleLevelPercent = 0)
                    if (_state.value == FlightPhase.CLIMB_REQUEST) {
                        _state.value = if (observation.landed == LandedState.IN_AIR) {
                            FlightPhase.FLYING
                        } else {
                            FlightPhase.CENTER_LATCHED
                        }
                    }
                }
            }

            is PilotEvent.ActivityPaused -> {
                // F07: Activity pause during flight must NEVER drop CH3 to 1105;
                // neutralizes sticks to trim / 1580 if centerLatched.
                currentJoystick = JoystickInput(
                    rollRatio = 0.0,
                    pitchRatio = 0.0,
                    throttleLevelPercent = if (centerLatch.isLatched) 0 else -70,
                    yawLevelPercent = 0
                )
                if (_state.value == FlightPhase.CENTER_APPROACH && !centerLatch.isLatched) {
                    _state.value = FlightPhase.ARMED_LOW
                } else if (_state.value == FlightPhase.CLIMB_REQUEST && centerLatch.isLatched) {
                    _state.value = if (observation.landed == LandedState.IN_AIR) {
                        FlightPhase.FLYING
                    } else {
                        FlightPhase.CENTER_LATCHED
                    }
                }
                statusMsg = "畫面失焦：搖桿已回中立安全輸出"
            }

            is PilotEvent.LandPressed -> {
                val id = actionIdGenerator.nextActionId()
                outbound = OutboundFlightCommand.RequestModeFiveCycle(FlightMode.LAND, id)
                statusMsg = "切換 LAND 模式中 (等待飛控 HEARTBEAT 確認)"
            }

            is PilotEvent.ModePressed -> {
                val id = actionIdGenerator.nextActionId()
                outbound = OutboundFlightCommand.RequestModeFiveCycle(event.targetMode, id)
                statusMsg = "切換 ${event.targetMode} 模式中 (等待飛控 HEARTBEAT 確認)"
            }

            is PilotEvent.LinkLost -> {
                _state.value = FlightPhase.LINK_LOST
                currentJoystick = JoystickInput(
                    rollRatio = 0.0,
                    pitchRatio = 0.0,
                    throttleLevelPercent = if (centerLatch.isLatched) 0 else -70,
                    yawLevelPercent = 0
                )
                statusMsg = "控制鏈路中斷 (LINK_LOST)"
            }

            is PilotEvent.LinkRestored -> {
                if (_state.value == FlightPhase.LINK_LOST) {
                    _state.value = when {
                        observation.armed == true && centerLatch.isLatched -> FlightPhase.CENTER_LATCHED
                        observation.armed == true -> FlightPhase.ARMED_LOW
                        else -> FlightPhase.DISARMED
                    }
                    statusMsg = "控制鏈路已恢復"
                }
            }

            is PilotEvent.DisarmedConfirmed -> {
                centerLatch.onDisarmed()
                currentJoystick = JoystickInput(throttleLevelPercent = -70)
                _state.value = FlightPhase.DISARMED
                statusMsg = "已確認 Disarmed"
            }

            is PilotEvent.TelemetryStale -> {
                statusMsg = "飛控遙測已過期 (Telemetry Stale)"
            }

            is PilotEvent.ManualResetEmergencyLock -> {
                // No-op when not in EMERGENCY_LOCK
            }
        }

        return buildDecision(outbound, statusMsg)
    }

    private fun computeCurrentRcFrame(phase: FlightPhase): RcFrame {
        val rollUs = if (phase == FlightPhase.EMERGENCY_LOCK) {
            profile.rc1.trim
        } else {
            RcMapper.mapSignedRatioToPwm(profile.rc1, currentJoystick.rollRatio)
        }
        val pitchUs = if (phase == FlightPhase.EMERGENCY_LOCK) {
            profile.rc2.trim
        } else {
            RcMapper.mapSignedRatioToPwm(profile.rc2, currentJoystick.pitchRatio)
        }
        val yawUs = if (phase == FlightPhase.EMERGENCY_LOCK || phase == FlightPhase.DISARMED || phase == FlightPhase.ARMING) {
            // Avoid extreme rudder while disarmed/arming per ARMING_RUDDER=2 (§1.1, §4.2)
            profile.rc4.trim
        } else {
            RcMapper.mapSignedLevelPercentToPwm(profile.rc4, currentJoystick.yawLevelPercent)
        }
        val throttleUs = throttleMapper.map(phase, currentJoystick.throttleLevelPercent)

        return RcFrame(
            rollUs = rollUs,
            pitchUs = pitchUs,
            throttleUs = throttleUs,
            yawUs = yawUs
        )
    }

    private fun buildDecision(outbound: OutboundFlightCommand?, statusMsg: String): FlightDecision {
        val phase = _state.value
        return FlightDecision(
            phase = phase,
            rcFrame = computeCurrentRcFrame(phase),
            suppressNormalRc = phase == FlightPhase.EMERGENCY_LOCK || phase == FlightPhase.LINK_LOST,
            centerLatched = centerLatch.isLatched,
            emergencyTapCount = emergencyController.currentTapCount,
            emergencyConfirmedByFc = emergencyConfirmedDisarmed,
            outboundCommand = outbound,
            statusMessage = statusMsg
        )
    }
}
