package tw.taiwanfly.tflink.ui.flight

import androidx.lifecycle.ViewModel
import androidx.lifecycle.ViewModelProvider
import androidx.lifecycle.viewModelScope
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import tw.taiwanfly.tflink.data.FakeTelemetryRepository
import tw.taiwanfly.tflink.data.FlightLogRepository
import tw.taiwanfly.tflink.data.PreferredControlTransport
import tw.taiwanfly.tflink.data.SettingsRepository
import tw.taiwanfly.tflink.data.TelemetryRepository
import tw.taiwanfly.tflink.diagnostics.FrameCounters
import tw.taiwanfly.tflink.diagnostics.LinkCounters
import tw.taiwanfly.tflink.diagnostics.SystemMonotonicClock
import tw.taiwanfly.tflink.domain.flight.Clock
import tw.taiwanfly.tflink.domain.flight.FlightDecision
import tw.taiwanfly.tflink.domain.flight.FlightMode
import tw.taiwanfly.tflink.domain.flight.FlightPhase
import tw.taiwanfly.tflink.domain.flight.FlightStateMachineImpl
import tw.taiwanfly.tflink.domain.flight.JoystickInput
import tw.taiwanfly.tflink.domain.flight.LandedState
import tw.taiwanfly.tflink.domain.flight.PilotEvent
import tw.taiwanfly.tflink.domain.input.AxisLockController
import tw.taiwanfly.tflink.domain.input.InputRepository
import tw.taiwanfly.tflink.protocol.mavlink.MavlinkMessage
import tw.taiwanfly.tflink.service.ControlScheduler
import tw.taiwanfly.tflink.service.LinkHealthMonitor
import tw.taiwanfly.tflink.service.TelemetryVideoIngestPipeline
import tw.taiwanfly.tflink.transport.SitlMockTransport
import tw.taiwanfly.tflink.transport.TfTransport
import tw.taiwanfly.tflink.transport.TransportManager
import tw.taiwanfly.tflink.transport.UdpTransport
import tw.taiwanfly.tflink.transport.UsbCdcTransport
import tw.taiwanfly.tflink.video.VideoFrameAssembler
import tw.taiwanfly.tflink.video.VideoRepository
import tw.taiwanfly.tflink.vision.VisionRepository

/**
 * FlightViewModel (§11.3, P02..P09):
 * Coordinates pilot touch/action intents, 50Hz ControlScheduler, dual-transport TransportManager
 * (Wi-Fi UDP + USB ESP-NOW + SITL Mock), incoming TELEMETRY_RAW / VIDEO_FRAME_CHUNK pipelines,
 * and OpenCV/ArUco 2D/3D VisionRepository without blocking UI recomposition.
 */
class FlightViewModel(
    private val clock: Clock = SystemMonotonicClock,
    private val inputRepository: InputRepository = InputRepository(),
    val stateMachine: FlightStateMachineImpl = FlightStateMachineImpl(),
    val telemetryRepository: TelemetryRepository = FakeTelemetryRepository(initialElapsedMs = 1000L),
    val logRepository: FlightLogRepository = FlightLogRepository(),
    val settingsRepository: SettingsRepository = SettingsRepository(),
    val frameCounters: FrameCounters = FrameCounters(),
    val linkCounters: LinkCounters = LinkCounters(),
    val videoRepository: VideoRepository = VideoRepository(frameCounters),
    val visionRepository: VisionRepository = VisionRepository(counters = frameCounters),
    initialSessionId: UInt = 0x01020304u,
    val udpTransport: TfTransport = UdpTransport(
        wifiNetworkProvider = { tw.taiwanfly.tflink.TFLinkApplication.findActiveWifiNetwork() }
    ),
    val usbTransport: TfTransport = UsbCdcTransport(
        endpoint = tw.taiwanfly.tflink.TFLinkApplication.appContext?.let {
            tw.taiwanfly.tflink.transport.AndroidUsbSerialEndpoint(it)
        } ?: tw.taiwanfly.tflink.transport.NoOpUsbSerialEndpoint
    ),
    val sitlTransport: SitlMockTransport = SitlMockTransport(sessionId = initialSessionId)
) : ViewModel() {

    /**
     * Explicit public Java no-arg constructor required because primary constructor has a UInt
     * inline value class parameter, which otherwise prevents Kotlin from emitting `<init>()V`
     * for Android's ViewModelProvider reflection.
     */
    constructor() : this(clock = SystemMonotonicClock)

    val transportManager = TransportManager(
        activeSessionId = initialSessionId,
        udpTransport = udpTransport,
        usbEspNowTransport = usbTransport,
        sitlMockTransport = sitlTransport
    )

    val controlScheduler = ControlScheduler(
        sessionId = initialSessionId,
        clock = clock,
        controlRepository = stateMachine,
        transport = transportManager.activeControlTransport,
        counters = linkCounters
    )

    val linkHealthMonitor = LinkHealthMonitor(
        clock = clock,
        telemetryRepository = telemetryRepository,
        telemetryStaleThresholdMs = 1000L
    )

    private var ingestPipeline = buildIngestPipeline(initialSessionId)
    private val videoAssembler = VideoFrameAssembler(frameCounters)

    private var lastDecision: FlightDecision? = null
    private var showSettingsModalFlag: Boolean = false
    private val _uiState = MutableStateFlow(buildCurrentUiState(lastDecision = null))
    val uiState: StateFlow<FlightUiState> = _uiState.asStateFlow()

    private var runtimeLoopsJob: Job? = null
    private var nextSessionCounter: UInt = initialSessionId

    private fun buildIngestPipeline(sessionId: UInt): TelemetryVideoIngestPipeline {
        return TelemetryVideoIngestPipeline(
            sessionId = sessionId,
            clock = clock,
            telemetryRepository = telemetryRepository,
            flightLogRepository = logRepository,
            linkCounters = linkCounters,
            frameCounters = frameCounters,
            videoRepository = videoRepository
        )
    }

    fun onAction(action: FlightUiAction) {
        val nowMs = clock.elapsedMs()
        val obs = telemetryRepository.telemetry.value.toFlightObservation(nowMs)

        when (action) {
            is FlightUiAction.LeftTouchDown -> {
                val isLatched = stateMachine.snapshot().centerLatched
                if (inputRepository.onLeftDown(action.pointerId, action.normX, action.normY, isLatched)) {
                    val startZone = AxisLockController.classifyUnlatchedStartZone(action.normX, action.normY)
                    val d = stateMachine.reduce(
                        PilotEvent.TakeoffTouchDown(action.pointerId, startZone, action.normY),
                        obs
                    )
                    dispatchDecision(d)
                    syncJoystickToStateMachine()
                }
            }
            is FlightUiAction.LeftTouchMove -> {
                val isLatched = stateMachine.snapshot().centerLatched
                if (inputRepository.onLeftMove(action.pointerId, action.normX, action.normY, isLatched)) {
                    val d = stateMachine.reduce(
                        PilotEvent.TakeoffTouchMove(action.pointerId, action.normY),
                        obs
                    )
                    dispatchDecision(d)
                    if (!isLatched && stateMachine.snapshot().centerLatched) {
                        logRepository.append("INFO", d.statusMessage, nowMs)
                    }
                    syncJoystickToStateMachine()
                }
            }
            is FlightUiAction.LeftTouchUpOrCancel -> {
                val isLatched = stateMachine.snapshot().centerLatched
                if (inputRepository.onLeftUpOrCancel(action.pointerId, isLatched)) {
                    val d = stateMachine.reduce(
                        PilotEvent.TakeoffTouchUp(action.pointerId),
                        obs
                    )
                    dispatchDecision(d)
                    syncJoystickToStateMachine()
                }
            }
            is FlightUiAction.RightTouchDown -> {
                if (inputRepository.onRightDown(action.pointerId, action.normX, action.normY)) {
                    syncJoystickToStateMachine()
                }
            }
            is FlightUiAction.RightTouchMove -> {
                if (inputRepository.onRightMove(action.pointerId, action.normX, action.normY)) {
                    syncJoystickToStateMachine()
                }
            }
            is FlightUiAction.RightTouchUpOrCancel -> {
                if (inputRepository.onRightUpOrCancel(action.pointerId)) {
                    syncJoystickToStateMachine()
                }
            }
            is FlightUiAction.PressArm -> {
                val d = stateMachine.reduce(PilotEvent.ArmPressed, obs)
                dispatchDecision(d)
                logRepository.append("CMD", d.statusMessage, nowMs)
                if (telemetryRepository.telemetry.value.isDemoMode && d.phase == FlightPhase.ARMING) {
                    telemetryRepository.updateSnapshot {
                        it.copy(armed = true, lastHeartbeatElapsedMs = nowMs)
                    }
                    val updatedObs = telemetryRepository.telemetry.value.toFlightObservation(nowMs)
                    val hbDecision = stateMachine.reduce(
                        PilotEvent.TelemetryHeartbeat(updatedObs.mode ?: FlightMode.ALT_HOLD, true, nowMs),
                        updatedObs
                    )
                    dispatchDecision(hbDecision)
                }
            }
            is FlightUiAction.PressLand -> {
                val d = stateMachine.reduce(PilotEvent.LandPressed, obs)
                dispatchDecision(d)
                logRepository.append("CMD", d.statusMessage, nowMs)
                if (telemetryRepository.telemetry.value.isDemoMode) {
                    telemetryRepository.updateSnapshot {
                        it.copy(mode = FlightMode.LAND, landedState = LandedState.LANDING, lastHeartbeatElapsedMs = nowMs)
                    }
                    val updatedObs = telemetryRepository.telemetry.value.toFlightObservation(nowMs)
                    val hbDecision = stateMachine.reduce(
                        PilotEvent.TelemetryHeartbeat(FlightMode.LAND, updatedObs.armed ?: false, nowMs),
                        updatedObs
                    )
                    dispatchDecision(hbDecision)
                }
            }
            is FlightUiAction.PressMode -> {
                val d = stateMachine.reduce(PilotEvent.ModePressed(action.mode), obs)
                dispatchDecision(d)
                logRepository.append("CMD", d.statusMessage, nowMs)
                if (telemetryRepository.telemetry.value.isDemoMode) {
                    telemetryRepository.updateSnapshot {
                        it.copy(mode = action.mode, lastHeartbeatElapsedMs = nowMs)
                    }
                    val updatedObs = telemetryRepository.telemetry.value.toFlightObservation(nowMs)
                    val hbDecision = stateMachine.reduce(
                        PilotEvent.TelemetryHeartbeat(action.mode, updatedObs.armed ?: false, nowMs),
                        updatedObs
                    )
                    dispatchDecision(hbDecision)
                }
            }
            is FlightUiAction.PressEmergencyStopTap -> {
                val d = stateMachine.reduce(PilotEvent.EmergencyTap(nowMs), obs)
                dispatchDecision(d)
                logRepository.append("EMG", d.statusMessage, nowMs)
                if (telemetryRepository.telemetry.value.isDemoMode && d.phase == FlightPhase.EMERGENCY_LOCK) {
                    telemetryRepository.updateSnapshot {
                        it.copy(armed = false, landedState = LandedState.ON_GROUND, lastHeartbeatElapsedMs = nowMs)
                    }
                    val updatedObs = telemetryRepository.telemetry.value.toFlightObservation(nowMs)
                    val hbDecision = stateMachine.reduce(
                        PilotEvent.TelemetryHeartbeat(updatedObs.mode ?: FlightMode.ALT_HOLD, false, nowMs),
                        updatedObs
                    )
                    dispatchDecision(hbDecision)
                }
            }
            is FlightUiAction.ResetEmergencyLock -> {
                val d = stateMachine.reduce(PilotEvent.ManualResetEmergencyLock, obs)
                if (d.phase == FlightPhase.DISARMED) {
                    controlScheduler.resetEmergencyLock()
                }
                dispatchDecision(d)
                logRepository.append("INFO", d.statusMessage, nowMs)
            }
            is FlightUiAction.ToggleSettingsModal -> {
                showSettingsModalFlag = !showSettingsModalFlag
                refreshUiState()
                return
            }
            is FlightUiAction.ToggleDemoMode -> {
                telemetryRepository.updateSnapshot { it.copy(isDemoMode = action.enabled) }
                logRepository.append("INFO", if (action.enabled) "已切換至 DEMO 離線預覽模式" else "已切換至 實機/SITL 連線模式", nowMs)
            }
            is FlightUiAction.SelectTransport -> {
                settingsRepository.update { it.copy(preferredTransport = action.transport) }
                nextSessionCounter += 1u
                if (nextSessionCounter == 0u) nextSessionCounter = 1u
                val rotatedSession = nextSessionCounter
                logRepository.append("LINK", "控制鏈路已切換至 ${action.transport} (session=0x${rotatedSession.toString(16)})", nowMs)
                viewModelScope.launch(kotlinx.coroutines.Dispatchers.Default) {
                    runCatching {
                        transportManager.switchControlTransport(action.transport, rotatedSession)
                        controlScheduler.rotateSessionAndTransport(rotatedSession, transportManager.activeControlTransport)
                        ingestPipeline = buildIngestPipeline(rotatedSession)
                        refreshUiState()
                    }
                }
            }
            is FlightUiAction.ToggleRightStickVectorMode -> {
                settingsRepository.update { it.copy(rightStickVectorMode = action.vectorMode) }
                inputRepository.setRightStickVectorMode(action.vectorMode)
                logRepository.append("CFG", if (action.vectorMode) "右搖桿設為雙軸向量模式" else "右搖桿設為單軸鎖定模式", nowMs)
            }
            is FlightUiAction.ToggleArucoEnabled -> {
                settingsRepository.update { it.copy(arucoEnabled = action.enabled) }
                logRepository.append("VISION", if (action.enabled) "ArUco 2D/3D 視覺檢測已開啟" else "ArUco 視覺檢測已關閉", nowMs)
            }
            is FlightUiAction.OnActivityPaused -> {
                inputRepository.releaseAllTouches(stateMachine.snapshot().centerLatched)
                val d = stateMachine.reduce(PilotEvent.ActivityPaused, obs)
                dispatchDecision(d)
            }
        }

        refreshUiState()
    }

    /**
     * Executes one 50Hz outbound control tick and refreshes UI counters.
     * Callable deterministically in unit/integration tests and from background coroutine loop.
     */
    suspend fun stepRuntimeTick(): ByteArray? {
        val sent = controlScheduler.runSingleTick()
        if (!telemetryRepository.telemetry.value.isDemoMode) {
            linkHealthMonitor.evaluate()
        }
        visionRepository.checkStale(clock.elapsedMs())
        refreshUiState()
        return sent
    }

    /**
     * Processes an inbound raw TFLink packet from any transport (WIFI_UDP, USB_ESPNOW, or SITL_MOCK),
     * enforcing TransportManager session/transport authorization, updating telemetry/stateMachine on
     * FC HEARTBEAT, and running ArUco detection on assembled OV3660 video frames.
     */
    fun ingestIncomingFrame(rawTfBytes: ByteArray, sourceTransportName: String): Boolean {
        val authorizedFrame = transportManager.decodeAuthorizedInbound(rawTfBytes, sourceTransportName)
        if (authorizedFrame == null) {
            linkCounters.incRxCrcDrops()
            refreshUiState()
            return false
        }

        if (telemetryRepository.telemetry.value.isDemoMode) {
            val now = clock.elapsedMs()
            telemetryRepository.updateSnapshot {
                it.copy(isDemoMode = false, isStale = false, lastHeartbeatElapsedMs = now)
            }
        }

        val prevVideoFrameId = videoRepository.latestFrame.value?.frameId
        val processed = ingestPipeline.processIncomingWireBytes(
            rawTfBytes = rawTfBytes,
            espNowConstrained = (sourceTransportName == usbTransport.name)
        ) { mavMsg ->
            val nowMs = clock.elapsedMs()
            val obs = telemetryRepository.telemetry.value.toFlightObservation(nowMs)
            when {
                mavMsg is MavlinkMessage.Heartbeat && mavMsg.sysId == 1u.toUByte() -> {
                    val mode = FlightMode.fromCustomMode(mavMsg.customMode.toInt())
                    val d = stateMachine.reduce(
                        PilotEvent.TelemetryHeartbeat(mode, mavMsg.isArmed, nowMs),
                        obs
                    )
                    dispatchDecision(d)
                }
                mavMsg is MavlinkMessage.ExtendedSysState && mavMsg.sysId == 1u.toUByte() -> {
                    val landed = obs.landed ?: LandedState.UNDEFINED
                    val d = stateMachine.reduce(
                        PilotEvent.TelemetryLandedState(landed, nowMs),
                        obs
                    )
                    dispatchDecision(d)
                }
            }
        }

        val latestVid = videoRepository.latestFrame.value
        val hasNewVideoFrame = (latestVid != null && latestVid.frameId != prevVideoFrameId)
        if (hasNewVideoFrame && settingsRepository.config.value.arucoEnabled) {
            visionRepository.processFrame(latestVid, clock.elapsedMs())
        }

        if (hasNewVideoFrame || authorizedFrame.type != tw.taiwanfly.tflink.protocol.tflink.TfType.VIDEO_FRAME_CHUNK) {
            refreshUiState()
        }
        return processed != null
    }

    /**
     * Starts live 50Hz control loop and transport RX collectors on the given CoroutineScope.
     */
    fun startBackgroundLoops(scope: CoroutineScope = viewModelScope) {
        if (runtimeLoopsJob?.isActive == true) return
        val handler = kotlinx.coroutines.CoroutineExceptionHandler { _, throwable ->
            logRepository.append(
                "WARN",
                "背景鏈路異常已隔離: ${throwable.message ?: throwable::class.simpleName}",
                clock.elapsedMs()
            )
            refreshUiState()
        }
        runtimeLoopsJob = scope.launch(handler + kotlinx.coroutines.Dispatchers.Default) {
            runCatching { transportManager.activeControlTransport.open() }
            launch {
                udpTransport.incomingFrames().collect { bytes ->
                    runCatching { ingestIncomingFrame(bytes, udpTransport.name) }
                }
            }
            launch {
                usbTransport.incomingFrames().collect { bytes ->
                    runCatching { ingestIncomingFrame(bytes, usbTransport.name) }
                }
            }
            launch {
                sitlTransport.incomingFrames().collect { bytes ->
                    runCatching { ingestIncomingFrame(bytes, sitlTransport.name) }
                }
            }
            while (isActive) {
                runCatching { stepRuntimeTick() }
                delay(controlScheduler.targetPeriodMs)
            }
        }
    }

    private fun dispatchDecision(decision: FlightDecision) {
        lastDecision = decision
        decision.outboundCommand?.let { cmd ->
            controlScheduler.submitCommand(cmd)
        }
    }

    private fun syncJoystickToStateMachine() {
        val sticks = inputRepository.state.value
        stateMachine.submitJoystick(
            JoystickInput(
                rollRatio = sticks.right.rollRatio,
                pitchRatio = sticks.right.pitchRatio,
                throttleLevelPercent = sticks.left.throttleLevelPercent,
                yawLevelPercent = sticks.left.yawLevelPercent
            )
        )
    }

    fun refreshUiState() {
        _uiState.value = buildCurrentUiState(lastDecision)
    }

    private fun buildCurrentUiState(lastDecision: FlightDecision?): FlightUiState {
        val snap = stateMachine.snapshot()
        val defaultBanner = if (telemetryRepository.telemetry.value.isDemoMode) {
            "自動偵測 S3 中... (監聽 遙測:17302 影像:17303)"
        } else {
            "S3 已連線 (遙測: 17302, 影像: 17303) - 待命 (${snap.phase})"
        }
        return FlightUiState(
            phase = snap.phase,
            rcFrame = snap.rcFrame,
            centerLatched = snap.centerLatched,
            emergencyTapCount = lastDecision?.emergencyTapCount ?: 0,
            emergencyConfirmedByFc = lastDecision?.emergencyConfirmedByFc ?: false,
            statusBanner = lastDecision?.statusMessage?.ifEmpty { defaultBanner } ?: defaultBanner,
            joysticks = inputRepository.state.value,
            telemetry = telemetryRepository.telemetry.value,
            logs = logRepository.entries.value,
            latestVideoFrame = videoRepository.latestFrame.value,
            vision = visionRepository.state.value,
            linkCounters = linkCounters.snapshot(),
            frameCounters = videoRepository.counters.snapshot(),
            connectionConfig = settingsRepository.config.value,
            showSettingsModal = showSettingsModalFlag
        )
    }

    companion object {
        val Factory: ViewModelProvider.Factory = object : ViewModelProvider.Factory {
            @Suppress("UNCHECKED_CAST")
            override fun <T : ViewModel> create(modelClass: Class<T>): T {
                return FlightViewModel() as T
            }
        }
    }
}
