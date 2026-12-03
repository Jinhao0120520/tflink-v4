package tw.taiwanfly.tflink.integration

import kotlinx.coroutines.test.runTest
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import tw.taiwanfly.tflink.data.PreferredControlTransport
import tw.taiwanfly.tflink.diagnostics.AdjustableFakeClock
import tw.taiwanfly.tflink.domain.flight.FlightMode
import tw.taiwanfly.tflink.domain.flight.FlightPhase
import tw.taiwanfly.tflink.domain.flight.FlightStateMachineImpl
import tw.taiwanfly.tflink.domain.flight.JoystickInput
import tw.taiwanfly.tflink.domain.flight.OutboundFlightCommand
import tw.taiwanfly.tflink.domain.flight.RcFrame
import tw.taiwanfly.tflink.protocol.mavlink.CommandFactory
import tw.taiwanfly.tflink.protocol.mavlink.MavlinkCodec
import tw.taiwanfly.tflink.protocol.mavlink.MavlinkMessage
import tw.taiwanfly.tflink.protocol.mavlink.MavlinkStreamParser
import tw.taiwanfly.tflink.protocol.mavlink.RcOverrideFactory
import tw.taiwanfly.tflink.protocol.tflink.TfFrame
import tw.taiwanfly.tflink.protocol.tflink.TfFrameCodec
import tw.taiwanfly.tflink.protocol.tflink.TfSenderId
import tw.taiwanfly.tflink.protocol.tflink.TfType
import tw.taiwanfly.tflink.protocol.tflink.TfVideoChunkPayload
import tw.taiwanfly.tflink.service.ControlScheduler
import tw.taiwanfly.tflink.service.TelemetryVideoIngestPipeline
import tw.taiwanfly.tflink.transport.SitlMockTransport
import tw.taiwanfly.tflink.transport.TransportManager
import tw.taiwanfly.tflink.transport.TransportState
import tw.taiwanfly.tflink.transport.UsbCdcTransport
import tw.taiwanfly.tflink.transport.UsbSerialEndpoint
import tw.taiwanfly.tflink.ui.flight.FlightUiAction
import tw.taiwanfly.tflink.ui.flight.FlightViewModel
import tw.taiwanfly.tflink.video.DecodedVideoFrame
import tw.taiwanfly.tflink.video.VideoFrameAssembler
import tw.taiwanfly.tflink.video.VideoRepository
import tw.taiwanfly.tflink.vision.ArucoEngine
import tw.taiwanfly.tflink.vision.CameraCalibration
import tw.taiwanfly.tflink.vision.OverlayCoordinateTransformer
import tw.taiwanfly.tflink.vision.Point2f
import tw.taiwanfly.tflink.vision.ViewportScaleMode
import tw.taiwanfly.tflink.vision.VisionRepository

class EndToEndProtocolAndVisionTest {

    private fun bytesToHex(bytes: ByteArray): String =
        bytes.joinToString("") { "%02x".format(it.toInt() and 0xFF) }

    @Test
    fun `P02 FlightViewModel handles DEMO mode badge dual touch and 4-tap emergency stop`() {
        val clock = AdjustableFakeClock(1000L)
        val vm = FlightViewModel(clock = clock)

        // Initially DEMO mode is clearly marked true and CH3=1105
        assertTrue(vm.uiState.value.telemetry.isDemoMode)
        assertEquals(1105, vm.uiState.value.rcFrame.throttleUs)

        // Press ARM -> in DEMO mode transitions to ARMED_LOW (still 1105)
        vm.onAction(FlightUiAction.PressArm)
        assertEquals(FlightPhase.ARMED_LOW, vm.uiState.value.phase)
        assertEquals(1105, vm.uiState.value.rcFrame.throttleUs)
        assertFalse(vm.uiState.value.centerLatched)

        // Sweep left stick from bottom (-0.90) to center (0.0) and simultaneously move right stick
        vm.onAction(FlightUiAction.LeftTouchDown(pointerId = 1, normX = 0.0, normY = -0.90))
        vm.onAction(FlightUiAction.RightTouchDown(pointerId = 2, normX = 0.60, normY = 0.0))
        vm.onAction(FlightUiAction.LeftTouchMove(pointerId = 1, normX = 0.0, normY = 0.0))
        vm.onAction(FlightUiAction.LeftTouchUpOrCancel(pointerId = 1))

        assertTrue(vm.uiState.value.centerLatched)
        assertEquals(1580, vm.uiState.value.rcFrame.throttleUs)
        assertTrue(vm.uiState.value.rcFrame.rollUs > 1511)

        // 4-tap emergency stop: taps 1..3 do not lock
        for (tap in 1..3) {
            clock.advanceBy(150L)
            vm.onAction(FlightUiAction.PressEmergencyStopTap)
            assertEquals(tap, vm.uiState.value.emergencyTapCount)
            assertTrue(vm.uiState.value.phase != FlightPhase.EMERGENCY_LOCK)
        }
        clock.advanceBy(150L)
        vm.onAction(FlightUiAction.PressEmergencyStopTap)
        assertEquals(FlightPhase.EMERGENCY_LOCK, vm.uiState.value.phase)
        assertTrue(vm.uiState.value.emergencyConfirmedByFc)
    }

    @Test
    fun `P03 MavlinkCodec golden frames match tf_contract_vectors byte-for-byte with zero-trimming`() {
        val rcBytes = RcOverrideFactory.createRcOverrideBytes(
            rcFrame = RcFrame(rollUs = 1511, pitchUs = 1505, throttleUs = 1105, yawUs = 1515),
            mavlinkSeq = 10u
        )
        assertEquals(
            "fd1200000affbe460000e705e1055104eb05ffffffffffffffff01014b7b",
            bytesToHex(rcBytes)
        )

        val armBytes = CommandFactory.createArmCommandBytes(mavlinkSeq = 11u)
        assertEquals(
            "fd2000000bffbe4c00000000803f00000000000000000000000000000000000000000000000090010101fed6",
            bytesToHex(armBytes)
        )

        val modeAltHoldBytes = CommandFactory.createSetModeCommandBytes(FlightMode.ALT_HOLD, mavlinkSeq = 12u)
        assertEquals(
            "fd2000000cffbe4c00000000803f000000400000000000000000000000000000000000000000b00001015d91",
            bytesToHex(modeAltHoldBytes)
        )

        val forceDisarmBytes = CommandFactory.createForceDisarmCommandBytes(mavlinkSeq = 13u)
        assertEquals(
            "fd2000000dffbe4c0000000000000098a546000000000000000000000000000000000000000090010101a9c4",
            bytesToHex(forceDisarmBytes)
        )
    }

    @Test
    fun `T01 M01 M02 ControlScheduler and SitlMockTransport handle 30 percent packet loss and 5x MODE_EVENT`() = runTest {
        val sessionId = 0x01020304u
        val clock = AdjustableFakeClock(1000L)
        val fsm = FlightStateMachineImpl()
        val sitl = SitlMockTransport(sessionId = sessionId, dropEveryNthControlPacket = 3)
        sitl.open()

        val scheduler = ControlScheduler(
            sessionId = sessionId,
            clock = clock,
            controlRepository = fsm,
            transport = sitl
        )

        // M01 & M02: Enqueue mode switch to LOITER (5 cycles), varying roll input each tick
        sitl.dropEveryNthControlPacket = 0
        scheduler.requestModeSwitch(FlightMode.LOITER)
        for (tick in 1..5) {
            clock.advanceBy(20L)
            fsm.submitJoystick(JoystickInput(rollRatio = tick * 0.10))
            val sentBytes = scheduler.runSingleTick()
            assertNotNull(sentBytes)
            val decodedTf = TfFrameCodec.decode(sentBytes!!).getOrThrow()
            assertEquals(TfType.MODE_EVENT, decodedTf.type)
        }
        assertEquals(FlightMode.LOITER, sitl.fcMode)
        assertTrue("RC CH1 must reflect tick 5 roll update despite identical mode actionId", sitl.lastRcCh1 > 1650)
        assertEquals(65535, sitl.lastRcCh5)
        assertEquals(65535, sitl.lastRcCh7)

        // T01: Enable ~33% packet loss and verify newer RC still advances
        sitl.dropEveryNthControlPacket = 3
        for (tick in 1..6) {
            clock.advanceBy(20L)
            fsm.submitJoystick(JoystickInput(rollRatio = if (tick == 6) 0.0 else -0.20))
            scheduler.runSingleTick()
        }
        assertEquals(1511, sitl.lastRcCh1)
    }

    @Test
    fun `T07 MavlinkStreamParser recovers complete messages across arbitrary splits noise and bad CRC`() {
        val parser = MavlinkStreamParser()
        val hb = MavlinkCodec.encodeHeartbeat(
            MavlinkMessage.Heartbeat(
                sysId = 1u,
                compId = 1u,
                customMode = FlightMode.LOITER.customMode.toUInt(),
                type = 2u,
                autopilot = 3u,
                baseMode = MavlinkMessage.MAV_MODE_FLAG_SAFETY_ARMED.toUByte(),
                systemStatus = 4u
            ),
            seq = 1u
        )
        val pos = MavlinkCodec.encodeGlobalPositionInt(
            MavlinkMessage.GlobalPositionInt(
                sysId = 1u,
                compId = 1u,
                timeBootMs = 5000u,
                latDegE7 = 250330000,
                lonDegE7 = 1215654000,
                altMm = 15500,
                relativeAltMm = 12300,
                vxCmPerSec = 100,
                vyCmPerSec = 0,
                vzCmPerSec = 0,
                hdgCdeg = 9000u
            ),
            seq = 2u
        )
        val badCrcFrame = hb.clone().also { it[it.lastIndex] = (it.last().toInt() xor 0xFF).toByte() }
        val noise = byteArrayOf(0x11, 0x22, 0xFD.toByte(), 0xFF.toByte(), 0x00)

        val stream = noise + hb.copyOfRange(0, 5)
        assertTrue(parser.feed(stream).isEmpty())

        val middle = hb.copyOfRange(5, hb.size) + badCrcFrame + pos.copyOfRange(0, 14)
        val out1 = parser.feed(middle)
        assertEquals(1, out1.size)
        assertTrue(out1[0] is MavlinkMessage.Heartbeat)

        val out2 = parser.feed(pos.copyOfRange(14, pos.size))
        assertEquals(1, out2.size)
        val parsedPos = out2[0] as MavlinkMessage.GlobalPositionInt
        assertEquals(12300, parsedPos.relativeAltMm)
        assertTrue(parser.parseErrorsAndResyncs > 0L)
    }

    @Test
    fun `T04 T05 UsbCdcTransport and TransportManager enforce permission hotplug and passive video coexistence`() = runTest {
        var present = true
        var permitted = false
        val writtenChunks = mutableListOf<ByteArray>()

        val fakeEndpoint = object : UsbSerialEndpoint {
            override fun isDevicePresent(): Boolean = present
            override fun hasPermission(): Boolean = permitted
            override fun requestPermission() {}
            override fun openEndpoint(): Boolean = present && permitted
            override fun writeBulk(bytes: ByteArray): Int {
                writtenChunks.add(bytes)
                return bytes.size
            }
            override fun closeEndpoint() {}
        }

        val usbTransport = UsbCdcTransport(fakeEndpoint)
        // Without permission, open() fails and state is PERMISSION_REQUIRED
        assertTrue(usbTransport.open().isFailure)
        assertEquals(TransportState.PERMISSION_REQUIRED, usbTransport.state.value)

        // Grant permission and open -> CONNECTED
        permitted = true
        assertTrue(usbTransport.open().isSuccess)
        assertEquals(TransportState.CONNECTED, usbTransport.state.value)

        // Hot-plug detach -> DISCONNECTED, re-attach -> CONNECTED
        usbTransport.onUsbDetached()
        assertEquals(TransportState.DISCONNECTED, usbTransport.state.value)
        assertTrue(usbTransport.open().isSuccess)
        assertEquals(TransportState.CONNECTED, usbTransport.state.value)

        // T05: TransportManager authorizes only activeSessionId for control, while allowing passive Wi-Fi video
        val sitl = SitlMockTransport(sessionId = 0x11223344u)
        val mgr = TransportManager(
            activeSessionId = 0x11223344u,
            udpTransport = sitl,
            usbEspNowTransport = usbTransport,
            sitlMockTransport = sitl
        )
        mgr.switchControlTransport(PreferredControlTransport.USB_ESPNOW, newSessionId = 0x55667788u)

        val wrongSessionTelemetry = TfFrame(
            type = TfType.TELEMETRY_RAW,
            senderId = TfSenderId.AIR.id,
            payload = byteArrayOf(1, 2, 3, 4),
            sequence = 1u,
            sessionId = 0x11223344u,
            senderMonoMs = 100u
        )
        assertFalse(mgr.isAuthorizedInboundFrame(wrongSessionTelemetry, usbTransport.name))

        val validVideoOverWifi = TfFrame(
            type = TfType.VIDEO_FRAME_CHUNK,
            senderId = TfSenderId.AIR.id,
            payload = TfFrameCodec.encodeVideoChunkPayload(
                frameId = 1u,
                chunkIndex = 0u,
                chunkCount = 1u,
                jpegTotalLength = 4u,
                captureMonoMs = 100u,
                jpegSlice = byteArrayOf(0xFF.toByte(), 0xD8.toByte(), 0xFF.toByte(), 0xD9.toByte())
            ),
            sequence = 1u,
            sessionId = 0x55667788u,
            senderMonoMs = 100u
        )
        assertTrue(
            "Passive Wi-Fi UDP video must be permitted when USB_ESPNOW owns control",
            mgr.isAuthorizedInboundFrame(validVideoOverWifi, sitl.name)
        )
    }

    @Test
    fun `V02 V03 V04 V05 VideoFrameAssembler handles out-of-order duplicate timeout and session isolation`() {
        val assembler = VideoFrameAssembler(maxConcurrentFrames = 2, frameTimeoutMs = 200L)
        val sessionA = 0x01020304u
        val sessionB = 0x0A0B0C0Du

        // Build a valid 3-chunk JPEG (SOI FF D8 ... EOI FF D9)
        val c0 = byteArrayOf(0xFF.toByte(), 0xD8.toByte(), 0x10, 0x11)
        val c1 = byteArrayOf(0x20, 0x21, 0x22, 0x23)
        val c2 = byteArrayOf(0x30, 0x31, 0xFF.toByte(), 0xD9.toByte())
        val expectedJpeg = c0 + c1 + c2

        // V02: Feed out-of-order (chunk 2, then chunk 0, then duplicate chunk 0, then chunk 1)
        assertNull(
            assembler.onVideoChunk(
                sessionA,
                TfVideoChunkPayload(10u, 2u, 3u, 12u, 500u, c2),
                nowElapsedMs = 1000L
            )
        )
        assertNull(
            assembler.onVideoChunk(
                sessionA,
                TfVideoChunkPayload(10u, 0u, 3u, 12u, 500u, c0),
                nowElapsedMs = 1010L
            )
        )
        // V03: Duplicate chunk 0 is ignored
        assertNull(
            assembler.onVideoChunk(
                sessionA,
                TfVideoChunkPayload(10u, 0u, 3u, 12u, 500u, c0),
                nowElapsedMs = 1015L
            )
        )
        val assembled = assembler.onVideoChunk(
            sessionA,
            TfVideoChunkPayload(10u, 1u, 3u, 12u, 500u, c1),
            nowElapsedMs = 1020L
        )
        assertNotNull(assembled)
        assertArrayEquals(expectedJpeg, assembled!!.jpegBytes)

        // V03: Incomplete frame timeout eviction and maxConcurrentFrames=2 cap
        assembler.onVideoChunk(sessionA, TfVideoChunkPayload(11u, 0u, 2u, 8u, 600u, c0), nowElapsedMs = 1100L)
        assembler.onVideoChunk(sessionA, TfVideoChunkPayload(12u, 0u, 2u, 8u, 610u, c0), nowElapsedMs = 1110L)
        assertEquals(2, assembler.activePartialFrameCount())
        // Frame 13 evicts oldest incomplete frame 11; Partial frame count never exceeds 2
        assembler.onVideoChunk(sessionA, TfVideoChunkPayload(13u, 0u, 2u, 8u, 620u, c0), nowElapsedMs = 1120L)
        assertEquals(2, assembler.activePartialFrameCount())

        // Timeout eviction after 200ms
        assertEquals(2, assembler.evictExpiredFrames(nowElapsedMs = 1400L))
        assertEquals(0, assembler.activePartialFrameCount())

        // V04: Session change clears partial frames from sessionA
        assembler.onVideoChunk(sessionA, TfVideoChunkPayload(20u, 0u, 2u, 8u, 700u, c0), nowElapsedMs = 1500L)
        assertNull(
            assembler.onVideoChunk(sessionB, TfVideoChunkPayload(20u, 1u, 2u, 8u, 700u, c2), nowElapsedMs = 1510L)
        )
    }

    @Test
    fun `V06 V07 V08 V09 V10 ArucoEngine and VisionRepository 2D detection coordinate transform calibration guard and fault isolation`() {
        val engine = ArucoEngine()
        val visionRepo = VisionRepository(engine = engine, staleTimeoutMs = 500L)

        // V06: Upright (0 deg) and rotated (90 deg, 180 deg, 270 deg) marker detection
        for (rot in listOf(0, 90, 180, 270)) {
            val luma = engine.renderSyntheticMarkerLuma(
                imageWidth = 240,
                imageHeight = 180,
                markerId = 3,
                topLeftX = 60,
                topLeftY = 30,
                markerSizePx = 120,
                rotationDegrees = rot
            )
            val detections = engine.detectMarkersLuma(
                luma = luma,
                width = 240,
                height = 180,
                frameId = 1u,
                captureAgeMs = 10L
            )
            assertEquals("Marker #3 must be detected at rotation $rot", 1, detections.size)
            val m = detections[0]
            assertEquals(3, m.id)
            assertEquals(120.0f, m.center.x, 1.5f)
            assertEquals(90.0f, m.center.y, 1.5f)
            // V09: Without calibration and markerSizeMeters, pose3d must be null
            assertNull(m.pose3d)
        }

        // V09: With both CameraCalibration and markerSizeMeters provided, pose3d is computed
        val calib = CameraCalibration(
            profileId = "OV3660_QVGA",
            imageWidth = 240,
            imageHeight = 180,
            cameraMatrix3x3 = doubleArrayOf(240.0, 0.0, 120.0, 0.0, 240.0, 90.0, 0.0, 0.0, 1.0),
            distCoeffs = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0)
        )
        val lumaCalib = engine.renderSyntheticMarkerLuma(240, 180, markerId = 1, topLeftX = 60, topLeftY = 30, markerSizePx = 120)
        val detWithPose = engine.detectMarkersLuma(
            luma = lumaCalib,
            width = 240,
            height = 180,
            frameId = 2u,
            captureAgeMs = 5L,
            calibration = calib,
            markerSizeMeters = 0.15
        )
        assertNotNull(detWithPose[0].pose3d)
        assertEquals(0.30, detWithPose[0].pose3d!!.tvecMeters[2], 0.02)

        // V07: Marker disappearance immediately clears activeMarkers
        val frameWithMarker = DecodedVideoFrame(
            frameId = 10u,
            width = 240,
            height = 180,
            jpegBytes = byteArrayOf(0xFF.toByte(), 0xD8.toByte(), 0xFF.toByte(), 0xD9.toByte()),
            lumaPixels = lumaCalib,
            captureMonoMs = 100u,
            decodedAtElapsedMs = 1000L
        )
        visionRepo.processFrame(frameWithMarker, nowElapsedMs = 1005L)
        assertEquals(1, visionRepo.state.value.activeMarkers.size)

        val blankLuma = ByteArray(240 * 180) { 255.toByte() }
        val blankFrame = frameWithMarker.copy(frameId = 11u, lumaPixels = blankLuma)
        visionRepo.processFrame(blankFrame, nowElapsedMs = 1050L)
        assertTrue(visionRepo.state.value.activeMarkers.isEmpty())
        assertTrue(visionRepo.state.value.isStale)

        // V08: OverlayCoordinateTransformer fit, crop, rotation, and mirror
        val pt = Point2f(160f, 120f) // Center of 320x240 image
        val mappedFit = OverlayCoordinateTransformer.transformPoint(
            point = pt,
            imageWidth = 320,
            imageHeight = 240,
            viewWidth = 640f,
            viewHeight = 600f,
            scaleMode = ViewportScaleMode.FIT,
            rotationDegrees = 90,
            mirrorHorizontal = true
        )
        assertEquals(320f, mappedFit.x, 0.5f)
        assertEquals(300f, mappedFit.y, 0.5f)

        // V10: Vision exception is isolated and never crashes video or RC
        visionRepo.processFrame(
            frame = frameWithMarker,
            nowElapsedMs = 1100L,
            detectorOverride = { throw IllegalStateException("Simulated OpenCV Mat fault") }
        )
        assertTrue(visionRepo.state.value.activeMarkers.isEmpty())
        assertNotNull(visionRepo.state.value.errorBanner)
    }

    @Test
    fun `V05 P09 Full load 50Hz ControlScheduler with concurrent JPEG reassembly and ArUco vision keeps drift low`() = runTest {
        val sessionId = 0x01020304u
        val clock = AdjustableFakeClock(1000L)
        val fsm = FlightStateMachineImpl()
        val sitl = SitlMockTransport(sessionId = sessionId)
        sitl.open()

        val scheduler = ControlScheduler(
            sessionId = sessionId,
            clock = clock,
            controlRepository = fsm,
            transport = sitl
        )
        val pipeline = TelemetryVideoIngestPipeline(sessionId = sessionId, clock = clock)
        val engine = ArucoEngine()
        val visionRepo = VisionRepository(engine = engine, counters = pipeline.frameCounters)

        val markerLuma = engine.renderSyntheticMarkerLuma(240, 180, markerId = 5, topLeftX = 60, topLeftY = 30, markerSizePx = 120)
        val syntheticJpeg = byteArrayOf(0xFF.toByte(), 0xD8.toByte(), 0x01, 0x02, 0xFF.toByte(), 0xD9.toByte())

        // Run 50 ticks (1 second at 50Hz) while injecting 15fps video chunks and running ArUco detection
        for (tick in 1..50) {
            clock.advanceBy(20L)
            fsm.submitJoystick(JoystickInput(rollRatio = (tick % 5) * 0.10))
            scheduler.runSingleTick()

            if (tick % 3 == 0) {
                val frameId = (tick / 3).toUInt()
                val vPayload = TfFrameCodec.encodeVideoChunkPayload(
                    frameId = frameId,
                    chunkIndex = 0u,
                    chunkCount = 1u,
                    jpegTotalLength = syntheticJpeg.size.toUInt(),
                    captureMonoMs = clock.elapsedMs().toUInt(),
                    jpegSlice = syntheticJpeg
                )
                val vFrame = TfFrame(
                    type = TfType.VIDEO_FRAME_CHUNK,
                    senderId = TfSenderId.AIR.id,
                    payload = vPayload,
                    sequence = frameId,
                    sessionId = sessionId,
                    senderMonoMs = clock.elapsedMs().toUInt()
                )
                pipeline.processIncomingWireBytes(TfFrameCodec.encode(vFrame).getOrThrow())
                visionRepo.processFrame(
                    DecodedVideoFrame(
                        frameId = frameId,
                        width = 240,
                        height = 180,
                        jpegBytes = syntheticJpeg,
                        lumaPixels = markerLuma,
                        captureMonoMs = clock.elapsedMs().toUInt(),
                        decodedAtElapsedMs = clock.elapsedMs()
                    ),
                    nowElapsedMs = clock.elapsedMs()
                )
            }
        }

        val stats = scheduler.counters.snapshot()
        assertEquals(50L, stats.txControlFrames)
        assertEquals(0.0, stats.maxSchedulerDriftMs, 1.0)
        assertEquals(5, visionRepo.state.value.activeMarkers.first().id)
    }

    @Test
    fun `FlightViewModel end to end communication with SitlMockTransport handles ARM CenterLatch Mode Land and EmergencyStop`() = runTest {
        val sessionId = 0x01020304u
        val clock = AdjustableFakeClock(1000L)
        val sitl = SitlMockTransport(sessionId = sessionId)
        sitl.open()

        val vm = FlightViewModel(
            clock = clock,
            initialSessionId = sessionId,
            udpTransport = sitl,
            sitlTransport = sitl
        )
        vm.onAction(FlightUiAction.ToggleDemoMode(false))

        // 1. Press ARM -> stepRuntimeTick sends ACTION_EVENT -> SITL emits armed HEARTBEAT
        vm.onAction(FlightUiAction.PressArm)
        assertEquals(FlightPhase.ARMING, vm.uiState.value.phase)
        val armWire = vm.stepRuntimeTick()
        assertNotNull(armWire)
        assertEquals(TfType.ACTION_EVENT, TfFrameCodec.decode(armWire!!).getOrThrow().type)

        // Feed SITL armed HEARTBEAT back into FlightViewModel
        val armedHb = MavlinkCodec.encodeHeartbeat(
            MavlinkMessage.Heartbeat(
                sysId = 1u,
                compId = 1u,
                customMode = FlightMode.ALT_HOLD.customMode.toUInt(),
                type = 2u,
                autopilot = 3u,
                baseMode = MavlinkMessage.MAV_MODE_FLAG_SAFETY_ARMED.toUByte(),
                systemStatus = 4u
            ),
            seq = 10u
        )
        val armedTelemTf = TfFrameCodec.encode(
            TfFrame(
                type = TfType.TELEMETRY_RAW,
                senderId = TfSenderId.AIR.id,
                payload = armedHb,
                sequence = 1u,
                sessionId = sessionId,
                senderMonoMs = clock.elapsedMs().toUInt()
            )
        ).getOrThrow()
        assertTrue(vm.ingestIncomingFrame(armedTelemTf, sitl.name))
        assertEquals(FlightPhase.ARMED_LOW, vm.uiState.value.phase)
        assertFalse(vm.uiState.value.centerLatched)
        assertEquals(1105, vm.uiState.value.rcFrame.throttleUs)

        // 2. Sweep left stick from bottom ROI (y=-0.70) through center (y=0.0) and release -> latches 1580
        vm.onAction(FlightUiAction.LeftTouchDown(pointerId = 1, normX = 0.0, normY = -0.70))
        vm.onAction(FlightUiAction.LeftTouchMove(pointerId = 1, normX = 0.0, normY = 0.0))
        vm.onAction(FlightUiAction.LeftTouchUpOrCancel(pointerId = 1))
        assertEquals(FlightPhase.CENTER_LATCHED, vm.uiState.value.phase)
        assertTrue(vm.uiState.value.centerLatched)
        assertEquals(1580, vm.uiState.value.rcFrame.throttleUs)

        // 3. Mode switch to LOITER -> emits 5 MODE_EVENT frames
        vm.onAction(FlightUiAction.PressMode(FlightMode.LOITER))
        repeat(5) {
            clock.advanceBy(20L)
            val modeWire = vm.stepRuntimeTick()
            assertNotNull(modeWire)
            assertEquals(TfType.MODE_EVENT, TfFrameCodec.decode(modeWire!!).getOrThrow().type)
        }
        assertEquals(FlightMode.LOITER, sitl.fcMode)

        // 4. Press LAND -> stepRuntimeTick sends MODE_EVENT(LAND) -> SITL switches to LAND -> FC HEARTBEAT confirms LANDING with CH3=1580
        vm.onAction(FlightUiAction.PressLand)
        clock.advanceBy(20L)
        val landWire = vm.stepRuntimeTick()
        assertNotNull(landWire)
        assertEquals(FlightMode.LAND, sitl.fcMode)
        val landHb = MavlinkCodec.encodeHeartbeat(
            MavlinkMessage.Heartbeat(
                sysId = 1u,
                compId = 1u,
                customMode = FlightMode.LAND.customMode.toUInt(),
                type = 2u,
                autopilot = 3u,
                baseMode = MavlinkMessage.MAV_MODE_FLAG_SAFETY_ARMED.toUByte(),
                systemStatus = 4u
            ),
            seq = 11u
        )
        val landTelemTf = TfFrameCodec.encode(
            TfFrame(
                type = TfType.TELEMETRY_RAW,
                senderId = TfSenderId.AIR.id,
                payload = landHb,
                sequence = 2u,
                sessionId = sessionId,
                senderMonoMs = clock.elapsedMs().toUInt()
            )
        ).getOrThrow()
        assertTrue(vm.ingestIncomingFrame(landTelemTf, sitl.name))
        assertEquals(FlightPhase.LANDING, vm.uiState.value.phase)
        assertEquals(1580, vm.uiState.value.rcFrame.throttleUs)

        // 5. 4-tap Emergency Stop -> taps 1..3 do not lock; tap 4 locks EMERGENCY_LOCK and sends EMERGENCY_STOP (21196)
        clock.advanceBy(20L)
        vm.onAction(FlightUiAction.PressEmergencyStopTap)
        clock.advanceBy(100L)
        vm.onAction(FlightUiAction.PressEmergencyStopTap)
        clock.advanceBy(100L)
        vm.onAction(FlightUiAction.PressEmergencyStopTap)
        assertEquals(FlightPhase.LANDING, vm.uiState.value.phase)
        clock.advanceBy(100L)
        vm.onAction(FlightUiAction.PressEmergencyStopTap)
        assertEquals(FlightPhase.EMERGENCY_LOCK, vm.uiState.value.phase)

        val emgWire = vm.stepRuntimeTick()
        assertNotNull(emgWire)
        assertEquals(TfType.EMERGENCY_STOP, TfFrameCodec.decode(emgWire!!).getOrThrow().type)
        assertFalse(sitl.fcArmed)

        // Feed disarmed HEARTBEAT and reset emergency lock
        val disarmedHb = MavlinkCodec.encodeHeartbeat(
            MavlinkMessage.Heartbeat(
                sysId = 1u,
                compId = 1u,
                customMode = FlightMode.ALT_HOLD.customMode.toUInt(),
                type = 2u,
                autopilot = 3u,
                baseMode = 0u,
                systemStatus = 3u
            ),
            seq = 11u
        )
        val disarmedTelemTf = TfFrameCodec.encode(
            TfFrame(
                type = TfType.TELEMETRY_RAW,
                senderId = TfSenderId.AIR.id,
                payload = disarmedHb,
                sequence = 3u,
                sessionId = sessionId,
                senderMonoMs = clock.elapsedMs().toUInt()
            )
        ).getOrThrow()
        assertTrue(vm.ingestIncomingFrame(disarmedTelemTf, sitl.name))
        assertTrue(vm.uiState.value.emergencyConfirmedByFc)

        vm.onAction(FlightUiAction.ResetEmergencyLock)
        assertEquals(FlightPhase.DISARMED, vm.uiState.value.phase)
        assertEquals(1105, vm.uiState.value.rcFrame.throttleUs)
    }
}
