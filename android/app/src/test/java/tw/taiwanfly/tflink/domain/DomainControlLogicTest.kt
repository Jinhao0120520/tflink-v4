package tw.taiwanfly.tflink.domain

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import tw.taiwanfly.tflink.domain.aircraft.AircraftProfiles
import tw.taiwanfly.tflink.domain.aircraft.RcMapper
import tw.taiwanfly.tflink.domain.flight.ActionDispatcher
import tw.taiwanfly.tflink.domain.flight.EmergencyStopController
import tw.taiwanfly.tflink.domain.flight.FlightMode
import tw.taiwanfly.tflink.domain.flight.FlightObservation
import tw.taiwanfly.tflink.domain.flight.FlightPhase
import tw.taiwanfly.tflink.domain.flight.FlightStateMachineImpl
import tw.taiwanfly.tflink.domain.flight.JoystickInput
import tw.taiwanfly.tflink.domain.flight.LandedState
import tw.taiwanfly.tflink.domain.flight.OutboundFlightCommand
import tw.taiwanfly.tflink.domain.flight.PilotEvent
import tw.taiwanfly.tflink.domain.flight.RcFrame
import tw.taiwanfly.tflink.domain.flight.ThrottleMapperImpl
import tw.taiwanfly.tflink.domain.input.AxisLockController
import tw.taiwanfly.tflink.domain.input.DualAxisController
import tw.taiwanfly.tflink.domain.input.InputRepository
import tw.taiwanfly.tflink.domain.input.JoystickQuantizer7
import tw.taiwanfly.tflink.domain.input.LeftStickStartZone
import tw.taiwanfly.tflink.domain.input.LockedSingleAxis
import tw.taiwanfly.tflink.protocol.tflink.ActionIdGenerator
import kotlin.math.hypot
import kotlin.math.sqrt

class DomainControlLogicTest {

    private fun freshObs(
        armed: Boolean = false,
        mode: FlightMode = FlightMode.ALT_HOLD,
        landed: LandedState = LandedState.ON_GROUND,
        timeMs: Long = 1000L
    ) = FlightObservation(
        armed = armed,
        mode = mode,
        landed = landed,
        receivedAtElapsedMs = timeMs,
        isFresh = true
    )

    @Test
    fun `Q01 seven-tier distance boundaries match specification`() {
        assertEquals(0, JoystickQuantizer7.quantizeMagnitude(0.0))
        assertEquals(0, JoystickQuantizer7.quantizeMagnitude(0.049))
        assertEquals(1, JoystickQuantizer7.quantizeMagnitude(0.05))
        assertEquals(1, JoystickQuantizer7.quantizeMagnitude(0.179))
        assertEquals(5, JoystickQuantizer7.quantizeMagnitude(0.18))
        assertEquals(10, JoystickQuantizer7.quantizeMagnitude(0.30))
        assertEquals(20, JoystickQuantizer7.quantizeMagnitude(0.42))
        assertEquals(40, JoystickQuantizer7.quantizeMagnitude(0.54))
        assertEquals(50, JoystickQuantizer7.quantizeMagnitude(0.70))
        assertEquals(70, JoystickQuantizer7.quantizeMagnitude(0.85))
        assertEquals(70, JoystickQuantizer7.quantizeMagnitude(1.0))
    }

    @Test
    fun `Q02 continuous sweep 1 to 20 to 70 and inward uses spatial hysteresis with zero time delay`() {
        val quantizer = JoystickQuantizer7(spatialHysteresis = 0.01)

        // Sweep outward: immediate transitions
        assertEquals(1, quantizer.updateMagnitude(0.06).levelPercent)
        assertEquals(20, quantizer.updateMagnitude(0.45).levelPercent)
        assertEquals(70, quantizer.updateMagnitude(0.90).levelPercent)

        // Slight inward jitter inside 1% hysteresis band at 0.85 boundary (0.845 >= 0.84) stays at 70%
        val heldStep = quantizer.updateMagnitude(0.845)
        assertEquals(70, heldStep.levelPercent)
        assertFalse(heldStep.levelChanged)

        // Cross below 0.84 -> immediately drops to 50%
        val step50 = quantizer.updateMagnitude(0.839)
        assertEquals(50, step50.levelPercent)
        assertTrue(step50.levelChanged)

        // Large inward jump -> immediately drops to 20% then 1% then 0% without time delay
        assertEquals(20, quantizer.updateMagnitude(0.45).levelPercent)
        assertEquals(1, quantizer.updateMagnitude(0.10).levelPercent)
        assertEquals(0, quantizer.updateMagnitude(0.02).levelPercent)
    }

    @Test
    fun `Q03 left joystick Yaw lock ignores vertical drift and does not alter CH3`() {
        val controller = AxisLockController()
        // Start in center-latched state, move horizontally to lock YAW_HORIZONTAL
        controller.onPointerDown(pointerId = 1, normalizedX = 0.0, normalizedY = 0.0, isCenterLatched = true)
        val lockedOut = controller.onPointerMove(pointerId = 1, normalizedX = 0.35, normalizedY = 0.01, isCenterLatched = true)!!
        assertEquals(LockedSingleAxis.YAW_HORIZONTAL, lockedOut.lockedAxis)
        assertEquals(10, lockedOut.yawLevelPercent)
        assertEquals(0, lockedOut.throttleLevelPercent)

        // Drift finger vertically to +0.80 while still holding Yaw gesture: throttle must remain 0
        val driftedOut = controller.onPointerMove(pointerId = 1, normalizedX = 0.35, normalizedY = 0.80, isCenterLatched = true)!!
        assertEquals(LockedSingleAxis.YAW_HORIZONTAL, driftedOut.lockedAxis)
        assertEquals(10, driftedOut.yawLevelPercent)
        assertEquals(0, driftedOut.throttleLevelPercent)
    }

    @Test
    fun `Q04 right joystick at 45 degrees and 40 percent tier outputs vectorized 28_284 percent per axis`() {
        val controller = DualAxisController()
        // Distance r = 0.60 falls in [0.54, 0.70) -> 40% tier
        val r = 0.60
        val dx = r / sqrt(2.0)
        val dy = r / sqrt(2.0)

        controller.onPointerDown(pointerId = 2, normalizedX = 0.0, normalizedY = 0.0)
        val out = controller.onPointerMove(pointerId = 2, normalizedX = dx, normalizedY = dy)!!

        assertEquals(40, out.magnitudeLevelPercent)
        assertEquals(0.2828427, out.rollRatio, 1e-4)
        assertEquals(0.2828427, out.pitchRatio, 1e-4)
        assertEquals(0.40, hypot(out.rollRatio, out.pitchRatio), 1e-6)
    }

    @Test
    fun `Q05 dual touch pointerId isolation between left and right joysticks`() {
        val repo = InputRepository()
        assertTrue(repo.onLeftDown(pointerId = 10, normX = 0.0, normY = 0.0, isCenterLatched = true))
        assertTrue(repo.onRightDown(pointerId = 20, normX = 0.0, normY = 0.0))

        // Pointer 20 cannot move left stick; pointer 10 cannot move right stick
        assertFalse(repo.onLeftMove(pointerId = 20, normX = 0.5, normY = 0.0, isCenterLatched = true))
        assertFalse(repo.onRightMove(pointerId = 10, normX = 0.5, normY = 0.5))

        // Valid moves with owner pointerIds succeed independently
        assertTrue(repo.onLeftMove(pointerId = 10, normX = 0.0, normY = 0.45, isCenterLatched = true))
        assertTrue(repo.onRightMove(pointerId = 20, normX = 0.60, normY = 0.0))

        assertEquals(20, repo.state.value.left.throttleLevelPercent)
        assertEquals(40, repo.state.value.right.magnitudeLevelPercent)

        // Releasing right pointer 20 does not release left pointer 10
        assertTrue(repo.onRightUpOrCancel(pointerId = 20))
        assertFalse(repo.state.value.right.isActive)
        assertTrue(repo.state.value.left.isActive)
        assertEquals(20, repo.state.value.left.throttleLevelPercent)
    }

    @Test
    fun `P01 4oo Roll Pitch Yaw neutral trims are 1511 1505 1515`() {
        val profile = AircraftProfiles.PROFILE_4OO
        assertEquals(1511, RcMapper.mapSignedRatioToPwm(profile.rc1, 0.0))
        assertEquals(1505, RcMapper.mapSignedRatioToPwm(profile.rc2, 0.0))
        assertEquals(1515, RcMapper.mapSignedRatioToPwm(profile.rc4, 0.0))
    }

    @Test
    fun `P02 all 15 discrete throttle levels match golden fixture table`() {
        val mapper = ThrottleMapperImpl(AircraftProfiles.PROFILE_4OO)
        val expected = mapOf(
            -70 to 1105,
            -50 to 1241,
            -40 to 1309,
            -20 to 1444,
            -10 to 1512,
            -5 to 1546,
            -1 to 1573,
            0 to 1580,
            1 to 1583,
            5 to 1597,
            10 to 1615,
            20 to 1649,
            40 to 1718,
            50 to 1753,
            70 to 1822
        )
        for ((level, pwm) in expected) {
            assertEquals("Mismatch at throttle level $level%", pwm, mapper.map(FlightPhase.CENTER_LATCHED, level))
        }
    }

    @Test
    fun `P03 throttle -70 0 +70 map to 1105 1580 1822`() {
        val mapper = ThrottleMapperImpl(AircraftProfiles.PROFILE_4OO)
        assertEquals(1105, mapper.map(FlightPhase.CENTER_LATCHED, -70))
        assertEquals(1580, mapper.map(FlightPhase.CENTER_LATCHED, 0))
        assertEquals(1822, mapper.map(FlightPhase.CENTER_LATCHED, +70))
    }

    @Test
    fun `F01 DISARMED to ARMING to ARMED_LOW keeps CH3 at 1105 throughout`() {
        val fsm = FlightStateMachineImpl()
        assertEquals(1105, fsm.snapshot().rcFrame.throttleUs)

        val d1 = fsm.reduce(PilotEvent.ArmPressed, freshObs(armed = false, mode = FlightMode.ALT_HOLD))
        assertEquals(FlightPhase.ARMING, d1.phase)
        assertEquals(1105, d1.rcFrame.throttleUs)

        // COMMAND_ACK ACCEPTED alone must keep phase ARMING and CH3=1105
        val dAck = fsm.reduce(PilotEvent.ArmAccepted, freshObs(armed = false, mode = FlightMode.ALT_HOLD))
        assertEquals(FlightPhase.ARMING, dAck.phase)
        assertEquals(1105, dAck.rcFrame.throttleUs)

        // HEARTBEAT armed=true transitions to ARMED_LOW and still outputs 1105
        val d2 = fsm.reduce(
            PilotEvent.TelemetryHeartbeat(mode = FlightMode.ALT_HOLD, armed = true, timeMs = 1200L),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, timeMs = 1200L)
        )
        assertEquals(FlightPhase.ARMED_LOW, d2.phase)
        assertEquals(1105, d2.rcFrame.throttleUs)
        assertFalse(d2.centerLatched)
    }

    @Test
    fun `F02 touch held down prior to ARM cannot trigger CenterLatch after armed`() {
        val fsm = FlightStateMachineImpl()
        // Touch down while still DISARMED
        fsm.reduce(
            PilotEvent.TakeoffTouchDown(pointerId = 1, startZone = LeftStickStartZone.BOTTOM_TAKEOFF_ROI, normY = -0.90),
            freshObs(armed = false, mode = FlightMode.ALT_HOLD)
        )
        fsm.reduce(PilotEvent.ArmPressed, freshObs(armed = false, mode = FlightMode.ALT_HOLD))
        fsm.reduce(
            PilotEvent.TelemetryHeartbeat(mode = FlightMode.ALT_HOLD, armed = true, timeMs = 1100L),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, timeMs = 1100L)
        )

        // Moving the pre-existing pointer 1 to center must NOT latch
        val moveDecision = fsm.reduce(
            PilotEvent.TakeoffTouchMove(pointerId = 1, normY = 0.0),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, timeMs = 1200L)
        )
        assertEquals(FlightPhase.ARMED_LOW, moveDecision.phase)
        assertFalse(moveDecision.centerLatched)
        assertEquals(1105, moveDecision.rcFrame.throttleUs)
    }

    @Test
    fun `F03 ARMED_LOW sweep from bottom to -20 percent then release returns to 1105`() {
        val fsm = FlightStateMachineImpl()
        fsm.reduce(PilotEvent.ArmPressed, freshObs(armed = false, mode = FlightMode.ALT_HOLD))
        fsm.reduce(
            PilotEvent.TelemetryHeartbeat(mode = FlightMode.ALT_HOLD, armed = true, timeMs = 1100L),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, timeMs = 1100L)
        )

        val dDown = fsm.reduce(
            PilotEvent.TakeoffTouchDown(pointerId = 2, startZone = LeftStickStartZone.BOTTOM_TAKEOFF_ROI, normY = -0.90),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, timeMs = 1200L)
        )
        assertEquals(FlightPhase.CENTER_APPROACH, dDown.phase)

        // Move to -0.45 (-20% tier -> 1444us), still below center band
        val dMove = fsm.reduce(
            PilotEvent.TakeoffTouchMove(pointerId = 2, normY = -0.45),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, timeMs = 1250L)
        )
        assertEquals(FlightPhase.CENTER_APPROACH, dMove.phase)
        assertEquals(1444, dMove.rcFrame.throttleUs)
        assertFalse(dMove.centerLatched)

        // Release before center -> reverts to ARMED_LOW (1105)
        val dUp = fsm.reduce(
            PilotEvent.TakeoffTouchUp(pointerId = 2),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, timeMs = 1300L)
        )
        assertEquals(FlightPhase.ARMED_LOW, dUp.phase)
        assertEquals(1105, dUp.rcFrame.throttleUs)
        assertFalse(dUp.centerLatched)
    }

    @Test
    fun `F04 ARMED_LOW sweep from bottom to center then release latches 1580 even while ON_GROUND`() {
        val fsm = FlightStateMachineImpl()
        fsm.reduce(PilotEvent.ArmPressed, freshObs(armed = false, mode = FlightMode.ALT_HOLD))
        fsm.reduce(
            PilotEvent.TelemetryHeartbeat(mode = FlightMode.ALT_HOLD, armed = true, timeMs = 1100L),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, timeMs = 1100L)
        )

        fsm.reduce(
            PilotEvent.TakeoffTouchDown(pointerId = 3, startZone = LeftStickStartZone.BOTTOM_TAKEOFF_ROI, normY = -0.90),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, landed = LandedState.ON_GROUND, timeMs = 1200L)
        )
        val dCenter = fsm.reduce(
            PilotEvent.TakeoffTouchMove(pointerId = 3, normY = 0.0),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, landed = LandedState.ON_GROUND, timeMs = 1250L)
        )
        assertTrue(dCenter.centerLatched)
        assertEquals(FlightPhase.CENTER_LATCHED, dCenter.phase)
        assertEquals(1580, dCenter.rcFrame.throttleUs)

        val dRelease = fsm.reduce(
            PilotEvent.TakeoffTouchUp(pointerId = 3),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, landed = LandedState.ON_GROUND, timeMs = 1300L)
        )
        assertTrue(dRelease.centerLatched)
        assertEquals(1580, dRelease.rcFrame.throttleUs)
    }

    @Test
    fun `F05 CENTER_LATCHED push upward to +20 percent outputs CH3 1649`() {
        val fsm = FlightStateMachineImpl()
        fsm.reduce(PilotEvent.ArmPressed, freshObs(armed = false, mode = FlightMode.LOITER))
        fsm.reduce(
            PilotEvent.TelemetryHeartbeat(mode = FlightMode.LOITER, armed = true, timeMs = 1100L),
            freshObs(armed = true, mode = FlightMode.LOITER, timeMs = 1100L)
        )
        fsm.reduce(
            PilotEvent.TakeoffTouchDown(pointerId = 4, startZone = LeftStickStartZone.BOTTOM_TAKEOFF_ROI, normY = -0.90),
            freshObs(armed = true, mode = FlightMode.LOITER, timeMs = 1200L)
        )
        fsm.reduce(
            PilotEvent.TakeoffTouchMove(pointerId = 4, normY = 0.0),
            freshObs(armed = true, mode = FlightMode.LOITER, timeMs = 1250L)
        )

        // Push up to +0.45 (+20% tier)
        val dClimb = fsm.reduce(
            PilotEvent.TakeoffTouchMove(pointerId = 4, normY = 0.45),
            freshObs(armed = true, mode = FlightMode.LOITER, timeMs = 1300L)
        )
        assertEquals(FlightPhase.CLIMB_REQUEST, dClimb.phase)
        assertEquals(1649, dClimb.rcFrame.throttleUs)
    }

    @Test
    fun `F06 disarmed confirmed clears CenterLatch and resets CH3 to 1105`() {
        val fsm = FlightStateMachineImpl()
        fsm.reduce(PilotEvent.ArmPressed, freshObs(armed = false, mode = FlightMode.ALT_HOLD))
        fsm.reduce(
            PilotEvent.TelemetryHeartbeat(mode = FlightMode.ALT_HOLD, armed = true, timeMs = 1100L),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, timeMs = 1100L)
        )
        fsm.reduce(
            PilotEvent.TakeoffTouchDown(pointerId = 5, startZone = LeftStickStartZone.BOTTOM_TAKEOFF_ROI, normY = -0.90),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, timeMs = 1200L)
        )
        fsm.reduce(
            PilotEvent.TakeoffTouchMove(pointerId = 5, normY = 0.0),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, timeMs = 1250L)
        )
        assertTrue(fsm.snapshot().centerLatched)

        val dDisarmed = fsm.reduce(
            PilotEvent.TelemetryHeartbeat(mode = FlightMode.ALT_HOLD, armed = false, timeMs = 2000L),
            freshObs(armed = false, mode = FlightMode.ALT_HOLD, timeMs = 2000L)
        )
        assertEquals(FlightPhase.DISARMED, dDisarmed.phase)
        assertFalse(dDisarmed.centerLatched)
        assertEquals(1105, dDisarmed.rcFrame.throttleUs)
    }

    @Test
    fun `F07 Activity pause during flight never drops CH3 to 1105 and neutralizes sticks to 1580`() {
        val fsm = FlightStateMachineImpl()
        fsm.reduce(PilotEvent.ArmPressed, freshObs(armed = false, mode = FlightMode.LOITER))
        fsm.reduce(
            PilotEvent.TelemetryHeartbeat(mode = FlightMode.LOITER, armed = true, timeMs = 1100L),
            freshObs(armed = true, mode = FlightMode.LOITER, timeMs = 1100L)
        )
        fsm.reduce(
            PilotEvent.TakeoffTouchDown(pointerId = 6, startZone = LeftStickStartZone.BOTTOM_TAKEOFF_ROI, normY = -0.90),
            freshObs(armed = true, mode = FlightMode.LOITER, timeMs = 1200L)
        )
        fsm.reduce(
            PilotEvent.TakeoffTouchMove(pointerId = 6, normY = 0.45),
            freshObs(armed = true, mode = FlightMode.LOITER, landed = LandedState.IN_AIR, timeMs = 1300L)
        )

        val dPaused = fsm.reduce(
            PilotEvent.ActivityPaused,
            freshObs(armed = true, mode = FlightMode.LOITER, landed = LandedState.IN_AIR, timeMs = 1400L)
        )
        assertEquals(FlightPhase.FLYING, dPaused.phase)
        assertTrue(dPaused.centerLatched)
        assertEquals(1580, dPaused.rcFrame.throttleUs)
        assertEquals(1511, dPaused.rcFrame.rollUs)
        assertEquals(1505, dPaused.rcFrame.pitchUs)
        assertEquals(1515, dPaused.rcFrame.yawUs)
    }

    @Test
    fun `F08 non-altitude-hold mode STABILIZE rejects altitude-hold ARM and takeoff assumptions`() {
        val fsm = FlightStateMachineImpl()
        val dArm = fsm.reduce(
            PilotEvent.ArmPressed,
            freshObs(armed = false, mode = FlightMode.STABILIZE, timeMs = 1000L)
        )
        assertEquals(FlightPhase.DISARMED, dArm.phase)
        assertNull(dArm.outboundCommand)
        assertEquals(1105, dArm.rcFrame.throttleUs)
    }

    @Test
    fun `F09 LANDING preserves Roll Pitch Yaw reposition with CH3 1580 and supports go-around to ALT_HOLD`() {
        val fsm = FlightStateMachineImpl()
        fsm.reduce(PilotEvent.ArmPressed, freshObs(armed = false, mode = FlightMode.LOITER))
        fsm.reduce(
            PilotEvent.TelemetryHeartbeat(mode = FlightMode.LOITER, armed = true, timeMs = 1100L),
            freshObs(armed = true, mode = FlightMode.LOITER, timeMs = 1100L)
        )
        fsm.reduce(
            PilotEvent.TakeoffTouchDown(pointerId = 7, startZone = LeftStickStartZone.BOTTOM_TAKEOFF_ROI, normY = -0.90),
            freshObs(armed = true, mode = FlightMode.LOITER, timeMs = 1200L)
        )
        fsm.reduce(
            PilotEvent.TakeoffTouchMove(pointerId = 7, normY = 0.0),
            freshObs(armed = true, mode = FlightMode.LOITER, landed = LandedState.IN_AIR, timeMs = 1250L)
        )
        fsm.reduce(
            PilotEvent.TelemetryLandedState(state = LandedState.IN_AIR, timeMs = 1260L),
            freshObs(armed = true, mode = FlightMode.LOITER, landed = LandedState.IN_AIR, timeMs = 1260L)
        )

        // Pilot presses LAND: state does not become LANDING until FC HEARTBEAT confirms mode=LAND
        val dLandPressed = fsm.reduce(
            PilotEvent.LandPressed,
            freshObs(armed = true, mode = FlightMode.LOITER, landed = LandedState.IN_AIR, timeMs = 1300L)
        )
        assertEquals(FlightPhase.FLYING, dLandPressed.phase)
        assertTrue(dLandPressed.outboundCommand is OutboundFlightCommand.RequestModeFiveCycle)

        // FC confirms LAND mode
        val dLanding = fsm.reduce(
            PilotEvent.TelemetryHeartbeat(mode = FlightMode.LAND, armed = true, timeMs = 1400L),
            freshObs(armed = true, mode = FlightMode.LAND, landed = LandedState.IN_AIR, timeMs = 1400L)
        )
        assertEquals(FlightPhase.LANDING, dLanding.phase)
        assertEquals(1580, dLanding.rcFrame.throttleUs)

        // Pilot repositions Roll/Pitch/Yaw during LANDING (LAND_REPOSITION=1)
        fsm.submitJoystick(JoystickInput(rollRatio = 0.20, pitchRatio = -0.20, throttleLevelPercent = -50, yawLevelPercent = 10))
        val landingSnap = fsm.snapshot()
        assertEquals(1580, landingSnap.rcFrame.throttleUs)
        assertTrue(landingSnap.rcFrame.rollUs > 1511)
        assertTrue(landingSnap.rcFrame.pitchUs < 1505)
        assertTrue(landingSnap.rcFrame.yawUs > 1515)

        // Pilot aborts landing by switching back to ALT_HOLD and FC HEARTBEAT confirms while still armed in air
        val dGoAround = fsm.reduce(
            PilotEvent.TelemetryHeartbeat(mode = FlightMode.ALT_HOLD, armed = true, timeMs = 1600L),
            freshObs(armed = true, mode = FlightMode.ALT_HOLD, landed = LandedState.IN_AIR, timeMs = 1600L)
        )
        assertEquals(FlightPhase.FLYING, dGoAround.phase)
        assertTrue(dGoAround.centerLatched)
        assertEquals(1580, dGoAround.rcFrame.throttleUs)
    }

    @Test
    fun `A01 A02 A03 A05 four-tap emergency stop requires 4 valid taps and waits for FC disarm confirmation`() {
        val gen = ActionIdGenerator(sessionId = 0x01020304u)
        val controller = EmergencyStopController(gen, maxInterTapMs = 650L, maxTotalSpanMs = 2000L)

        // A01: Taps 1, 2, 3 produce 0 emergency events
        val t1 = controller.onTap(1000L)
        val t2 = controller.onTap(1200L)
        val t3 = controller.onTap(1400L)
        assertFalse(t1.triggeredNow)
        assertFalse(t2.triggeredNow)
        assertFalse(t3.triggeredNow)
        assertNull(t1.actionId)
        assertNull(t2.actionId)
        assertNull(t3.actionId)
        assertEquals(3, t3.tapCount)

        // A03: Timeout (> 650ms gap) resets tap counter, 0 emergency events
        val tAfterTimeout = controller.onTap(2200L)
        assertFalse(tAfterTimeout.triggeredNow)
        assertEquals(1, tAfterTimeout.tapCount)

        // A02: Complete 4 valid taps within window -> triggers exactly once on tap 4
        assertFalse(controller.onTap(2400L).triggeredNow)
        assertFalse(controller.onTap(2600L).triggeredNow)
        val t4 = controller.onTap(2800L)
        assertTrue(t4.triggeredNow)
        assertNotNull(t4.actionId)
        assertEquals(1u, t4.actionId)

        // Subsequent tap 5 does not generate a duplicate emergency event
        val t5 = controller.onTap(2900L)
        assertFalse(t5.triggeredNow)
        assertNull(t5.actionId)

        // A05: Verify state machine reports waiting for FC confirmation until HEARTBEAT armed=false
        val fsm = FlightStateMachineImpl()
        fsm.reduce(PilotEvent.EmergencyTap(100L), freshObs(armed = true))
        fsm.reduce(PilotEvent.EmergencyTap(250L), freshObs(armed = true))
        fsm.reduce(PilotEvent.EmergencyTap(400L), freshObs(armed = true))
        val d4 = fsm.reduce(PilotEvent.EmergencyTap(550L), freshObs(armed = true))
        assertEquals(FlightPhase.EMERGENCY_LOCK, d4.phase)
        assertFalse(d4.emergencyConfirmedByFc)

        val dStillArmed = fsm.reduce(
            PilotEvent.TelemetryHeartbeat(mode = FlightMode.ALT_HOLD, armed = true, timeMs = 600L),
            freshObs(armed = true, timeMs = 600L)
        )
        assertFalse(dStillArmed.emergencyConfirmedByFc)

        val dConfirmed = fsm.reduce(
            PilotEvent.TelemetryHeartbeat(mode = FlightMode.ALT_HOLD, armed = false, timeMs = 700L),
            freshObs(armed = false, timeMs = 700L)
        )
        assertTrue(dConfirmed.emergencyConfirmedByFc)
    }

    @Test
    fun `M01 ActionDispatcher emits 5 consecutive MODE_EVENT cycles each carrying latest RcFrame`() {
        val dispatcher = ActionDispatcher()
        dispatcher.enqueueCommand(
            OutboundFlightCommand.RequestModeFiveCycle(targetMode = FlightMode.LOITER, actionId = 99u),
            armActionIdProvider = { 1u }
        )

        for (cycle in 1..5) {
            val latestRc = RcFrame(rollUs = 1511 + cycle, pitchUs = 1505, throttleUs = 1580, yawUs = 1515)
            val plan = dispatcher.nextTickPlan(latestRc)
            assertTrue("Cycle $cycle should be SendModeWithRc", plan is ActionDispatcher.TickDispatchPlan.SendModeWithRc)
            val modePlan = plan as ActionDispatcher.TickDispatchPlan.SendModeWithRc
            assertEquals(99u, modePlan.actionId)
            assertEquals(FlightMode.LOITER, modePlan.targetMode)
            assertEquals(latestRc, modePlan.rcFrame)
        }

        // Cycle 6 returns to normal RC
        val rc6 = RcFrame(1511, 1505, 1580, 1515)
        val plan6 = dispatcher.nextTickPlan(rc6)
        assertTrue(plan6 is ActionDispatcher.TickDispatchPlan.SendNormalRc)
    }
}
