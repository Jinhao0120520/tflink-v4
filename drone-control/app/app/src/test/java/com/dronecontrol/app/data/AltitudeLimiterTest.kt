package com.dronecontrol.app.data

import com.dronecontrol.app.model.StickVector
import com.dronecontrol.app.model.Telemetry
import org.junit.Assert.*
import org.junit.Test

class AltitudeLimiterTest {
    @Test fun upwardInputIsBlockedWithoutTelemetry() {
        val result = limitUpwardInput(StickVector(0.4f, 1f), Telemetry(), 30f)
        assertEquals(0f, result.stick.y, 0f)
        assertEquals(0.4f, result.stick.x, 0f)
        assertNotNull(result.blockedReason)
    }

    @Test fun upwardInputIsBlockedAtFence() {
        val result = limitUpwardInput(
            StickVector(-0.2f, 0.5f),
            Telemetry(connected = true, altitudeMeters = 30f),
            30f,
        )
        assertEquals(0f, result.stick.y, 0f)
    }

    @Test fun ascentBelowFenceAndAllDescentRemainAvailable() {
        assertEquals(0.5f, limitUpwardInput(
            StickVector(y = 0.5f), Telemetry(connected = true, altitudeMeters = 29.9f), 30f,
        ).stick.y, 0f)
        assertEquals(-1f, limitUpwardInput(StickVector(y = -1f), Telemetry(), 30f).stick.y, 0f)
    }
}
