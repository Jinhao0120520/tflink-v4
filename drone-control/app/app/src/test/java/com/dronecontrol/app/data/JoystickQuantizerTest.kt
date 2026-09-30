package com.dronecontrol.app.data

import com.dronecontrol.app.model.StickVector
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.sqrt

class JoystickQuantizerTest {
    @Test fun deadZoneReturnsNeutral() = assertEquals(StickVector(), JoystickQuantizer.free(StickVector(0.02f, 0.03f)))

    @Test fun fullDiagonalIsCappedAtOne() {
        val result = JoystickQuantizer.free(StickVector(1f, 1f))
        assertEquals(1f, sqrt(result.x * result.x + result.y * result.y), 0.0001f)
    }

    @Test fun crossKeepsOnlyDominantAxisAndEightLevels() {
        val result = JoystickQuantizer.cross(StickVector(0.31f, 0.8f))
        assertEquals(0f, result.x, 0f)
        assertTrue(result.y in 0.125f..1f)
        assertEquals(0f, result.y * 8f % 1f, 0.0001f)
    }
}
