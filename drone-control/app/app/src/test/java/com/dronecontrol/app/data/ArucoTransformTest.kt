package com.dronecontrol.app.data

import org.junit.Assert.assertEquals
import org.junit.Test

class ArucoTransformTest {
    @Test fun imageCenterHasZeroOffsetAfterGpuRotation() {
        val offset = calculateDisplayedOffset(160.0, 120.0, 320, 240, 640, 480)
        assertEquals(0, offset.dxPixels)
        assertEquals(0, offset.dyPixels)
        assertEquals(0, offset.distancePixels)
    }

    @Test fun displayRotationReversesOffsetDirection() {
        val offset = calculateDisplayedOffset(200.0, 90.0, 320, 240, 640, 480)
        assertEquals(-80, offset.dxPixels)
        assertEquals(60, offset.dyPixels)
        assertEquals(100, offset.distancePixels)
    }

    @Test fun targetSpecificationIsExact() {
        assertEquals(27, ArucoDetectorEngine.TARGET_ID)
    }
}