package tw.taiwanfly.tflink.ui.map

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import tw.taiwanfly.tflink.vision.ArucoEngine
import tw.taiwanfly.tflink.vision.CameraCalibration
import tw.taiwanfly.tflink.vision.OpenCvRuntime

class MapAndOpenCvIntegrationTest {

    @Test
    fun `webMercatorProjection projects Taipei 101 coordinates to exact slippy map tile and URL`() {
        val lat = 25.033964
        val lon = 121.564468
        val coord = WebMercatorProjection.project(lat, lon, zoom = 17)
        assertEquals(17, coord.zoom)
        assertTrue(coord.xTile in 109700..109900)
        assertTrue(coord.yTile in 56100..56300)
        assertTrue(coord.fracX in 0.0..1.0)
        assertTrue(coord.fracY in 0.0..1.0)

        val url = WebMercatorProjection.tileUrl(coord.zoom, coord.xTile, coord.yTile)
        assertEquals("https://tile.openstreetmap.org/17/${coord.xTile}/${coord.yTile}.png", url)

        val (nx, ny) = WebMercatorProjection.toNormalizedMercator(lat, lon)
        val (unprojLat, unprojLon) = WebMercatorProjection.unprojectNormalized(nx, ny)
        assertEquals(lat, unprojLat, 1e-6)
        assertEquals(lon, unprojLon, 1e-6)
    }

    @Test
    fun `openCvRuntime initializes and ArucoEngine detects DICT_4X4_50 with 3D pose`() {
        assertTrue(OpenCvRuntime.ensureInitialized())
        assertTrue(OpenCvRuntime.isInitialized)
        assertTrue(OpenCvRuntime.runtimeBackendDescription.contains("DICT_4X4_50"))

        val engine = ArucoEngine("DICT_4X4_50")
        val luma = engine.renderSyntheticMarkerLuma(
            imageWidth = 320,
            imageHeight = 240,
            markerId = 3,
            topLeftX = 100,
            topLeftY = 60,
            markerSizePx = 120,
            rotationDegrees = 90
        )

        val uncalibrated = engine.detectMarkersLuma(
            luma = luma,
            width = 320,
            height = 240,
            frameId = 42u,
            captureAgeMs = 8L,
            calibration = null,
            markerSizeMeters = null
        )
        assertEquals(1, uncalibrated.size)
        assertEquals(3, uncalibrated[0].id)
        assertNull(uncalibrated[0].pose3d)

        val calib = CameraCalibration(
            profileId = "OV3660-QVGA",
            imageWidth = 320,
            imageHeight = 240,
            cameraMatrix3x3 = doubleArrayOf(
                280.0, 0.0, 160.0,
                0.0, 280.0, 120.0,
                0.0, 0.0, 1.0
            ),
            distCoeffs = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0)
        )
        val calibrated = engine.detectMarkersLuma(
            luma = luma,
            width = 320,
            height = 240,
            frameId = 43u,
            captureAgeMs = 8L,
            calibration = calib,
            markerSizeMeters = 0.15
        )
        assertEquals(1, calibrated.size)
        assertNotNull(calibrated[0].pose3d)
        assertTrue(calibrated[0].pose3d!!.tvecMeters[2] > 0.1)
    }

    @Test
    fun `flightViewModel has public Java no-arg constructor and ViewModelProvider Factory for Android Activity launch`() {
        val reflectedVm = tw.taiwanfly.tflink.ui.flight.FlightViewModel::class.java
            .getDeclaredConstructor()
            .newInstance()
        assertNotNull(reflectedVm.uiState.value)

        val factoryVm = tw.taiwanfly.tflink.ui.flight.FlightViewModel.Factory
            .create(tw.taiwanfly.tflink.ui.flight.FlightViewModel::class.java)
        assertNotNull(factoryVm.uiState.value)

        // Exercise every Settings button action and verify zero duplicate log IDs
        factoryVm.onAction(tw.taiwanfly.tflink.ui.flight.FlightUiAction.ToggleSettingsModal)
        factoryVm.onAction(tw.taiwanfly.tflink.ui.flight.FlightUiAction.ToggleDemoMode(false))
        factoryVm.onAction(tw.taiwanfly.tflink.ui.flight.FlightUiAction.ToggleDemoMode(true))
        factoryVm.onAction(tw.taiwanfly.tflink.ui.flight.FlightUiAction.ToggleRightStickVectorMode(false))
        factoryVm.onAction(tw.taiwanfly.tflink.ui.flight.FlightUiAction.ToggleRightStickVectorMode(true))
        factoryVm.onAction(tw.taiwanfly.tflink.ui.flight.FlightUiAction.ToggleArucoEnabled(false))
        factoryVm.onAction(tw.taiwanfly.tflink.ui.flight.FlightUiAction.ToggleArucoEnabled(true))
        factoryVm.onAction(tw.taiwanfly.tflink.ui.flight.FlightUiAction.ResetEmergencyLock)
        factoryVm.onAction(
            tw.taiwanfly.tflink.ui.flight.FlightUiAction.SelectTransport(
                tw.taiwanfly.tflink.data.PreferredControlTransport.SITL_MOCK
            )
        )
        val logs = factoryVm.uiState.value.logs
        assertEquals("FlightLogEntry IDs must be strictly unique for Compose LazyColumn", logs.size, logs.map { it.id }.distinct().size)
    }
}
