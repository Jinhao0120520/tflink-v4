package tw.taiwanfly.tflink.data

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import tw.taiwanfly.tflink.domain.flight.FlightMode
import tw.taiwanfly.tflink.domain.flight.FlightObservation
import tw.taiwanfly.tflink.domain.flight.LandedState

data class TelemetrySnapshot(
    val isDemoMode: Boolean = false,
    val connected: Boolean = false,
    val isStale: Boolean = true,
    val mode: FlightMode = FlightMode.UNKNOWN,
    val armed: Boolean = false,
    val landedState: LandedState = LandedState.UNDEFINED,
    val relativeAltitudeMeters: Double? = null,
    val groundSpeedMetersPerSec: Double? = null,
    val batteryVoltageVolts: Double? = null,
    val batteryRemainingPercent: Int? = null,
    val gpsSatellitesVisible: Int? = null,
    val gpsFixType: Int = 0,
    val latitudeDeg: Double? = null,
    val longitudeDeg: Double? = null,
    val dataRateBytesPerSec: Int = 0,
    val telemetryAgeMs: Long? = null,
    val lastHeartbeatElapsedMs: Long = 0L,
    val autopilotFirmwareInfo: String = "UNVERIFIED"
) {
    val hasValidGpsFix: Boolean
        get() = !isStale && gpsFixType >= 3 && latitudeDeg != null && longitudeDeg != null

    fun toFlightObservation(nowElapsedMs: Long, staleThresholdMs: Long = 1500L): FlightObservation {
        val fresh = !isStale && lastHeartbeatElapsedMs > 0L && (nowElapsedMs - lastHeartbeatElapsedMs) <= staleThresholdMs
        return FlightObservation(
            armed = if (fresh) armed else null,
            mode = if (fresh) mode else null,
            landed = if (fresh) landedState else LandedState.UNDEFINED,
            receivedAtElapsedMs = lastHeartbeatElapsedMs,
            isFresh = fresh
        )
    }
}

interface TelemetryRepository {
    val telemetry: StateFlow<TelemetrySnapshot>
    fun updateSnapshot(transform: (TelemetrySnapshot) -> TelemetrySnapshot)
    fun markStale(nowElapsedMs: Long)
}

class LiveTelemetryRepository : TelemetryRepository {
    private val _telemetry = MutableStateFlow(TelemetrySnapshot(isDemoMode = false))
    override val telemetry: StateFlow<TelemetrySnapshot> = _telemetry.asStateFlow()

    @Synchronized
    override fun updateSnapshot(transform: (TelemetrySnapshot) -> TelemetrySnapshot) {
        _telemetry.value = transform(_telemetry.value)
    }

    @Synchronized
    override fun markStale(nowElapsedMs: Long) {
        val cur = _telemetry.value
        val age = if (cur.lastHeartbeatElapsedMs > 0L) (nowElapsedMs - cur.lastHeartbeatElapsedMs) else null
        _telemetry.value = cur.copy(isStale = true, telemetryAgeMs = age)
    }
}

/**
 * FakeTelemetryRepository for P02 UI preview/demo mode.
 * Clearly labeled isDemoMode = true so UI displays an explicit [DEMO] badge and never claims real hardware connection.
 */
class FakeTelemetryRepository(
    initialElapsedMs: Long = 1000L
) : TelemetryRepository {
    private val _telemetry = MutableStateFlow(
        TelemetrySnapshot(
            isDemoMode = true,
            connected = true,
            isStale = false,
            mode = FlightMode.ALT_HOLD,
            armed = false,
            landedState = LandedState.ON_GROUND,
            relativeAltitudeMeters = 0.0,
            groundSpeedMetersPerSec = 0.0,
            batteryVoltageVolts = 15.8,
            batteryRemainingPercent = 88,
            gpsSatellitesVisible = 14,
            gpsFixType = 3,
            latitudeDeg = 25.0330,
            longitudeDeg = 121.5654,
            dataRateBytesPerSec = 2140,
            telemetryAgeMs = 20L,
            lastHeartbeatElapsedMs = initialElapsedMs,
            autopilotFirmwareInfo = "DEMO (SITL/Hardware Pending)"
        )
    )
    override val telemetry: StateFlow<TelemetrySnapshot> = _telemetry.asStateFlow()

    @Synchronized
    override fun updateSnapshot(transform: (TelemetrySnapshot) -> TelemetrySnapshot) {
        _telemetry.value = transform(_telemetry.value)
    }

    @Synchronized
    override fun markStale(nowElapsedMs: Long) {
        _telemetry.value = _telemetry.value.copy(isStale = true)
    }
}
