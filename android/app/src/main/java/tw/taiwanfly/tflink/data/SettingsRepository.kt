package tw.taiwanfly.tflink.data

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

enum class PreferredControlTransport {
    WIFI_UDP,
    USB_ESPNOW,
    SITL_MOCK
}

data class ConnectionConfig(
    val preferredTransport: PreferredControlTransport = PreferredControlTransport.WIFI_UDP,
    val airWifiHost: String = "192.168.4.1",
    val controlUdpPort: Int = 17301,
    val telemetryUdpPort: Int = 17302,
    val videoUdpPort: Int = 17303,
    val controlRateHz: Int = 50,
    val linkStaleTimeoutMs: Long = 300L,
    val arucoEnabled: Boolean = true,
    val rightStickVectorMode: Boolean = true,
    val arucoDictionaryName: String = "DICT_4X4_50",
    val markerSizeMeters: Double? = null
)

class SettingsRepository {
    private val _config = MutableStateFlow(ConnectionConfig())
    val config: StateFlow<ConnectionConfig> = _config.asStateFlow()

    fun update(transform: (ConnectionConfig) -> ConnectionConfig) {
        _config.value = transform(_config.value)
    }
}

data class FlightLogEntry(
    val id: Long,
    val timestampMs: Long,
    val severity: String,
    val message: String
)

class FlightLogRepository(private val maxEntries: Int = 100) {
    private var nextId = 2L
    private val _entries = MutableStateFlow<List<FlightLogEntry>>(
        listOf(
            FlightLogEntry(1L, 0L, "INFO", "TFLink V4.0 初始化完成 (4oo profile, RC3_MIN=1105, CENTER=1580)"),
            FlightLogEntry(2L, 0L, "WARN", "安全提示：FS_GCS_ENABLE=0, ARMING_CHECK=0，實飛前須通過 GATE 驗證")
        )
    )
    val entries: StateFlow<List<FlightLogEntry>> = _entries.asStateFlow()

    @Synchronized
    fun append(severity: String, message: String, timestampMs: Long = System.currentTimeMillis()) {
        val current = _entries.value
        val entry = FlightLogEntry(id = ++nextId, timestampMs = timestampMs, severity = severity, message = message)
        _entries.value = (current + entry).takeLast(maxEntries)
    }
}
