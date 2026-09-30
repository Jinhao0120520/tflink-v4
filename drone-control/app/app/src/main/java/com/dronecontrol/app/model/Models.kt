package com.dronecontrol.app.model

import org.json.JSONObject

data class StickVector(val x: Float = 0f, val y: Float = 0f)

data class ControlState(
    val horizontal: StickVector = StickVector(),
    val verticalLevel: Int = 0,
    val yaw: Float = 0f,
    val controlEnabled: Boolean = false,
)

data class Telemetry(
    val connected: Boolean = false,
    val flightMode: String = "DISCONNECTED",
    val gpsSatellites: Int = 0,
    val batteryPercent: Int = 0,
    val altitudeMeters: Float = 0f,
    val speedMetersPerSecond: Float = 0f,
    val latencyMs: Long = 0,
)

enum class SafetyCommand { RTL, LAND, EMERGENCY }

data class StatusMessage(
    val severity: Severity,
    val text: String,
    val timestampMs: Long = System.currentTimeMillis(),
)

enum class Severity { INFO, WARNING, ERROR, CRITICAL }

data class DeviceConfig(
    val wifiSsid: String = "DroneControl",
    val wifiPassword: String = "",
    val telemetryEnabled: Boolean = true,
    val maxAltitudeMeters: Float = 30f,
    val videoEnabled: Boolean = true,
    val arucoLandingEnabled: Boolean = false,
) {
    fun toJson(maskPassword: Boolean = false): String = JSONObject()
        .put("config_version", 3)
        .put(
            "wifi",
            JSONObject()
                .put("ssid", wifiSsid)
                .put("password", if (maskPassword && wifiPassword.isNotEmpty()) "********" else wifiPassword),
        )
        .put(
            "mavlink",
            JSONObject()
                .put("enabled", telemetryEnabled)
                .put("mission_planner_mode", if (telemetryEnabled) "SERVICE" else "OFF"),
        )
        .put(
            "flight_limit",
            JSONObject().put("max_altitude", maxAltitudeMeters.toDouble()),
        )
        .put(
            "features",
            JSONObject()
                .put("video_enabled", videoEnabled)
                .put("aruco_landing_enabled", arucoLandingEnabled),
        )
        .toString(2)
}
