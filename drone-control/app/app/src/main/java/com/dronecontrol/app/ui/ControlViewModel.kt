package com.dronecontrol.app.ui

import android.app.Application
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.dronecontrol.app.data.DroneLinkRepository
import com.dronecontrol.app.data.DroneEndpoint
import com.dronecontrol.app.data.EspConfigClient
import com.dronecontrol.app.data.JoystickQuantizer
import com.dronecontrol.app.data.MessageLog
import com.dronecontrol.app.data.limitUpwardInput
import com.dronecontrol.app.model.ControlState
import com.dronecontrol.app.model.DeviceConfig
import com.dronecontrol.app.model.SafetyCommand
import com.dronecontrol.app.model.Severity
import com.dronecontrol.app.model.StatusMessage
import com.dronecontrol.app.model.StickVector
import com.dronecontrol.app.model.Telemetry
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

class ControlViewModel(application: Application) : AndroidViewModel(application) {
    private val configClient = EspConfigClient(application.applicationContext)
    private val preferences = application.getSharedPreferences("drone_config", 0)
    private val _control = MutableStateFlow(ControlState())
    val control: StateFlow<ControlState> = _control.asStateFlow()

    private val _leftStick = MutableStateFlow(StickVector())
    val leftStick: StateFlow<StickVector> = _leftStick.asStateFlow()

    private val _telemetry = MutableStateFlow(Telemetry())
    val telemetry: StateFlow<Telemetry> = _telemetry.asStateFlow()
    val droneHost = DroneEndpoint.host

    private val messageLog = MessageLog()
    val messages: StateFlow<List<StatusMessage>> = messageLog.messages

    private val repository = DroneLinkRepository(
        onMessage = ::reportMessage,
        onTelemetry = { _telemetry.value = it },
    )

    fun reportMessage(message: StatusMessage) = messageLog.add(message)

    private val _deviceConfig = MutableStateFlow(loadDeviceConfig())
    val deviceConfig: StateFlow<DeviceConfig> = _deviceConfig.asStateFlow()

    init {
        viewModelScope.launch { repository.runControlLoop() }
        viewModelScope.launch { repository.runDiscoveryLoop() }
        viewModelScope.launch { repository.runTelemetryLoop() }
    }

    fun setHorizontal(value: StickVector) = mutate { copy(horizontal = JoystickQuantizer.free(value)) }

    fun setVerticalYaw(value: StickVector) {
        val quantized = JoystickQuantizer.cross(value)
        _leftStick.value = quantized
        val limited = limitUpwardInput(quantized, _telemetry.value, _deviceConfig.value.maxAltitudeMeters)
        limited.blockedReason?.let {
            reportMessage(StatusMessage(Severity.WARNING, "[電子圍籬/App] $it；下降、Yaw 與 XY 仍可操作"))
        }
        val level = (limited.stick.y * JoystickQuantizer.LEVELS).toInt().coerceIn(-8, 8)
        mutate { copy(verticalLevel = level, yaw = quantized.x) }
    }

    fun setControlEnabled(enabled: Boolean): Boolean {
        if (enabled) {
            val value = _telemetry.value
            val reason = when {
                !_deviceConfig.value.telemetryEnabled -> "設定中的飛控數傳尚未開啟"
                !value.connected -> "尚未收到飛控 HEARTBEAT"
                value.gpsSatellites < 6 -> "GPS 衛星不足 6 顆"
                else -> null
            }
            if (reason != null) {
                reportMessage(StatusMessage(Severity.ERROR, "[起飛檢查] $reason，禁止解除安全鎖"))
                return false
            }
        }
        _leftStick.value = StickVector()
        mutate { ControlState(controlEnabled = enabled) }
        reportMessage(StatusMessage(Severity.INFO, if (enabled) "[控制] 已請求 GUIDED，等待飛控確認" else "[控制] 已鎖定並停止遙控輸出"))
        return true
    }

    fun sendSafetyCommand(command: SafetyCommand) {
        viewModelScope.launch {
            repository.sendSafetyCommand(command)
            reportMessage(StatusMessage(Severity.WARNING, "[控制] $command 尚未接上飛控，未送出"))
        }
    }

    fun saveDeviceConfig(config: DeviceConfig) {
        viewModelScope.launch {
            reportMessage(StatusMessage(Severity.INFO, "[設定] 正在把 JSON 寫入 ESP32…"))
            runCatching { withContext(Dispatchers.IO) { configClient.save(config) } }
                .onSuccess {
                    _deviceConfig.value = config
                    preferences.edit()
                        .putString("wifi_ssid", config.wifiSsid)
                        .putString("wifi_password", config.wifiPassword)
                        .putBoolean("telemetry_enabled", config.telemetryEnabled)
                        .putFloat("max_altitude_meters", config.maxAltitudeMeters)
                        .putBoolean("video_enabled", config.videoEnabled)
                        .putBoolean("aruco_landing_enabled", config.arucoLandingEnabled)
                        .apply()
                    reportMessage(StatusMessage(Severity.INFO, "[設定] ESP32 已確認 JSON；正在切換 Wi-Fi"))
                }
                .onFailure {
                    reportMessage(StatusMessage(Severity.ERROR, "[設定] ESP32 儲存失敗：${it.localizedMessage}"))
                }
        }
    }

    private fun loadDeviceConfig(): DeviceConfig {
        return DeviceConfig(
            wifiSsid = preferences.getString("wifi_ssid", "DroneControl") ?: "DroneControl",
            wifiPassword = preferences.getString("wifi_password", "") ?: "",
            telemetryEnabled = if (preferences.contains("telemetry_enabled")) {
                preferences.getBoolean("telemetry_enabled", true)
            } else true,
            maxAltitudeMeters = preferences.getFloat("max_altitude_meters", 30f),
            videoEnabled = preferences.getBoolean("video_enabled", true),
            arucoLandingEnabled = preferences.getBoolean("aruco_landing_enabled", false),
        )
    }

    private fun mutate(block: ControlState.() -> ControlState) {
        _control.update(block)
        repository.updateControl(_control.value)
    }
}
