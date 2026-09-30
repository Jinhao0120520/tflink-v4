package com.dronecontrol.app.ui

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Surface
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.input.PasswordVisualTransformation
import androidx.compose.ui.unit.dp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.lifecycle.viewmodel.compose.viewModel
import com.dronecontrol.app.model.DeviceConfig
import com.dronecontrol.app.model.SafetyCommand
import com.dronecontrol.app.model.Severity
import com.dronecontrol.app.model.Telemetry
import kotlinx.coroutines.delay
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.math.abs
import kotlin.math.sqrt

@Composable
fun DroneControlApp(vm: ControlViewModel = viewModel()) {
    val control by vm.control.collectAsStateWithLifecycle()
    val leftStick by vm.leftStick.collectAsStateWithLifecycle()
    val telemetry by vm.telemetry.collectAsStateWithLifecycle()
    val droneHost by vm.droneHost.collectAsStateWithLifecycle()
    val messages by vm.messages.collectAsStateWithLifecycle()
    val deviceConfig by vm.deviceConfig.collectAsStateWithLifecycle()
    val haptics = rememberHapticController()
    val messageTimeFormat = remember { SimpleDateFormat("HH:mm:ss", Locale.getDefault()) }
    var safetyUnlocked by remember { mutableStateOf(false) }
    var settingsOpen by remember { mutableStateOf(false) }

    MaterialTheme {
        Surface(Modifier.fillMaxSize(), color = Color(0xFF07131D)) {
            Column(Modifier.fillMaxSize()) {
                TelemetryBar(telemetry) {
                    haptics.crispClick()
                    settingsOpen = true
                }
                Box(
                    Modifier
                        .weight(1f)
                        .fillMaxWidth()
                        .background(Color(0xFF102532)),
                ) {
                    if (deviceConfig.videoEnabled) {
                        MjpegVideo(
                            host = droneHost,
                            arucoEnabled = deviceConfig.arucoLandingEnabled,
                            modifier = Modifier.fillMaxSize(),
                            onTapHaptic = haptics::crispClick,
                            onMessage = vm::reportMessage,
                        )
                    } else {
                        Box(Modifier.fillMaxSize(), contentAlignment = Alignment.Center) {
                            Text("影像已在設定中關閉", color = Color.White)
                        }
                    }
                    Row(
                        Modifier.fillMaxSize().padding(24.dp),
                        horizontalArrangement = Arrangement.SpaceBetween,
                        verticalAlignment = Alignment.Bottom,
                    ) {
                        Column(horizontalAlignment = Alignment.CenterHorizontally) {
                            VirtualJoystick(
                                value = leftStick,
                                onValueChange = vm::setVerticalYaw,
                                constraint = JoystickConstraint.CROSS,
                                onMagnitudeFeedback = haptics::stickMagnitude,
                                onReleased = haptics::crispClick,
                            )
                            val leftPercent = (maxOf(abs(leftStick.x), abs(leftStick.y)) * 100).toInt()
                            val direction = when {
                                leftStick.y > 0.04f -> "上升"
                                leftStick.y < -0.04f -> "下降"
                                leftStick.x > 0.04f -> "右旋"
                                leftStick.x < -0.04f -> "左旋"
                                else -> "置中"
                            }
                            Text("十字升降 / Yaw  $direction $leftPercent%  檔位 ${control.verticalLevel}", color = Color.White)
                        }
                        Column(horizontalAlignment = Alignment.CenterHorizontally) {
                            VirtualJoystick(
                                value = control.horizontal,
                                onValueChange = vm::setHorizontal,
                                onMagnitudeFeedback = haptics::stickMagnitude,
                                onReleased = haptics::crispClick,
                            )
                            val magnitude = sqrt(
                                control.horizontal.x * control.horizontal.x +
                                    control.horizontal.y * control.horizontal.y,
                            ).coerceIn(0f, 1f)
                            Text("360° 水平移動  ${(magnitude * 100).toInt()}%", color = Color.White)
                        }
                    }
                }
                Row(
                    Modifier.fillMaxWidth().padding(8.dp),
                    horizontalArrangement = Arrangement.spacedBy(8.dp, Alignment.CenterHorizontally),
                ) {
                    Row(verticalAlignment = Alignment.CenterVertically) {
                        Text(if (safetyUnlocked) "安全鎖已解除" else "安全鎖定", color = Color.White)
                        Switch(
                            checked = safetyUnlocked,
                            onCheckedChange = {
                                haptics.crispClick()
                                safetyUnlocked = if (it) vm.setControlEnabled(true) else {
                                    vm.setControlEnabled(false)
                                    false
                                }
                            },
                        )
                    }
                    SafetyButton("RTL", Color(0xFFF0A830), safetyUnlocked, haptics::crispClick) {
                        vm.sendSafetyCommand(SafetyCommand.RTL)
                    }
                    SafetyButton("垂直降落", Color(0xFFF07830), safetyUnlocked, haptics::crispClick) {
                        vm.sendSafetyCommand(SafetyCommand.LAND)
                    }
                    SafetyButton("緊急停槳", Color(0xFFC62828), safetyUnlocked, haptics::crispClick) {
                        vm.sendSafetyCommand(SafetyCommand.EMERGENCY)
                    }
                }
                Column(Modifier.fillMaxWidth().weight(0.28f).padding(horizontal = 12.dp)) {
                    Text("MAVLink / 系統訊息", color = Color.LightGray, style = MaterialTheme.typography.labelMedium)
                    LazyColumn(Modifier.fillMaxWidth().weight(1f)) {
                        if (messages.isEmpty()) item { Text("訊息等待中…", color = Color.Gray) }
                        items(messages) {
                            val color = when (it.severity) {
                                Severity.ERROR, Severity.CRITICAL -> Color(0xFFFF8A80)
                                Severity.WARNING -> Color(0xFFFFD180)
                                Severity.INFO -> Color.White
                            }
                            Text(
                                "${messageTimeFormat.format(Date(it.timestampMs))} ${it.severity}: ${it.text}",
                                color = color,
                                style = MaterialTheme.typography.bodySmall,
                            )
                        }
                    }
                }
            }
        }
        if (settingsOpen) {
            DeviceSettingsDialog(
                initial = deviceConfig,
                haptics = haptics,
                onDismiss = { settingsOpen = false },
                onSave = {
                    vm.saveDeviceConfig(it)
                    settingsOpen = false
                },
            )
        }
    }
}

@Composable
private fun TelemetryBar(value: Telemetry, onSettings: () -> Unit) {
    Row(
        Modifier.fillMaxWidth().background(Color(0xFF061018)).padding(8.dp),
        horizontalArrangement = Arrangement.spacedBy(14.dp, Alignment.CenterHorizontally),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        listOf(
            "模式 ${value.flightMode}", "GPS ${value.gpsSatellites}", "電池 ${value.batteryPercent}%",
            "高度 %.1fm".format(value.altitudeMeters), "速度 %.1fm/s".format(value.speedMetersPerSecond),
            "延遲 ${value.latencyMs}ms",
        ).forEach { Text(it, color = Color.White) }
        Button(onClick = onSettings) { Text("設定") }
    }
}

@Composable
private fun DeviceSettingsDialog(
    initial: DeviceConfig,
    haptics: HapticController,
    onDismiss: () -> Unit,
    onSave: (DeviceConfig) -> Unit,
) {
    var ssid by remember(initial) { mutableStateOf(initial.wifiSsid) }
    var password by remember(initial) { mutableStateOf(initial.wifiPassword) }
    var telemetryEnabled by remember(initial) { mutableStateOf(initial.telemetryEnabled) }
    var altitudeText by remember(initial) { mutableStateOf(initial.maxAltitudeMeters.toString()) }
    var videoEnabled by remember(initial) { mutableStateOf(initial.videoEnabled) }
    var arucoLandingEnabled by remember(initial) { mutableStateOf(initial.arucoLandingEnabled) }
    val altitude = altitudeText.toFloatOrNull()
    val passwordInvalid = password.isNotEmpty() && password.length < 8
    val altitudeInvalid = altitude == null || altitude !in 10f..500f
    val valid = ssid.isNotBlank() && !passwordInvalid && !altitudeInvalid
    val preview = initial.copy(
        wifiSsid = ssid,
        wifiPassword = password,
        telemetryEnabled = telemetryEnabled,
        maxAltitudeMeters = altitude ?: initial.maxAltitudeMeters,
        videoEnabled = videoEnabled,
        arucoLandingEnabled = arucoLandingEnabled && videoEnabled,
    ).toJson(maskPassword = true)

    AlertDialog(
        modifier = Modifier.widthIn(max = 720.dp),
        onDismissRequest = {
            haptics.crispClick()
            onDismiss()
        },
        title = { Text("ESP32 設定 JSON") },
        text = {
            Column(
                Modifier.verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                OutlinedTextField(
                    value = ssid,
                    onValueChange = { ssid = it },
                    label = { Text("Wi-Fi 名稱（SSID）") },
                    singleLine = true,
                    isError = ssid.isBlank(),
                )
                OutlinedTextField(
                    value = password,
                    onValueChange = { password = it },
                    label = { Text("Wi-Fi 密碼") },
                    singleLine = true,
                    visualTransformation = PasswordVisualTransformation(),
                    isError = passwordInvalid,
                    supportingText = {
                        if (passwordInvalid) Text("密碼留空或至少 8 個字元")
                    },
                )
                SettingSwitch("飛控數傳", telemetryEnabled) {
                    haptics.crispClick()
                    telemetryEnabled = it
                }
                OutlinedTextField(
                    value = altitudeText,
                    onValueChange = { altitudeText = it },
                    label = { Text("最高飛行高度（公尺，10–500）") },
                    singleLine = true,
                    isError = altitudeInvalid,
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                )
                Text("起飛前必須確認手機限高、飛控高度圍籬與 RTL 高度均設定成功")
                SettingSwitch("影像串流", videoEnabled) {
                    haptics.crispClick()
                    videoEnabled = it
                    if (!it) arucoLandingEnabled = false
                }
                SettingSwitch(
                    label = "AprilTag 16h5 ID 27／ArUco 降落",
                    checked = arucoLandingEnabled,
                    enabled = videoEnabled,
                ) {
                    haptics.crispClick()
                    arucoLandingEnabled = it
                }
                Text("JSON 預覽（密碼已遮蔽）")
                Text(preview, fontFamily = FontFamily.Monospace, style = MaterialTheme.typography.bodySmall)
            }
        },
        confirmButton = {
            Button(
                enabled = valid,
                onClick = {
                    haptics.crispClick()
                    onSave(
                        DeviceConfig(
                            wifiSsid = ssid.trim(),
                            wifiPassword = password,
                            telemetryEnabled = telemetryEnabled,
                            maxAltitudeMeters = altitude!!,
                            videoEnabled = videoEnabled,
                            arucoLandingEnabled = arucoLandingEnabled && videoEnabled,
                        ),
                    )
                },
            ) { Text("儲存 JSON") }
        },
        dismissButton = {
            TextButton(onClick = {
                haptics.crispClick()
                onDismiss()
            }) { Text("取消") }
        },
    )
}

@Composable
private fun SettingSwitch(
    label: String,
    checked: Boolean,
    enabled: Boolean = true,
    onCheckedChange: (Boolean) -> Unit,
) {
    Row(
        Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text(label, color = if (enabled) Color.Unspecified else Color.Gray)
        Switch(checked = checked, enabled = enabled, onCheckedChange = onCheckedChange)
    }
}

@Composable
private fun SafetyButton(
    label: String,
    color: Color,
    unlocked: Boolean,
    onTapHaptic: () -> Unit,
    onConfirmed: () -> Unit,
) {
    var taps by remember(unlocked) { mutableIntStateOf(0) }
    var deadlineMs by remember(unlocked) { mutableStateOf(0L) }
    LaunchedEffect(deadlineMs) {
        if (deadlineMs > 0L) {
            delay(2_000L)
            if (android.os.SystemClock.elapsedRealtime() >= deadlineMs) {
                taps = 0
                deadlineMs = 0L
            }
        }
    }
    Button(
        enabled = unlocked,
        onClick = {
            onTapHaptic()
            val now = android.os.SystemClock.elapsedRealtime()
            taps = if (now <= deadlineMs) taps + 1 else 1
            deadlineMs = now + 2_000L
            if (taps >= 4) {
                taps = 0
                deadlineMs = 0L
                onConfirmed()
            }
        },
        colors = ButtonDefaults.buttonColors(containerColor = color),
    ) {
        Text(if (taps == 0) label else "$label  $taps/4")
    }
}
