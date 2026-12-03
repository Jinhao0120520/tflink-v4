package tw.taiwanfly.tflink.ui.flight

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.WindowInsets
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawing
import androidx.compose.foundation.layout.windowInsetsPadding
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.unit.dp
import tw.taiwanfly.tflink.ui.components.FlightActionBar
import tw.taiwanfly.tflink.ui.components.LeftJoystick
import tw.taiwanfly.tflink.ui.components.MessagePanel
import tw.taiwanfly.tflink.ui.components.RightJoystick
import tw.taiwanfly.tflink.ui.components.TelemetryBar
import tw.taiwanfly.tflink.ui.map.DroneMapPanel
import tw.taiwanfly.tflink.ui.settings.SettingsScreen
import tw.taiwanfly.tflink.ui.video.VideoAnalysisContainer

/**
 * Main landscape FlightScreen strictly matching §0.1 and §4.1 layout:
 * - Top: TelemetryBar (Mode | 高度 | Speed | Vbat | GPS數量 | 資料速度 | 延遲 | 設定)
 * - Middle: 20% MessagePanel | 55% VideoAnalysisContainer | 25% DroneMapPanel
 * - Bottom: LeftJoystick | LAND / 停機 (4-tap) / ARM | RightJoystick
 */
@Composable
fun FlightScreen(
    uiState: FlightUiState,
    onAction: (FlightUiAction) -> Unit,
    modifier: Modifier = Modifier
) {
    Box(
        modifier = modifier
            .fillMaxSize()
            .background(Color(0xFF0A0F14))
            .windowInsetsPadding(WindowInsets.safeDrawing)
    ) {
        Column(
            modifier = Modifier
                .fillMaxSize()
                .padding(4.dp),
            verticalArrangement = Arrangement.spacedBy(4.dp)
        ) {
            TelemetryBar(
                telemetry = uiState.telemetry,
                phase = uiState.phase,
                onSettingsClick = { onAction(FlightUiAction.ToggleSettingsModal) }
            )

            Row(
                modifier = Modifier
                    .weight(1f)
                    .fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                // Left column: Auto-scrolling MessagePanel (top) + Full-area LeftJoystick (bottom)
                Column(
                    modifier = Modifier
                        .weight(0.23f)
                        .fillMaxSize(),
                    verticalArrangement = Arrangement.spacedBy(4.dp),
                    horizontalAlignment = Alignment.CenterHorizontally
                ) {
                    MessagePanel(
                        logs = uiState.logs,
                        statusBanner = uiState.statusBanner,
                        modifier = Modifier
                            .weight(0.44f)
                            .fillMaxWidth()
                    )

                    LeftJoystick(
                        state = uiState.joysticks.left,
                        centerLatched = uiState.centerLatched,
                        throttleUs = uiState.rcFrame.throttleUs,
                        yawUs = uiState.rcFrame.yawUs,
                        onDown = { id, nx, ny -> onAction(FlightUiAction.LeftTouchDown(id, nx, ny)) },
                        onMove = { id, nx, ny -> onAction(FlightUiAction.LeftTouchMove(id, nx, ny)) },
                        onUpOrCancel = { id -> onAction(FlightUiAction.LeftTouchUpOrCancel(id)) },
                        modifier = Modifier
                            .weight(0.56f)
                            .fillMaxWidth()
                    )
                }

                // Center column: VideoAnalysisContainer extends all the way down to FlightActionBar
                Column(
                    modifier = Modifier
                        .weight(0.54f)
                        .fillMaxSize(),
                    verticalArrangement = Arrangement.spacedBy(4.dp),
                    horizontalAlignment = Alignment.CenterHorizontally
                ) {
                    val camStatus = uiState.logs.findLast { it.message.startsWith("S3 Cam:") }?.message
                    VideoAnalysisContainer(
                        latestFrame = uiState.latestVideoFrame,
                        vision = uiState.vision,
                        frameCounters = uiState.frameCounters,
                        camStatusMessage = camStatus,
                        modifier = Modifier
                            .weight(1f)
                            .fillMaxWidth()
                    )

                    FlightActionBar(
                        phase = uiState.phase,
                        emergencyTapCount = uiState.emergencyTapCount,
                        emergencyConfirmedByFc = uiState.emergencyConfirmedByFc,
                        onLandClick = { onAction(FlightUiAction.PressLand) },
                        onEmergencyTap = { onAction(FlightUiAction.PressEmergencyStopTap) },
                        onArmClick = { onAction(FlightUiAction.PressArm) },
                        onModeSelect = { mode -> onAction(FlightUiAction.PressMode(mode)) },
                        modifier = Modifier.fillMaxWidth()
                    )
                }

                // Right column: Interactive DroneMapPanel (top) + Full-area RightJoystick (bottom)
                Column(
                    modifier = Modifier
                        .weight(0.23f)
                        .fillMaxSize(),
                    verticalArrangement = Arrangement.spacedBy(4.dp),
                    horizontalAlignment = Alignment.CenterHorizontally
                ) {
                    DroneMapPanel(
                        telemetry = uiState.telemetry,
                        modifier = Modifier
                            .weight(0.44f)
                            .fillMaxWidth()
                    )

                    RightJoystick(
                        state = uiState.joysticks.right,
                        rollUs = uiState.rcFrame.rollUs,
                        pitchUs = uiState.rcFrame.pitchUs,
                        onDown = { id, nx, ny -> onAction(FlightUiAction.RightTouchDown(id, nx, ny)) },
                        onMove = { id, nx, ny -> onAction(FlightUiAction.RightTouchMove(id, nx, ny)) },
                        onUpOrCancel = { id -> onAction(FlightUiAction.RightTouchUpOrCancel(id)) },
                        modifier = Modifier
                            .weight(0.56f)
                            .fillMaxWidth()
                    )
                }
            }
        }

        if (uiState.showSettingsModal) {
            Box(
                modifier = Modifier
                    .fillMaxSize()
                    .background(Color(0xAA000000))
                    .padding(24.dp),
                contentAlignment = Alignment.Center
            ) {
                SettingsScreen(
                    config = uiState.connectionConfig,
                    isDemoMode = uiState.telemetry.isDemoMode,
                    onToggleDemoMode = { onAction(FlightUiAction.ToggleDemoMode(it)) },
                    onSelectTransport = { onAction(FlightUiAction.SelectTransport(it)) },
                    onToggleRightStickVectorMode = { onAction(FlightUiAction.ToggleRightStickVectorMode(it)) },
                    onToggleArucoEnabled = { onAction(FlightUiAction.ToggleArucoEnabled(it)) },
                    onResetEmergencyLock = { onAction(FlightUiAction.ResetEmergencyLock) },
                    onClose = { onAction(FlightUiAction.ToggleSettingsModal) }
                )
            }
        }
    }
}
