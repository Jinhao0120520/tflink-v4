package tw.taiwanfly.tflink.ui.components

import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import tw.taiwanfly.tflink.data.TelemetrySnapshot
import tw.taiwanfly.tflink.domain.flight.FlightPhase

/**
 * Top single-row telemetry bar (§0.1, §4.1):
 * Mode | 高度 | Speed | Vbat | GPS數量 | 資料速度 | 延遲 (Age) | 設定 ⚙
 * Strictly single-line (height 34.dp, softWrap = false) so it never wraps vertically on any screen width.
 */
@Composable
fun TelemetryBar(
    telemetry: TelemetrySnapshot,
    phase: FlightPhase,
    onSettingsClick: () -> Unit,
    modifier: Modifier = Modifier
) {
    val stale = telemetry.isStale
    val valueColor = if (stale) Color(0xFF9E9E9E) else Color(0xFFE0F7FA)

    Row(
        modifier = modifier
            .fillMaxWidth()
            .height(34.dp)
            .background(Color(0xFF101820), RoundedCornerShape(4.dp))
            .padding(horizontal = 8.dp),
        verticalAlignment = Alignment.CenterVertically
    ) {
        Row(
            modifier = Modifier
                .weight(1f)
                .horizontalScroll(rememberScrollState()),
            horizontalArrangement = Arrangement.spacedBy(12.dp),
            verticalAlignment = Alignment.CenterVertically
        ) {
            if (telemetry.isDemoMode) {
                Text(
                    text = "DEMO 模擬",
                    color = Color(0xFFFFD54F),
                    fontSize = 11.sp,
                    fontWeight = FontWeight.Bold,
                    maxLines = 1,
                    softWrap = false,
                    modifier = Modifier
                        .background(Color(0xFF3E2723), RoundedCornerShape(4.dp))
                        .padding(horizontal = 5.dp, vertical = 1.dp)
                )
            }

            val modeText = if (stale) "--" else telemetry.mode.name
            TelemetryItem(label = "Mode", value = "$modeText (${phase.name})", valueColor = valueColor)

            val altText = if (stale || telemetry.relativeAltitudeMeters == null) "--" else "%.1f m".format(telemetry.relativeAltitudeMeters)
            TelemetryItem(label = "高度", value = altText, valueColor = valueColor)

            val spdText = if (stale || telemetry.groundSpeedMetersPerSec == null) "--" else "%.1f m/s".format(telemetry.groundSpeedMetersPerSec)
            TelemetryItem(label = "Speed", value = spdText, valueColor = valueColor)

            val vbatText = if (stale || telemetry.batteryVoltageVolts == null) "--" else "%.1f V".format(telemetry.batteryVoltageVolts)
            TelemetryItem(label = "Vbat", value = vbatText, valueColor = valueColor)

            val gpsText = if (stale || telemetry.gpsSatellitesVisible == null) "--" else "${telemetry.gpsSatellitesVisible}"
            TelemetryItem(label = "GPS", value = gpsText, valueColor = valueColor)

            val rateText = "${telemetry.dataRateBytesPerSec} B/s"
            TelemetryItem(label = "資料速度", value = rateText, valueColor = valueColor)

            val ageText = telemetry.telemetryAgeMs?.let { "Age ${it}ms" } ?: "--"
            TelemetryItem(label = "延遲", value = ageText, valueColor = valueColor)
        }

        Spacer(modifier = Modifier.width(8.dp))

        Text(
            text = "設定 ⚙",
            color = Color(0xFF80DEEA),
            fontSize = 12.sp,
            fontWeight = FontWeight.Bold,
            maxLines = 1,
            softWrap = false,
            modifier = Modifier
                .background(Color(0xFF1E2D3D), RoundedCornerShape(4.dp))
                .clickable { onSettingsClick() }
                .padding(horizontal = 8.dp, vertical = 3.dp)
        )
    }
}

@Composable
private fun TelemetryItem(label: String, value: String, valueColor: Color) {
    Row(verticalAlignment = Alignment.CenterVertically) {
        Text(text = "$label: ", color = Color(0xFF90A4AE), fontSize = 11.sp, maxLines = 1, softWrap = false)
        Text(text = value, color = valueColor, fontSize = 11.sp, fontWeight = FontWeight.SemiBold, maxLines = 1, softWrap = false)
    }
}
