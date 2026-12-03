package tw.taiwanfly.tflink.ui.components

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import tw.taiwanfly.tflink.domain.flight.FlightMode
import tw.taiwanfly.tflink.domain.flight.FlightPhase

/**
 * Center bottom flight action bar between left and right joysticks (§0.1, §4.1, §7.1-§7.3):
 * Fixed buttons: LAND | 停機 (4-tap emergency motor kill) | ARM
 * Plus mode selector buttons (STABILIZE / ALT_HOLD / LOITER) for pre-flight and abort-landing go-around.
 */
@Composable
fun FlightActionBar(
    phase: FlightPhase,
    emergencyTapCount: Int,
    emergencyConfirmedByFc: Boolean,
    onLandClick: () -> Unit,
    onEmergencyTap: () -> Unit,
    onArmClick: () -> Unit,
    onModeSelect: (FlightMode) -> Unit,
    modifier: Modifier = Modifier
) {
    Column(
        modifier = modifier
            .padding(horizontal = 4.dp, vertical = 2.dp),
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.spacedBy(6.dp)
    ) {
        Row(
            horizontalArrangement = Arrangement.spacedBy(8.dp),
            verticalAlignment = Alignment.CenterVertically
        ) {
            Button(
                onClick = { onModeSelect(FlightMode.STABILIZE) },
                modifier = Modifier.height(34.dp),
                contentPadding = PaddingValues(horizontal = 12.dp, vertical = 2.dp),
                colors = ButtonDefaults.buttonColors(
                    containerColor = Color(0xFF37474F),
                    contentColor = Color.White
                )
            ) {
                Text("STABILIZE", fontSize = 11.sp, fontWeight = FontWeight.SemiBold, maxLines = 1, softWrap = false)
            }
            Button(
                onClick = { onModeSelect(FlightMode.ALT_HOLD) },
                modifier = Modifier.height(34.dp),
                contentPadding = PaddingValues(horizontal = 12.dp, vertical = 2.dp),
                colors = ButtonDefaults.buttonColors(
                    containerColor = Color(0xFF283593),
                    contentColor = Color.White
                )
            ) {
                Text("ALT_HOLD", fontSize = 11.sp, fontWeight = FontWeight.SemiBold, maxLines = 1, softWrap = false)
            }
            Button(
                onClick = { onModeSelect(FlightMode.LOITER) },
                modifier = Modifier.height(34.dp),
                contentPadding = PaddingValues(horizontal = 12.dp, vertical = 2.dp),
                colors = ButtonDefaults.buttonColors(
                    containerColor = Color(0xFF00695C),
                    contentColor = Color.White
                )
            ) {
                Text("LOITER", fontSize = 11.sp, fontWeight = FontWeight.SemiBold, maxLines = 1, softWrap = false)
            }
        }

        Row(
            horizontalArrangement = Arrangement.spacedBy(10.dp),
            verticalAlignment = Alignment.CenterVertically
        ) {
            Button(
                onClick = onLandClick,
                modifier = Modifier.height(40.dp),
                contentPadding = PaddingValues(horizontal = 16.dp, vertical = 4.dp),
                colors = ButtonDefaults.buttonColors(
                    containerColor = Color(0xFFF57C00),
                    contentColor = Color.White
                )
            ) {
                Text("LAND", fontWeight = FontWeight.Bold, fontSize = 13.sp, maxLines = 1, softWrap = false)
            }

            val stopLabel = when {
                phase == FlightPhase.EMERGENCY_LOCK && emergencyConfirmedByFc -> "停機 (已確認)"
                phase == FlightPhase.EMERGENCY_LOCK -> "停機 (待FC確認)"
                emergencyTapCount in 1..3 -> "停機 (${emergencyTapCount}/4)"
                else -> "停機"
            }
            Button(
                onClick = onEmergencyTap,
                modifier = Modifier.height(40.dp),
                contentPadding = PaddingValues(horizontal = 16.dp, vertical = 4.dp),
                colors = ButtonDefaults.buttonColors(
                    containerColor = Color(0xFFC62828),
                    contentColor = Color.White
                )
            ) {
                Text(stopLabel, fontWeight = FontWeight.ExtraBold, fontSize = 13.sp, color = Color.White, maxLines = 1, softWrap = false)
            }

            val armLabel = when (phase) {
                FlightPhase.ARMING -> "ARM (解鎖中)"
                FlightPhase.ARMED_LOW,
                FlightPhase.CENTER_APPROACH,
                FlightPhase.CENTER_LATCHED,
                FlightPhase.CLIMB_REQUEST,
                FlightPhase.FLYING -> "ARM (已解鎖)"
                else -> "ARM"
            }
            Button(
                onClick = onArmClick,
                modifier = Modifier.height(40.dp),
                contentPadding = PaddingValues(horizontal = 16.dp, vertical = 4.dp),
                colors = ButtonDefaults.buttonColors(
                    containerColor = Color(0xFF2E7D32),
                    contentColor = Color.White
                )
            ) {
                Text(armLabel, fontWeight = FontWeight.Bold, fontSize = 13.sp, maxLines = 1, softWrap = false)
            }
        }
    }
}
