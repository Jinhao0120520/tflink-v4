package tw.taiwanfly.tflink.ui.settings

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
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
import tw.taiwanfly.tflink.data.ConnectionConfig
import tw.taiwanfly.tflink.data.PreferredControlTransport
import tw.taiwanfly.tflink.domain.aircraft.AircraftProfiles

@Composable
fun SettingsScreen(
    config: ConnectionConfig,
    isDemoMode: Boolean,
    onToggleDemoMode: (Boolean) -> Unit,
    onSelectTransport: (PreferredControlTransport) -> Unit = {},
    onToggleRightStickVectorMode: (Boolean) -> Unit = {},
    onToggleArucoEnabled: (Boolean) -> Unit = {},
    onResetEmergencyLock: () -> Unit,
    onClose: () -> Unit,
    modifier: Modifier = Modifier
) {
    val profile = AircraftProfiles.PROFILE_4OO
    Column(
        modifier = modifier
            .fillMaxWidth()
            .verticalScroll(rememberScrollState())
            .background(Color(0xFF1B2631), RoundedCornerShape(8.dp))
            .padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(6.dp)
    ) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically
        ) {
            Text(
                text = "TFLink V4.0 設定與 4oo 機型校準摘要",
                color = Color(0xFF80DEEA),
                fontSize = 14.sp,
                fontWeight = FontWeight.Bold
            )
            Button(
                onClick = onClose,
                modifier = Modifier.height(34.dp),
                contentPadding = PaddingValues(horizontal = 14.dp, vertical = 2.dp),
                colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF455A64), contentColor = Color.White)
            ) {
                Text("關閉", fontSize = 12.sp, fontWeight = FontWeight.Bold)
            }
        }

        Text(
            text = "機型: ${profile.id} | RC1=${profile.rc1.trim} RC2=${profile.rc2.trim} RC3_MIN=${profile.rc3.min} CENTER=${profile.throttleCenterUs} RC4=${profile.rc4.trim}",
            color = Color(0xFFE0E0E0),
            fontSize = 11.sp
        )
        Text(
            text = "安全狀態: FS_GCS_ENABLE=${profile.fsGcsEnable} (未啟用自動返航) | ARMING_CHECK=${profile.armingCheck} | BATT_FS=${profile.battFsLowAct}/${profile.battFsCrtAct}",
            color = Color(0xFFFFAB91),
            fontSize = 11.sp
        )
        Text(
            text = "連線狀態: ${if (isDemoMode) "自動偵測中 (等待 S3 封包...)" else "已自動抓取 S3 (${config.airWifiHost})"} | 遙測接收: UDP 17302 | 影像接收: UDP 17303 | 控制發送: UDP 17301",
            color = if (isDemoMode) Color(0xFFFFCC80) else Color(0xFF81C784),
            fontSize = 11.sp,
            fontWeight = FontWeight.SemiBold
        )

        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Button(
                onClick = { onSelectTransport(PreferredControlTransport.WIFI_UDP) },
                modifier = Modifier.height(36.dp),
                contentPadding = PaddingValues(horizontal = 12.dp, vertical = 2.dp),
                colors = ButtonDefaults.buttonColors(
                    containerColor = if (config.preferredTransport == PreferredControlTransport.WIFI_UDP) Color(0xFF00897B) else Color(0xFF37474F),
                    contentColor = Color.White
                )
            ) {
                Text("Wi-Fi UDP", fontSize = 11.sp, fontWeight = FontWeight.SemiBold)
            }
            Button(
                onClick = { onSelectTransport(PreferredControlTransport.USB_ESPNOW) },
                modifier = Modifier.height(36.dp),
                contentPadding = PaddingValues(horizontal = 12.dp, vertical = 2.dp),
                colors = ButtonDefaults.buttonColors(
                    containerColor = if (config.preferredTransport == PreferredControlTransport.USB_ESPNOW) Color(0xFF00897B) else Color(0xFF37474F),
                    contentColor = Color.White
                )
            ) {
                Text("USB ESP-NOW", fontSize = 11.sp, fontWeight = FontWeight.SemiBold)
            }
            Button(
                onClick = { onSelectTransport(PreferredControlTransport.SITL_MOCK) },
                modifier = Modifier.height(36.dp),
                contentPadding = PaddingValues(horizontal = 12.dp, vertical = 2.dp),
                colors = ButtonDefaults.buttonColors(
                    containerColor = if (config.preferredTransport == PreferredControlTransport.SITL_MOCK) Color(0xFF00897B) else Color(0xFF37474F),
                    contentColor = Color.White
                )
            ) {
                Text("SITL 模擬器", fontSize = 11.sp, fontWeight = FontWeight.SemiBold)
            }
        }

        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Button(
                onClick = { onToggleDemoMode(!isDemoMode) },
                modifier = Modifier.height(36.dp),
                contentPadding = PaddingValues(horizontal = 12.dp, vertical = 2.dp),
                colors = ButtonDefaults.buttonColors(
                    containerColor = if (isDemoMode) Color(0xFF8D6E63) else Color(0xFF1565C0),
                    contentColor = Color.White
                )
            ) {
                Text(if (isDemoMode) "切換至實機/SITL 連線" else "切換至 DEMO 離線預覽", fontSize = 11.sp, fontWeight = FontWeight.SemiBold)
            }
            Button(
                onClick = { onToggleRightStickVectorMode(!config.rightStickVectorMode) },
                modifier = Modifier.height(36.dp),
                contentPadding = PaddingValues(horizontal = 12.dp, vertical = 2.dp),
                colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF283593), contentColor = Color.White)
            ) {
                Text(if (config.rightStickVectorMode) "右搖桿: 雙軸向量" else "右搖桿: 單軸鎖定", fontSize = 11.sp, fontWeight = FontWeight.SemiBold)
            }
            Button(
                onClick = { onToggleArucoEnabled(!config.arucoEnabled) },
                modifier = Modifier.height(36.dp),
                contentPadding = PaddingValues(horizontal = 12.dp, vertical = 2.dp),
                colors = ButtonDefaults.buttonColors(
                    containerColor = if (config.arucoEnabled) Color(0xFF2E7D32) else Color(0xFF455A64),
                    contentColor = Color.White
                )
            ) {
                Text(if (config.arucoEnabled) "ArUco: 開啟" else "ArUco: 關閉", fontSize = 11.sp, fontWeight = FontWeight.SemiBold)
            }
            Button(
                onClick = onResetEmergencyLock,
                modifier = Modifier.height(36.dp),
                contentPadding = PaddingValues(horizontal = 12.dp, vertical = 2.dp),
                colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFC62828), contentColor = Color.White)
            ) {
                Text("重置緊急鎖定", fontSize = 11.sp, fontWeight = FontWeight.SemiBold)
            }
        }
    }
}
