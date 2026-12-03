package tw.taiwanfly.tflink

import android.app.Application
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.viewModels
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import tw.taiwanfly.tflink.ui.flight.FlightScreen
import tw.taiwanfly.tflink.ui.flight.FlightUiAction
import tw.taiwanfly.tflink.ui.flight.FlightViewModel
import tw.taiwanfly.tflink.vision.OpenCvRuntime

class TFLinkApplication : Application() {
    override fun onCreate() {
        super.onCreate()
        appContext = applicationContext
        OpenCvRuntime.ensureInitialized()
        acquireMulticastLock()
    }

    private fun acquireMulticastLock() {
        runCatching {
            val wm = getSystemService(android.content.Context.WIFI_SERVICE) as? android.net.wifi.WifiManager
            multicastLock = wm?.createMulticastLock("tflink_broadcast_rx")?.apply {
                setReferenceCounted(true)
                acquire()
            }
        }
    }

    companion object {
        @Volatile
        var appContext: android.content.Context? = null
            private set

        @Volatile
        private var multicastLock: android.net.wifi.WifiManager.MulticastLock? = null

        fun findActiveWifiNetwork(): android.net.Network? {
            val ctx = appContext ?: return null
            return runCatching {
                val cm = ctx.getSystemService(android.content.Context.CONNECTIVITY_SERVICE) as? android.net.ConnectivityManager
                    ?: return null
                cm.allNetworks.firstOrNull { net ->
                    val caps = cm.getNetworkCapabilities(net)
                    caps != null && caps.hasTransport(android.net.NetworkCapabilities.TRANSPORT_WIFI)
                }
            }.getOrNull()
        }
    }
}

class MainActivity : ComponentActivity() {
    private val viewModel: FlightViewModel by viewModels { FlightViewModel.Factory }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        viewModel.startBackgroundLoops()
        setContent {
            MaterialTheme(colorScheme = darkColorScheme()) {
                val state by viewModel.uiState.collectAsState()
                FlightScreen(
                    uiState = state,
                    onAction = viewModel::onAction
                )
            }
        }
    }

    override fun onPause() {
        viewModel.onAction(FlightUiAction.OnActivityPaused)
        super.onPause()
    }
}
