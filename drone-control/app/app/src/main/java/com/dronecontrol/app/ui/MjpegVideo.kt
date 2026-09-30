package com.dronecontrol.app.ui

import android.content.Intent
import android.content.pm.PackageManager
import android.net.Uri
import android.os.Build
import android.provider.Settings
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.graphics.graphicsLayer
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.unit.dp
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.compose.LocalLifecycleOwner
import androidx.lifecycle.repeatOnLifecycle
import com.dronecontrol.app.data.MjpegStream
import com.dronecontrol.app.data.VideoFrame
import com.dronecontrol.app.model.Severity
import com.dronecontrol.app.model.StatusMessage

private const val LOCAL_NETWORK_PERMISSION = "android.permission.ACCESS_LOCAL_NETWORK"

@Composable
fun MjpegVideo(
    host: String,
    arucoEnabled: Boolean,
    modifier: Modifier = Modifier,
    onTapHaptic: () -> Unit,
    onMessage: (StatusMessage) -> Unit,
) {
    val context = LocalContext.current
    val lifecycle = LocalLifecycleOwner.current.lifecycle
    val stream = remember(context, host, arucoEnabled) {
        MjpegStream(context.applicationContext, host, arucoEnabled)
    }
    var frame by remember { mutableStateOf(VideoFrame()) }
    val reportMessage by rememberUpdatedState(onMessage)
    fun permissionGranted() = Build.VERSION.SDK_INT < 37 ||
        context.checkSelfPermission(LOCAL_NETWORK_PERMISSION) == PackageManager.PERMISSION_GRANTED
    var allowed by remember { mutableStateOf(permissionGranted()) }
    val requestPermission = rememberLauncherForActivityResult(ActivityResultContracts.RequestPermission()) {
        allowed = it
    }
    LaunchedEffect(Unit) {
        reportMessage(StatusMessage(Severity.INFO, "[影像] 目標 ESP32-S3：$host；測試前請關閉瀏覽器串流分頁"))
        if (!allowed) requestPermission.launch(LOCAL_NETWORK_PERMISSION)
    }
    DisposableEffect(lifecycle) {
        val observer = LifecycleEventObserver { _, event ->
            if (event == Lifecycle.Event.ON_START) allowed = permissionGranted()
            if (event == Lifecycle.Event.ON_STOP) frame = VideoFrame(message = "影像已暫停")
        }
        lifecycle.addObserver(observer)
        onDispose { lifecycle.removeObserver(observer) }
    }
    LaunchedEffect(stream, lifecycle, allowed) {
        if (allowed) {
            lifecycle.repeatOnLifecycle(Lifecycle.State.STARTED) {
                stream.frames().collect {
                    frame = it
                    it.event?.let(reportMessage)
                }
            }
        } else {
            frame = VideoFrame(message = "影像未連線")
            reportMessage(StatusMessage(Severity.ERROR, "[權限] 需要允許區域網路／附近裝置，才能顯示相機影像"))
        }
    }
    Box(modifier.background(Color.Black)) {
        frame.bitmap?.let { bitmap ->
            Image(
                bitmap.asImageBitmap(),
                contentDescription = "OV3660 即時相機影像",
                modifier = Modifier.fillMaxSize().graphicsLayer {
                    scaleX = -1f
                    rotationZ = 180f
                },
                contentScale = ContentScale.Fit,
            )
        }
        Column(
            Modifier.align(Alignment.TopCenter).background(Color(0xB0000000)).padding(horizontal = 8.dp),
            horizontalAlignment = Alignment.CenterHorizontally,
        ) {
            Text(frame.message, color = Color.White)
            if (frame.bitmap == null) {
                Row {
                    TextButton(onClick = {
                        onTapHaptic()
                        context.startActivity(Intent(Settings.ACTION_WIFI_SETTINGS))
                    }) { Text("Wi-Fi 設定") }
                    if (!allowed) {
                        TextButton(onClick = {
                            onTapHaptic()
                            requestPermission.launch(LOCAL_NETWORK_PERMISSION)
                        }) { Text("允許區域網路") }
                    }
                }
                TextButton(onClick = {
                    onTapHaptic()
                    context.startActivity(Intent(Settings.ACTION_APPLICATION_DETAILS_SETTINGS).apply {
                        data = Uri.parse("package:${context.packageName}")
                    })
                }) { Text("App 權限設定") }
            }
        }
    }
}

