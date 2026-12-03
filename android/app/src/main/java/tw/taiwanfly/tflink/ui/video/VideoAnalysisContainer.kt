package tw.taiwanfly.tflink.ui.video

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import tw.taiwanfly.tflink.diagnostics.FrameCounterSnapshot
import tw.taiwanfly.tflink.video.DecodedVideoFrame
import tw.taiwanfly.tflink.vision.MarkerObservation
import tw.taiwanfly.tflink.vision.OverlayCoordinateTransformer
import tw.taiwanfly.tflink.vision.ViewportScaleMode
import tw.taiwanfly.tflink.vision.VisionStateSnapshot

/**
 * Center 55% VideoAnalysisContainer (§15.1, P02, P07, P08):
 * Contains three layers:
 * 1. VideoSurface (OV3660 JPEG frame display / placeholder)
 * 2. ArucoOverlay (2D marker 4-corner polygon + center crosshair using OverlayCoordinateTransformer)
 * 3. VisionStatusBar (Video FPS, ArUco FPS, marker IDs, age/stale, OpenCV status)
 */
@Composable
fun VideoAnalysisContainer(
    latestFrame: DecodedVideoFrame?,
    vision: VisionStateSnapshot,
    frameCounters: FrameCounterSnapshot,
    camStatusMessage: String? = null,
    scaleMode: ViewportScaleMode = ViewportScaleMode.FIT,
    rotationDegrees: Int = 0,
    mirrorHorizontal: Boolean = false,
    modifier: Modifier = Modifier
) {
    Box(
        modifier = modifier
            .fillMaxSize()
            .background(Color(0xFF080D12), RoundedCornerShape(6.dp)),
        contentAlignment = Alignment.Center
    ) {
        VideoSurface(
            latestFrame = latestFrame,
            frameCounters = frameCounters,
            camStatusMessage = camStatusMessage
        )
        ArucoOverlay(
            markers = if (vision.isStale) emptyList() else vision.activeMarkers,
            scaleMode = scaleMode,
            rotationDegrees = rotationDegrees,
            mirrorHorizontal = mirrorHorizontal
        )
        if (!vision.isStale && vision.activeMarkers.isNotEmpty()) {
            val idsText = vision.activeMarkers.joinToString("  ") {
                val poseStr = it.pose3d?.let { p -> " ${"%.2f".format(p.tvecMeters[2])}m" } ?: ""
                "#${it.id}$poseStr"
            }
            Text(
                text = idsText,
                color = Color(0xFF00E676),
                fontSize = 10.sp,
                fontWeight = FontWeight.Bold,
                modifier = Modifier
                    .align(Alignment.BottomStart)
                    .padding(6.dp)
            )
        }
        if (latestFrame != null) {
            Text(
                text = "${latestFrame.width}x${latestFrame.height} | ${"%.1f".format(frameCounters.videoFps)} FPS | #${latestFrame.frameId}",
                color = Color(0xAA80DEEA),
                fontSize = 10.sp,
                fontWeight = FontWeight.Medium,
                modifier = Modifier
                    .align(Alignment.TopEnd)
                    .padding(6.dp)
            )
        }
    }
}

@Composable
fun VideoSurface(
    latestFrame: DecodedVideoFrame?,
    frameCounters: FrameCounterSnapshot = FrameCounterSnapshot(),
    camStatusMessage: String? = null,
    modifier: Modifier = Modifier
) {
    Box(
        modifier = modifier.fillMaxSize(),
        contentAlignment = Alignment.Center
    ) {
        if (latestFrame == null) {
            Canvas(modifier = Modifier.fillMaxSize()) {
                val cx = size.width / 2f
                val cy = size.height / 2f
                val arm = 14f
                drawLine(Color(0xFF263238), Offset(cx - arm, cy), Offset(cx + arm, cy), strokeWidth = 1.5f)
                drawLine(Color(0xFF263238), Offset(cx, cy - arm), Offset(cx, cy + arm), strokeWidth = 1.5f)
                drawCircle(Color(0xFF1C2B36), radius = 28f, center = Offset(cx, cy), style = Stroke(width = 1.5f))
            }
            Column(
                horizontalAlignment = Alignment.CenterHorizontally,
                verticalArrangement = Arrangement.Center,
                modifier = Modifier.padding(16.dp)
            ) {
                Text(
                    text = "相機影像待命中 (UDP 17303)",
                    color = Color(0xFF90A4AE),
                    fontSize = 13.sp,
                    fontWeight = FontWeight.SemiBold
                )
                val statusText = if (frameCounters.rxVideoChunks == 0L) {
                    "尚未收到影像封包 (請確認鏡頭排線或 S3 Wi-Fi 連線)"
                } else {
                    "接收中: ${frameCounters.rxVideoChunks} 片段 | 已組裝: ${frameCounters.assembledJpegFrames} 影格 (逾時: ${frameCounters.droppedIncompleteFrames})"
                }
                Text(
                    text = statusText,
                    color = if (frameCounters.rxVideoChunks == 0L) Color(0xFF78909C) else Color(0xFF80CBC4),
                    fontSize = 11.sp,
                    modifier = Modifier.padding(top = 4.dp)
                )
                if (camStatusMessage != null) {
                    val isOk = camStatusMessage.contains("OK")
                    Text(
                        text = "[$camStatusMessage]",
                        color = if (isOk) Color(0xFF00E676) else Color(0xFFFFB74D),
                        fontSize = 11.sp,
                        fontWeight = FontWeight.Bold,
                        modifier = Modifier.padding(top = 4.dp)
                    )
                }
            }
        } else {
            val bitmap = androidx.compose.runtime.remember(latestFrame.frameId) {
                runCatching {
                    android.graphics.BitmapFactory.decodeByteArray(
                        latestFrame.jpegBytes,
                        0,
                        latestFrame.jpegBytes.size
                    )
                }.getOrNull()
            }
            if (bitmap != null) {
                androidx.compose.foundation.Image(
                    bitmap = bitmap.asImageBitmap(),
                    contentDescription = null,
                    contentScale = androidx.compose.ui.layout.ContentScale.Fit,
                    modifier = Modifier.fillMaxSize()
                )
            }
        }
    }
}

@Composable
fun ArucoOverlay(
    markers: List<MarkerObservation>,
    scaleMode: ViewportScaleMode,
    rotationDegrees: Int,
    mirrorHorizontal: Boolean,
    modifier: Modifier = Modifier
) {
    Canvas(modifier = modifier.fillMaxSize()) {
        val vw = size.width
        val vh = size.height
        if (vw <= 1f || vh <= 1f) return@Canvas

        for (m in markers) {
            if (!m.valid || m.corners.size != 4) continue
            val mappedCorners = m.corners.map { pt ->
                OverlayCoordinateTransformer.transformPoint(
                    point = pt,
                    imageWidth = m.imageWidth,
                    imageHeight = m.imageHeight,
                    viewWidth = vw,
                    viewHeight = vh,
                    scaleMode = scaleMode,
                    rotationDegrees = rotationDegrees,
                    mirrorHorizontal = mirrorHorizontal
                )
            }
            val mappedCenter = OverlayCoordinateTransformer.transformPoint(
                point = m.center,
                imageWidth = m.imageWidth,
                imageHeight = m.imageHeight,
                viewWidth = vw,
                viewHeight = vh,
                scaleMode = scaleMode,
                rotationDegrees = rotationDegrees,
                mirrorHorizontal = mirrorHorizontal
            )

            val path = Path().apply {
                moveTo(mappedCorners[0].x, mappedCorners[0].y)
                lineTo(mappedCorners[1].x, mappedCorners[1].y)
                lineTo(mappedCorners[2].x, mappedCorners[2].y)
                lineTo(mappedCorners[3].x, mappedCorners[3].y)
                close()
            }
            drawPath(path = path, color = Color(0xFF00E676), style = Stroke(width = 3f))
            drawCircle(
                color = Color(0xFFFFEA00),
                radius = 5f,
                center = Offset(mappedCenter.x, mappedCenter.y)
            )
        }
    }
}

@Composable
fun VisionStatusBar(
    vision: VisionStateSnapshot,
    frameCounters: FrameCounterSnapshot,
    modifier: Modifier = Modifier
) {
    Row(
        modifier = modifier
            .fillMaxWidth()
            .background(Color(0xFF141E28))
            .padding(horizontal = 8.dp, vertical = 4.dp),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically
    ) {
        val cvStatus = if (vision.openCvReady) "OpenCV: OK" else "OpenCV: N/A"
        Text(text = cvStatus, color = Color(0xFF80DEEA), fontSize = 10.sp, fontWeight = FontWeight.SemiBold)

        Text(
            text = "Vid: ${"%.1f".format(frameCounters.videoFps)} fps | ArUco: ${"%.1f".format(frameCounters.arucoFps)} fps",
            color = Color(0xFFCFD8DC),
            fontSize = 10.sp
        )

        val idsText = if (vision.isStale || vision.activeMarkers.isEmpty()) {
            "Marker: None"
        } else {
            "Marker ID: " + vision.activeMarkers.joinToString(",") {
                val poseStr = it.pose3d?.let { p -> " (z=${"%.2f".format(p.tvecMeters[2])}m)" } ?: " (2D px)"
                "#${it.id}$poseStr"
            }
        }
        Text(
            text = vision.errorBanner ?: idsText,
            color = if (vision.errorBanner != null) Color(0xFFFF8A80) else Color(0xFFA5D6A7),
            fontSize = 10.sp
        )
    }
}
