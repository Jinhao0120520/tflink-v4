package tw.taiwanfly.tflink.ui.map

import android.graphics.BitmapFactory
import android.util.LruCache
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectTransformGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableDoubleStateOf
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clipToBounds
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.IntOffset
import androidx.compose.ui.unit.IntSize
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import tw.taiwanfly.tflink.data.TelemetrySnapshot
import java.net.HttpURLConnection
import java.net.URL
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.ln
import kotlin.math.roundToInt
import kotlin.math.tan

/**
 * Web Mercator (EPSG:3857) slippy-map projection utilities for live OpenStreetMap tile rendering.
 */
object WebMercatorProjection {
    const val TILE_SIZE_PX = 256
    const val DEFAULT_ZOOM = 17

    data class TileCoord(
        val zoom: Int,
        val xTile: Int,
        val yTile: Int,
        val fracX: Double,
        val fracY: Double,
        val worldPixelX: Double,
        val worldPixelY: Double
    )

    fun project(latDeg: Double, lonDeg: Double, zoom: Int = DEFAULT_ZOOM): TileCoord {
        val clampedLat = latDeg.coerceIn(-85.05112878, 85.05112878)
        val normLon = ((((lonDeg + 180.0) % 360.0) + 360.0) % 360.0) - 180.0
        val n = (1 shl zoom).toDouble()
        val xDouble = ((normLon + 180.0) / 360.0) * n
        val latRad = clampedLat * PI / 180.0
        val yDouble = (1.0 - ln(tan(latRad) + 1.0 / cos(latRad)) / PI) / 2.0 * n

        val xTile = floor(xDouble).toInt().coerceIn(0, (1 shl zoom) - 1)
        val yTile = floor(yDouble).toInt().coerceIn(0, (1 shl zoom) - 1)
        return TileCoord(
            zoom = zoom,
            xTile = xTile,
            yTile = yTile,
            fracX = xDouble - xTile,
            fracY = yDouble - yTile,
            worldPixelX = xDouble * TILE_SIZE_PX,
            worldPixelY = yDouble * TILE_SIZE_PX
        )
    }

    fun toNormalizedMercator(latDeg: Double, lonDeg: Double): Pair<Double, Double> {
        val clampedLat = latDeg.coerceIn(-85.05112878, 85.05112878)
        val normLon = ((((lonDeg + 180.0) % 360.0) + 360.0) % 360.0) - 180.0
        val x = (normLon + 180.0) / 360.0
        val latRad = clampedLat * PI / 180.0
        val y = (1.0 - ln(tan(latRad) + 1.0 / cos(latRad)) / PI) / 2.0
        return x.coerceIn(0.0, 1.0) to y.coerceIn(0.0, 1.0)
    }

    fun unprojectNormalized(normX: Double, normY: Double): Pair<Double, Double> {
        val wrappedX = ((normX % 1.0) + 1.0) % 1.0
        val clampedY = normY.coerceIn(0.0, 1.0)
        val lonDeg = wrappedX * 360.0 - 180.0
        val latRad = kotlin.math.atan(kotlin.math.sinh(PI * (1.0 - 2.0 * clampedY)))
        val latDeg = (latRad * 180.0 / PI).coerceIn(-85.05112878, 85.05112878)
        return latDeg to lonDeg
    }

    fun tileUrl(zoom: Int, x: Int, y: Int): String {
        val maxIdx = (1 shl zoom) - 1
        val wrappedX = ((x % (1 shl zoom)) + (1 shl zoom)) % (1 shl zoom)
        val clampedY = y.coerceIn(0, maxIdx)
        return "https://tile.openstreetmap.org/$zoom/$wrappedX/$clampedY.png"
    }
}

/**
 * Online OpenStreetMap tile loader with in-memory LRU cache.
 * Uses the default system network route (cellular/internet) because UdpTransport only binds
 * individual UDP sockets to the drone Wi-Fi AP and never calls bindProcessToNetwork.
 */
object OsmTileRepository {
    private const val MAX_CACHE_ENTRIES = 96
    private val cache = object : LinkedHashMap<String, ImageBitmap>(MAX_CACHE_ENTRIES, 0.75f, true) {
        override fun removeEldestEntry(eldest: MutableMap.MutableEntry<String, ImageBitmap>?): Boolean {
            return size > MAX_CACHE_ENTRIES
        }
    }

    fun getCached(zoom: Int, x: Int, y: Int): ImageBitmap? {
        val maxIdx = (1 shl zoom) - 1
        if (y !in 0..maxIdx) return null
        val wrappedX = ((x % (1 shl zoom)) + (1 shl zoom)) % (1 shl zoom)
        val key = "$zoom/$wrappedX/$y"
        synchronized(cache) {
            return cache[key]
        }
    }

    suspend fun fetchTile(zoom: Int, x: Int, y: Int): ImageBitmap? = withContext(Dispatchers.IO) {
        val maxIdx = (1 shl zoom) - 1
        if (y !in 0..maxIdx) return@withContext null
        val wrappedX = ((x % (1 shl zoom)) + (1 shl zoom)) % (1 shl zoom)
        val key = "$zoom/$wrappedX/$y"
        synchronized(cache) {
            cache[key]?.let { return@withContext it }
        }
        runCatching {
            val url = URL(WebMercatorProjection.tileUrl(zoom, wrappedX, y))
            val conn = (url.openConnection() as HttpURLConnection).apply {
                requestMethod = "GET"
                connectTimeout = 3500
                readTimeout = 3500
                setRequestProperty("User-Agent", "TFLink-GCS/4.0 (Android; TaiwanFly)")
            }
            try {
                if (conn.responseCode == HttpURLConnection.HTTP_OK) {
                    val bytes = conn.inputStream.use { it.readBytes() }
                    val bmp = BitmapFactory.decodeByteArray(bytes, 0, bytes.size)
                    if (bmp != null) {
                        val img = bmp.asImageBitmap()
                        synchronized(cache) {
                            cache.put(key, img)
                        }
                        img
                    } else {
                        null
                    }
                } else {
                    null
                }
            } finally {
                conn.disconnect()
            }
        }.getOrNull()
    }
}

/**
 * Right GPS map panel with interactive pan/drag & pinch-to-zoom (§0.1, §4.1, §11.6):
 * - No field title header (entire panel is dedicated to the interactive map).
 * - Supports 1-finger drag to pan, 2-finger pinch to zoom, and compact +/-/⌖ buttons.
 * - Renders live OpenStreetMap tiles plus dynamic grid & GPS trail.
 */
@Composable
fun DroneMapPanel(
    telemetry: TelemetrySnapshot,
    modifier: Modifier = Modifier
) {
    val fixValid = telemetry.hasValidGpsFix
    val droneLat = telemetry.latitudeDeg ?: 25.033964
    val droneLon = telemetry.longitudeDeg ?: 121.564468

    var zoomFloat by remember { mutableFloatStateOf(WebMercatorProjection.DEFAULT_ZOOM.toFloat()) }
    var panMercatorX by remember { mutableDoubleStateOf(0.0) }
    var panMercatorY by remember { mutableDoubleStateOf(0.0) }

    val zoomInt = zoomFloat.roundToInt().coerceIn(3, 19)
    val subTileScale = Math.pow(2.0, (zoomFloat - zoomInt).toDouble()).toFloat()

    val (droneNormX, droneNormY) = WebMercatorProjection.toNormalizedMercator(droneLat, droneLon)
    val (viewLat, viewLon) = WebMercatorProjection.unprojectNormalized(
        droneNormX + panMercatorX,
        droneNormY + panMercatorY
    )

    val gpsTrail = remember { mutableStateListOf<Pair<Double, Double>>() }
    var tileLoadRevision by remember { mutableIntStateOf(0) }

    LaunchedEffect(fixValid, telemetry.latitudeDeg, telemetry.longitudeDeg) {
        val lat = telemetry.latitudeDeg
        val lon = telemetry.longitudeDeg
        if (fixValid && lat != null && lon != null) {
            val last = gpsTrail.lastOrNull()
            if (last == null || kotlin.math.abs(last.first - lat) > 1e-6 || kotlin.math.abs(last.second - lon) > 1e-6) {
                gpsTrail.add(lat to lon)
                if (gpsTrail.size > 120) {
                    gpsTrail.removeAt(0)
                }
            }
        }
    }

    val viewCenterCoord = WebMercatorProjection.project(viewLat, viewLon, zoomInt)
    val droneCoord = WebMercatorProjection.project(droneLat, droneLon, zoomInt)

    LaunchedEffect(viewCenterCoord.zoom, viewCenterCoord.xTile, viewCenterCoord.yTile) {
        for (dy in -2..2) {
            for (dx in -2..2) {
                launch {
                    val fetched = OsmTileRepository.fetchTile(
                        viewCenterCoord.zoom,
                        viewCenterCoord.xTile + dx,
                        viewCenterCoord.yTile + dy
                    )
                    if (fetched != null) {
                        tileLoadRevision++
                    }
                }
            }
        }
    }

    Box(
        modifier = modifier
            .fillMaxSize()
            .background(Color(0xFF0B1218), RoundedCornerShape(6.dp))
            .clipToBounds()
    ) {
        Canvas(
            modifier = Modifier
                .fillMaxSize()
                .pointerInput(Unit) {
                    detectTransformGestures { _, pan, zoomChange, _ ->
                        if (zoomChange > 0f && zoomChange != 1f) {
                            val deltaZoom = (ln(zoomChange.toDouble()) / ln(2.0)).toFloat()
                            zoomFloat = (zoomFloat + deltaZoom).coerceIn(3f, 19f)
                        }
                        if (pan.x != 0f || pan.y != 0f) {
                            val worldPx = WebMercatorProjection.TILE_SIZE_PX * Math.pow(2.0, zoomFloat.toDouble())
                            panMercatorX = (panMercatorX - pan.x / worldPx).coerceIn(-0.45, 0.45)
                            panMercatorY = (panMercatorY - pan.y / worldPx).coerceIn(-0.45, 0.45)
                        }
                    }
                }
        ) {
            if (tileLoadRevision < 0) return@Canvas
            val cx = size.width / 2f
            val cy = size.height / 2f
            val scaledTilePx = (WebMercatorProjection.TILE_SIZE_PX * subTileScale).roundToInt().coerceAtLeast(16)

            // 1. Dynamic panned & zoomed grid background (always responsive even offline)
            val gridStep = (scaledTilePx / 4f).coerceAtLeast(16f)
            val offsetX = ((-viewCenterCoord.fracX.toFloat() * scaledTilePx) % gridStep + gridStep) % gridStep
            val offsetY = ((-viewCenterCoord.fracY.toFloat() * scaledTilePx) % gridStep + gridStep) % gridStep
            var gx = offsetX
            while (gx < size.width) {
                drawLine(Color(0xFF1C2B36), Offset(gx, 0f), Offset(gx, size.height), strokeWidth = 1f)
                gx += gridStep
            }
            var gy = offsetY
            while (gy < size.height) {
                drawLine(Color(0xFF1C2B36), Offset(0f, gy), Offset(size.width, gy), strokeWidth = 1f)
                gy += gridStep
            }

            // 2. Draw cached OpenStreetMap slippy tiles around the panned/zoomed view center
            val rx = ((size.width / scaledTilePx) / 2f).toInt().coerceIn(2, 4)
            val ry = ((size.height / scaledTilePx) / 2f).toInt().coerceIn(2, 4)
            for (dy in -ry..ry) {
                for (dx in -rx..rx) {
                    val tx = viewCenterCoord.xTile + dx
                    val ty = viewCenterCoord.yTile + dy
                    val bmp = OsmTileRepository.getCached(viewCenterCoord.zoom, tx, ty) ?: continue
                    val drawX = (cx + (dx - viewCenterCoord.fracX).toFloat() * scaledTilePx).roundToInt()
                    val drawY = (cy + (dy - viewCenterCoord.fracY).toFloat() * scaledTilePx).roundToInt()
                    drawImage(
                        image = bmp,
                        dstOffset = IntOffset(drawX, drawY),
                        dstSize = IntSize(scaledTilePx, scaledTilePx)
                    )
                }
            }

            // 3. Draw GPS flight trail relative to panned/zoomed view center
            if (gpsTrail.size >= 2) {
                val path = Path()
                gpsTrail.forEachIndexed { idx, (ptLat, ptLon) ->
                    val proj = WebMercatorProjection.project(ptLat, ptLon, viewCenterCoord.zoom)
                    val px = cx + ((proj.worldPixelX - viewCenterCoord.worldPixelX) * subTileScale).toFloat()
                    val py = cy + ((proj.worldPixelY - viewCenterCoord.worldPixelY) * subTileScale).toFloat()
                    if (idx == 0) path.moveTo(px, py) else path.lineTo(px, py)
                }
                drawPath(path = path, color = Color(0xFF00B0FF), style = Stroke(width = 2.5f))
            }

            // 4. Draw aircraft position marker relative to panned/zoomed view center
            val dronePx = cx + ((droneCoord.worldPixelX - viewCenterCoord.worldPixelX) * subTileScale).toFloat()
            val dronePy = cy + ((droneCoord.worldPixelY - viewCenterCoord.worldPixelY) * subTileScale).toFloat()
            drawCircle(
                color = if (fixValid) Color(0x6600E676) else Color(0x5578909C),
                radius = 13f,
                center = Offset(dronePx, dronePy)
            )
            drawCircle(
                color = if (fixValid) Color(0xFF00E676) else Color(0xFF78909C),
                radius = 6f,
                center = Offset(dronePx, dronePy)
            )
        }

        // Compact zoom (+/-) and recenter (⌖) overlay controls in top-right corner
        Column(
            modifier = Modifier
                .align(Alignment.TopEnd)
                .padding(4.dp),
            verticalArrangement = Arrangement.spacedBy(3.dp),
            horizontalAlignment = Alignment.CenterHorizontally
        ) {
            MapOverlayButton(label = "+") {
                zoomFloat = (zoomFloat + 1f).coerceIn(3f, 19f)
            }
            MapOverlayButton(label = "−") {
                zoomFloat = (zoomFloat - 1f).coerceIn(3f, 19f)
            }
            if (kotlin.math.abs(panMercatorX) > 1e-7 || kotlin.math.abs(panMercatorY) > 1e-7) {
                MapOverlayButton(label = "⌖") {
                    panMercatorX = 0.0
                    panMercatorY = 0.0
                }
            }
        }
    }
}

@Composable
private fun MapOverlayButton(
    label: String,
    onClick: () -> Unit
) {
    Box(
        modifier = Modifier
            .size(24.dp)
            .background(Color(0xCC1B2631), RoundedCornerShape(4.dp))
            .clickable(onClick = onClick),
        contentAlignment = Alignment.Center
    ) {
        Text(
            text = label,
            color = Color.White,
            fontSize = 13.sp,
            fontWeight = FontWeight.Bold
        )
    }
}

@Composable
fun GridMapFallback(
    fixValid: Boolean,
    modifier: Modifier = Modifier,
    gpsTrail: List<Pair<Double, Double>> = emptyList(),
    centerCoord: WebMercatorProjection.TileCoord? = null
) {
    Box(
        modifier = modifier
            .background(Color(0xFF0B1218), RoundedCornerShape(4.dp))
            .clipToBounds(),
        contentAlignment = Alignment.Center
    ) {
        Canvas(modifier = Modifier.fillMaxSize()) {
            val step = size.width / 5f
            if (step > 4f) {
                var x = step
                while (x < size.width) {
                    drawLine(Color(0xFF1C2B36), Offset(x, 0f), Offset(x, size.height), strokeWidth = 1f)
                    x += step
                }
                var y = step
                while (y < size.height) {
                    drawLine(Color(0xFF1C2B36), Offset(0f, y), Offset(size.width, y), strokeWidth = 1f)
                    y += step
                }
            }
            val cx = size.width / 2f
            val cy = size.height / 2f
            if (fixValid && centerCoord != null && gpsTrail.size >= 2) {
                val path = Path()
                gpsTrail.forEachIndexed { idx, (ptLat, ptLon) ->
                    val proj = WebMercatorProjection.project(ptLat, ptLon, centerCoord.zoom)
                    val px = cx + (proj.worldPixelX - centerCoord.worldPixelX).toFloat()
                    val py = cy + (proj.worldPixelY - centerCoord.worldPixelY).toFloat()
                    if (idx == 0) path.moveTo(px, py) else path.lineTo(px, py)
                }
                drawPath(path = path, color = Color(0xFF00B0FF), style = Stroke(width = 2f))
            }
            drawCircle(
                color = if (fixValid) Color(0xFF00E676) else Color(0xFF78909C),
                radius = 7f,
                center = Offset(cx, cy)
            )
        }
    }
}
