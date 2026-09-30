package com.dronecontrol.app.data

import android.content.Context
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import com.dronecontrol.app.model.Severity
import com.dronecontrol.app.model.StatusMessage
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.currentCoroutineContext
import kotlinx.coroutines.delay
import kotlinx.coroutines.ensureActive
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.buffer
import kotlinx.coroutines.flow.flow
import kotlinx.coroutines.flow.flowOn
import java.io.BufferedInputStream
import java.io.IOException

data class VideoFrame(
    val bitmap: Bitmap? = null,
    val message: String = "影像連接中",
    val event: StatusMessage? = null,
)

class MjpegStream(
    context: Context,
    private val host: String,
    private val arucoEnabled: Boolean,
) {
    private val connector = CameraConnector(context)
    private val arucoDetector = ArucoDetectorEngine()

    fun frames(): Flow<VideoFrame> = flow {
        while (true) {
            currentCoroutineContext().ensureActive()
            emit(VideoFrame())
            try {
                connectWithWifiFallback(
                    defaultConnection = { connector.openDefault(host) },
                    wifiConnection = { connector.openRequestedWifi(host) },
                    onFallback = { error ->
                        emit(VideoFrame(event = StatusMessage(
                            Severity.WARNING,
                            "[網路] 一般連線未成功，正在請求 Wi-Fi 連線：${error.localizedMessage}",
                        )))
                    },
                ).use { connection ->
                    BufferedInputStream(connection.http.inputStream, 32 * 1024).use { input ->
                        val reader = MjpegFrameReader(input)
                        var firstFrame = true
                        var frameNumber = 0
                        var arucoErrorReported = false
                        while (true) {
                            currentCoroutineContext().ensureActive()
                            val jpeg = reader.readFrame()
                            val bounds = BitmapFactory.Options().apply { inJustDecodeBounds = true }
                            BitmapFactory.decodeByteArray(jpeg, 0, jpeg.size, bounds)
                            if (bounds.outWidth <= 0 || bounds.outHeight <= 0 ||
                                bounds.outWidth.toLong() * bounds.outHeight > 4_000_000
                            ) throw IOException("JPEG 影像尺寸無效")
                            val bitmap = BitmapFactory.decodeByteArray(jpeg, 0, jpeg.size)
                                ?: throw IOException("JPEG 影像解碼失敗")
                            var event = if (firstFrame) StatusMessage(
                                Severity.INFO, "[影像] 已收到相機影像 ${bitmap.width} × ${bitmap.height}",
                            ) else null
                            if (arucoEnabled && frameNumber++ % ARUCO_INTERVAL == 0) {
                                val result = arucoDetector.detect(bitmap)
                                event = when {
                                    result.error != null && !arucoErrorReported -> {
                                        arucoErrorReported = true
                                        StatusMessage(Severity.ERROR, "[AprilTag中心] 辨識錯誤：${result.error}")
                                    }
                                    result.offset != null -> StatusMessage(
                                        Severity.INFO,
                                        "[AprilTag中心] X ${result.offset.dxPixels.withSign()} px，" +
                                            "Y ${result.offset.dyPixels.withSign()} px，" +
                                            "距離 ${result.offset.distancePixels} px",
                                    )
                                    else -> StatusMessage(Severity.INFO, "[AprilTag中心] 未偵測到 ID 27")
                                }
                            }
                            emit(VideoFrame(bitmap, "影像已連線", event))
                            firstFrame = false
                        }
                    }
                }
            } catch (error: IOException) {
                currentCoroutineContext().ensureActive()
                emit(VideoFrame(message = "影像未連線", event = StatusMessage(
                    Severity.ERROR, "[影像] ${connectionErrorMessage(error)}；稍後自動重試",
                )))
            } catch (error: SecurityException) {
                currentCoroutineContext().ensureActive()
                emit(VideoFrame(message = "影像未連線", event = StatusMessage(
                    Severity.ERROR, "[權限] ${connectionErrorMessage(error)}",
                )))
            }
            delay(2_000)
        }
    }.flowOn(Dispatchers.IO).buffer(0)

    companion object {
        private const val ARUCO_INTERVAL = 3
    }
}

private fun Int.withSign(): String = if (this > 0) "+$this" else toString()
