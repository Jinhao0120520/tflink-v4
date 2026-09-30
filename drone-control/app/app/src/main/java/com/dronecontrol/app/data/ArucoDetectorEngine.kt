package com.dronecontrol.app.data

import android.graphics.Bitmap
import org.opencv.android.OpenCVLoader
import org.opencv.android.Utils
import org.opencv.core.Core
import org.opencv.core.Mat
import org.opencv.core.Size
import org.opencv.imgproc.Imgproc
import org.opencv.objdetect.ArucoDetector
import org.opencv.objdetect.DetectorParameters
import org.opencv.objdetect.Objdetect
import kotlin.math.hypot
import kotlin.math.roundToInt

/** Offset from the displayed image center to AprilTag ID 27 center. */
data class MarkerCenterOffset(
    val dxPixels: Int,
    val dyPixels: Int,
    val distancePixels: Int,
)

internal data class ArucoResult(
    val offset: MarkerCenterOffset? = null,
    val error: String? = null,
)

/** Lightweight AprilTag 16h5 ID 27 center detector. */
internal class ArucoDetectorEngine {
    private val initialization by lazy {
        runCatching {
            check(OpenCVLoader.initLocal()) { "OpenCV 原生程式庫載入失敗" }
            val parameters = DetectorParameters().apply {
                set_cornerRefinementMethod(Objdetect.CORNER_REFINE_SUBPIX)
                set_minMarkerPerimeterRate(0.01)
                set_aprilTagQuadDecimate(2.0f)
                set_aprilTagMinWhiteBlackDiff(3)
            }
            ArucoDetector(
                Objdetect.getPredefinedDictionary(Objdetect.DICT_APRILTAG_16h5),
                parameters,
            )
        }
    }

    fun detect(bitmap: Bitmap): ArucoResult {
        val detector = initialization.getOrElse {
            return ArucoResult(error = it.localizedMessage ?: "OpenCV 初始化失敗")
        }
        val rgba = Mat()
        val reduced = Mat()
        val mirrorCorrected = Mat()
        val gray = Mat()
        val ids = Mat()
        val corners = mutableListOf<Mat>()
        return try {
            Utils.bitmapToMat(bitmap, rgba)
            val detectionScale = minOf(1.0, MAX_DETECTION_WIDTH / bitmap.width.toDouble())
            Imgproc.resize(
                rgba,
                reduced,
                Size(bitmap.width * detectionScale, bitmap.height * detectionScale),
                0.0,
                0.0,
                Imgproc.INTER_AREA,
            )
            // Camera stream contains one horizontal mirror; correct it once.
            Core.flip(reduced, mirrorCorrected, 1)
            Imgproc.cvtColor(mirrorCorrected, gray, Imgproc.COLOR_RGBA2GRAY)
            detector.detectMarkers(gray, corners, ids)

            val targetIndex = (0 until ids.rows()).firstOrNull { row ->
                ids.get(row, 0)?.firstOrNull()?.toInt() == TARGET_ID
            }
            if (targetIndex == null) return ArucoResult()
            val targetCorners = corners.getOrNull(targetIndex) ?: return ArucoResult()
            val points = (0 until 4).mapNotNull { index -> targetCorners.get(0, index) }
            if (points.size != 4) return ArucoResult(error = "ID 27 中心計算失敗")

            val centerX = points.sumOf { it[0] } / points.size
            val centerY = points.sumOf { it[1] } / points.size
            // The preview is rotated 180 degrees by the GPU after horizontal mirroring.
            ArucoResult(
                calculateDisplayedOffset(
                    centerX = centerX,
                    centerY = centerY,
                    detectionWidth = gray.cols(),
                    detectionHeight = gray.rows(),
                    outputWidth = bitmap.width,
                    outputHeight = bitmap.height,
                ),
            )
        } catch (error: Exception) {
            ArucoResult(error = error.localizedMessage ?: error.javaClass.simpleName)
        } finally {
            corners.forEach(Mat::release)
            ids.release()
            gray.release()
            mirrorCorrected.release()
            reduced.release()
            rgba.release()
        }
    }

    companion object {
        const val TARGET_ID = 27
        private const val MAX_DETECTION_WIDTH = 320.0
    }
}
internal fun calculateDisplayedOffset(
    centerX: Double,
    centerY: Double,
    detectionWidth: Int,
    detectionHeight: Int,
    outputWidth: Int,
    outputHeight: Int,
): MarkerCenterOffset {
    val displayedX = (1.0 - centerX / detectionWidth) * outputWidth
    val displayedY = (1.0 - centerY / detectionHeight) * outputHeight
    val dx = displayedX - outputWidth / 2.0
    val dy = displayedY - outputHeight / 2.0
    return MarkerCenterOffset(
        dxPixels = dx.roundToInt(),
        dyPixels = dy.roundToInt(),
        distancePixels = hypot(dx, dy).roundToInt(),
    )
}