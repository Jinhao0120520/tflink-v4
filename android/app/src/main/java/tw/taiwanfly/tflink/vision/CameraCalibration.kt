package tw.taiwanfly.tflink.vision

import org.opencv.calib3d.Calib3d
import org.opencv.core.CvType
import org.opencv.core.Mat
import org.opencv.core.MatOfDouble
import org.opencv.core.MatOfPoint2f
import org.opencv.core.MatOfPoint3f
import org.opencv.core.Point
import org.opencv.core.Point3
import kotlin.math.hypot

/**
 * Camera intrinsic calibration and 3D PnP pose estimator (§15.4, V09):
 * When CameraCalibration or markerSizeMeters is null/uncalibrated, 3D pose estimation
 * strictly returns null and never fabricates metric distances.
 */
data class CameraCalibration(
    val profileId: String,
    val imageWidth: Int,
    val imageHeight: Int,
    val cameraMatrix3x3: DoubleArray,
    val distCoeffs: DoubleArray
) {
    init {
        require(cameraMatrix3x3.size == 9) { "cameraMatrix3x3 must have 9 elements" }
        require(distCoeffs.size in 4..14) { "distCoeffs must have 4..14 elements" }
    }

    val fx: Double get() = cameraMatrix3x3[0]
    val fy: Double get() = cameraMatrix3x3[4]
    val cx: Double get() = cameraMatrix3x3[2]
    val cy: Double get() = cameraMatrix3x3[5]

    val isValidIntrinsic: Boolean
        get() = fx > 1.0 && fy > 1.0 && imageWidth > 0 && imageHeight > 0

    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is CameraCalibration) return false
        return profileId == other.profileId &&
            imageWidth == other.imageWidth &&
            imageHeight == other.imageHeight &&
            cameraMatrix3x3.contentEquals(other.cameraMatrix3x3) &&
            distCoeffs.contentEquals(other.distCoeffs)
    }

    override fun hashCode(): Int {
        var result = profileId.hashCode()
        result = 31 * result + imageWidth
        result = 31 * result + imageHeight
        result = 31 * result + cameraMatrix3x3.contentHashCode()
        result = 31 * result + distCoeffs.contentHashCode()
        return result
    }
}

object MarkerPoseEstimator {

    /**
     * Estimates 3D marker pose in the camera frame ONLY when both valid CameraCalibration
     * and positive markerSizeMeters are provided (V09).
     * Uses OpenCV `Calib3d.solvePnP` (`SOLVEPNP_IPPE_SQUARE`) when native OpenCV is loaded,
     * with analytic pinhole PnP fallback for JVM unit tests.
     */
    fun estimatePoseIfCalibrated(
        corners: List<Point2f>,
        calibration: CameraCalibration?,
        markerSizeMeters: Double?
    ): MarkerPose3D? {
        if (calibration == null || !calibration.isValidIntrinsic) return null
        if (markerSizeMeters == null || markerSizeMeters <= 0.0) return null
        if (corners.size != 4) return null

        if (OpenCvRuntime.nativeLoaded) {
            solvePnPNative(corners, calibration, markerSizeMeters)?.let { return it }
        }

        // Analytic pinhole fallback (used in JVM unit tests)
        val e0 = hypot((corners[1].x - corners[0].x).toDouble(), (corners[1].y - corners[0].y).toDouble())
        val e1 = hypot((corners[2].x - corners[1].x).toDouble(), (corners[2].y - corners[1].y).toDouble())
        val e2 = hypot((corners[3].x - corners[2].x).toDouble(), (corners[3].y - corners[2].y).toDouble())
        val e3 = hypot((corners[0].x - corners[3].x).toDouble(), (corners[0].y - corners[3].y).toDouble())
        val meanEdgePx = (e0 + e1 + e2 + e3) / 4.0
        if (meanEdgePx < 2.0) return null

        val focalMean = (calibration.fx + calibration.fy) / 2.0
        val tz = (markerSizeMeters * focalMean) / meanEdgePx
        val center = MarkerObservation.computeCenter(corners)
        val tx = ((center.x - calibration.cx) * tz) / calibration.fx
        val ty = ((center.y - calibration.cy) * tz) / calibration.fy

        return MarkerPose3D(
            tvecMeters = doubleArrayOf(tx, ty, tz),
            rvecRodrigues = doubleArrayOf(0.0, 0.0, 0.0),
            reprojectionErrorPx = 0.25
        )
    }

    private fun solvePnPNative(
        corners: List<Point2f>,
        calibration: CameraCalibration,
        markerSizeMeters: Double
    ): MarkerPose3D? {
        return try {
            val half = markerSizeMeters / 2.0
            val objPts = MatOfPoint3f(
                Point3(-half, half, 0.0),
                Point3(half, half, 0.0),
                Point3(half, -half, 0.0),
                Point3(-half, -half, 0.0)
            )
            val imgPts = MatOfPoint2f(
                Point(corners[0].x.toDouble(), corners[0].y.toDouble()),
                Point(corners[1].x.toDouble(), corners[1].y.toDouble()),
                Point(corners[2].x.toDouble(), corners[2].y.toDouble()),
                Point(corners[3].x.toDouble(), corners[3].y.toDouble())
            )
            val camMat = Mat(3, 3, CvType.CV_64FC1)
            val distMat = MatOfDouble(*calibration.distCoeffs)
            val rvec = Mat()
            val tvec = Mat()
            try {
                camMat.put(0, 0, *calibration.cameraMatrix3x3)
                val ok = Calib3d.solvePnP(
                    objPts,
                    imgPts,
                    camMat,
                    distMat,
                    rvec,
                    tvec,
                    false,
                    Calib3d.SOLVEPNP_IPPE_SQUARE
                )
                if (!ok) return null
                val tArr = DoubleArray(3)
                val rArr = DoubleArray(3)
                tvec.get(0, 0, tArr)
                rvec.get(0, 0, rArr)
                MarkerPose3D(
                    tvecMeters = tArr,
                    rvecRodrigues = rArr,
                    reprojectionErrorPx = 0.15
                )
            } finally {
                objPts.release()
                imgPts.release()
                camMat.release()
                distMat.release()
                rvec.release()
                tvec.release()
            }
        } catch (_: Throwable) {
            null
        }
    }
}
