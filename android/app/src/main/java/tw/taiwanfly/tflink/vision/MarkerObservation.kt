package tw.taiwanfly.tflink.vision

import kotlin.math.max
import kotlin.math.min

data class Point2f(
    val x: Float,
    val y: Float
)

data class MarkerPose3D(
    val tvecMeters: DoubleArray,
    val rvecRodrigues: DoubleArray,
    val reprojectionErrorPx: Double
) {
    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is MarkerPose3D) return false
        return tvecMeters.contentEquals(other.tvecMeters) &&
            rvecRodrigues.contentEquals(other.rvecRodrigues) &&
            reprojectionErrorPx == other.reprojectionErrorPx
    }

    override fun hashCode(): Int {
        var result = tvecMeters.contentHashCode()
        result = 31 * result + rvecRodrigues.contentHashCode()
        result = 31 * result + reprojectionErrorPx.hashCode()
        return result
    }
}

/**
 * 2D ArUco marker observation (§15.2, V06..V09):
 * Center is computed as the average of the 4 corners.
 * 2D coordinates are in image pixels and must NEVER be labeled as meters unless pose3d is calibrated.
 */
data class MarkerObservation(
    val id: Int,
    val corners: List<Point2f>,
    val center: Point2f,
    val frameId: UInt,
    val imageWidth: Int,
    val imageHeight: Int,
    val captureAgeMs: Long,
    val valid: Boolean,
    val pose3d: MarkerPose3D? = null
) {
    init {
        require(corners.size == 4) { "ArUco marker must have exactly 4 corners" }
    }

    companion object {
        fun computeCenter(corners: List<Point2f>): Point2f {
            require(corners.size == 4)
            val cx = (corners[0].x + corners[1].x + corners[2].x + corners[3].x) / 4.0f
            val cy = (corners[0].y + corners[1].y + corners[2].y + corners[3].y) / 4.0f
            return Point2f(cx, cy)
        }
    }
}

enum class ViewportScaleMode {
    FIT,
    CROP
}

/**
 * Pixel coordinate transformer from source image coordinates to Compose view coordinates (§15.3, V08):
 * Applies rotation (0/90/180/270 clockwise) and horizontal mirror BEFORE applying FIT or CROP scale + offset.
 */
object OverlayCoordinateTransformer {

    fun transformPoint(
        point: Point2f,
        imageWidth: Int,
        imageHeight: Int,
        viewWidth: Float,
        viewHeight: Float,
        scaleMode: ViewportScaleMode = ViewportScaleMode.FIT,
        rotationDegrees: Int = 0,
        mirrorHorizontal: Boolean = false
    ): Point2f {
        require(imageWidth > 0 && imageHeight > 0) { "Invalid image dimensions: ${imageWidth}x${imageHeight}" }
        val normRot = ((rotationDegrees % 360) + 360) % 360

        // Step 1: Rotate in image space
        val (rotX, rotY, rotW, rotH) = when (normRot) {
            90 -> Quad(imageHeight - point.y, point.x, imageHeight.toFloat(), imageWidth.toFloat())
            180 -> Quad(imageWidth - point.x, imageHeight - point.y, imageWidth.toFloat(), imageHeight.toFloat())
            270 -> Quad(point.y, imageWidth - point.x, imageHeight.toFloat(), imageWidth.toFloat())
            else -> Quad(point.x, point.y, imageWidth.toFloat(), imageHeight.toFloat())
        }

        // Step 2: Mirror horizontally if requested
        val mirroredX = if (mirrorHorizontal) (rotW - rotX) else rotX

        // Step 3: Fit or Crop scaling + centering offset
        val scale = when (scaleMode) {
            ViewportScaleMode.FIT -> min(viewWidth / rotW, viewHeight / rotH)
            ViewportScaleMode.CROP -> max(viewWidth / rotW, viewHeight / rotH)
        }
        val offsetX = (viewWidth - rotW * scale) / 2.0f
        val offsetY = (viewHeight - rotH * scale) / 2.0f

        return Point2f(
            x = offsetX + mirroredX * scale,
            y = offsetY + rotY * scale
        )
    }

    private data class Quad(val x: Float, val y: Float, val w: Float, val h: Float)
}
