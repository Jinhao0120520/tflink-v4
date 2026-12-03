package tw.taiwanfly.tflink.ui.components

import android.view.HapticFeedbackConstants
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.PointerId
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalView
import androidx.compose.ui.unit.dp
import tw.taiwanfly.tflink.domain.input.RightStickOutput
import kotlin.math.min

/**
 * Right dual-axis joystick (Roll / Pitch simultaneous, §4.3, §11.6):
 * - Entire container area is dedicated to the joystick pad (no text labels taking up space).
 * - Tracks its own independent pointerId for dual-thumb multi-touch.
 * - Immediately springs back to neutral trim (1511 / 1505) on release or cancel.
 */
@Composable
fun RightJoystick(
    state: RightStickOutput,
    rollUs: Int,
    pitchUs: Int,
    onDown: (Int, Double, Double) -> Unit,
    onMove: (Int, Double, Double) -> Unit,
    onUpOrCancel: (Int) -> Unit,
    modifier: Modifier = Modifier
) {
    val view = LocalView.current
    LaunchedEffect(state.magnitudeLevelPercent) {
        if (state.levelChanged) {
            view.performHapticFeedback(HapticFeedbackConstants.CLOCK_TICK)
        }
    }

    Box(
        modifier = modifier
            .fillMaxSize()
            .background(Color(0xFF16222F), RoundedCornerShape(8.dp))
            .padding(2.dp)
            .pointerInput(Unit) {
                awaitPointerEventScope {
                    var activeId: PointerId? = null
                    while (true) {
                        val event = awaitPointerEvent()
                        val w = size.width.toFloat().coerceAtLeast(1f)
                        val h = size.height.toFloat().coerceAtLeast(1f)
                        val cx = w / 2f
                        val cy = h / 2f
                        val radius = (min(cx, cy) * 0.92f).coerceAtLeast(1f)

                        if (activeId == null) {
                            val firstDown = event.changes.firstOrNull { it.pressed && !it.previousPressed }
                            if (firstDown != null) {
                                activeId = firstDown.id
                                val nx = ((firstDown.position.x - cx) / radius).toDouble().coerceIn(-1.0, 1.0)
                                val ny = ((cy - firstDown.position.y) / radius).toDouble().coerceIn(-1.0, 1.0)
                                firstDown.consume()
                                onDown(firstDown.id.value.toInt(), nx, ny)
                            }
                        } else {
                            val change = event.changes.firstOrNull { it.id == activeId }
                            if (change == null || !change.pressed) {
                                val releasedId = activeId.value.toInt()
                                activeId = null
                                change?.consume()
                                onUpOrCancel(releasedId)
                            } else {
                                val nx = ((change.position.x - cx) / radius).toDouble().coerceIn(-1.0, 1.0)
                                val ny = ((cy - change.position.y) / radius).toDouble().coerceIn(-1.0, 1.0)
                                change.consume()
                                onMove(change.id.value.toInt(), nx, ny)
                            }
                        }
                    }
                }
            }
    ) {
        Canvas(modifier = Modifier.fillMaxSize()) {
            val cx = size.width / 2f
            val cy = size.height / 2f
            val radius = min(cx, cy) * 0.92f

            drawCircle(color = Color(0xFF37474F), radius = radius, center = Offset(cx, cy), style = Stroke(width = 2.5f))
            drawCircle(color = Color(0xFF263238), radius = radius * 0.54f, center = Offset(cx, cy), style = Stroke(width = 1.5f))
            drawLine(Color(0xFF455A64), Offset(cx, cy - radius), Offset(cx, cy + radius), strokeWidth = 1.5f)
            drawLine(Color(0xFF455A64), Offset(cx - radius, cy), Offset(cx + radius, cy), strokeWidth = 1.5f)

            val normX = if (state.isActive) state.rawNormalizedX.toFloat() else 0f
            val normY = if (state.isActive) state.rawNormalizedY.toFloat() else 0f
            val knobX = cx + normX * radius
            val knobY = cy - normY * radius
            drawCircle(
                color = Color(0xFF42A5F5),
                radius = 22f,
                center = Offset(knobX, knobY)
            )
        }
    }
}
