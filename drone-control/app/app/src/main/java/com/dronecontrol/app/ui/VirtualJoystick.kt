package com.dronecontrol.app.ui

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.gestures.detectDragGestures
import androidx.compose.foundation.layout.size
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.unit.dp
import com.dronecontrol.app.model.StickVector
import kotlin.math.abs
import kotlin.math.sqrt

enum class JoystickConstraint { FREE, CROSS }

private enum class LockedAxis { HORIZONTAL, VERTICAL }

@Composable
fun VirtualJoystick(
    value: StickVector,
    onValueChange: (StickVector) -> Unit,
    modifier: Modifier = Modifier,
    constraint: JoystickConstraint = JoystickConstraint.FREE,
    onMagnitudeFeedback: (Float) -> Unit = {},
    onReleased: () -> Unit = {},
) {
    Canvas(
        modifier = modifier
            .size(170.dp)
            .pointerInput(constraint) {
                var lockedAxis: LockedAxis? = null
                fun update(position: Offset) {
                    val radius = minOf(size.width, size.height) / 2f
                    var x = (position.x - size.width / 2f) / radius
                    var y = -(position.y - size.height / 2f) / radius
                    val magnitude = sqrt(x * x + y * y)
                    if (magnitude > 1f) {
                        x /= magnitude
                        y /= magnitude
                    }
                    if (constraint == JoystickConstraint.CROSS) {
                        if (lockedAxis == null && sqrt(x * x + y * y) > 0.04f) {
                            lockedAxis = if (abs(x) >= abs(y)) LockedAxis.HORIZONTAL else LockedAxis.VERTICAL
                        }
                        when (lockedAxis) {
                            LockedAxis.HORIZONTAL -> y = 0f
                            LockedAxis.VERTICAL -> x = 0f
                            null -> Unit
                        }
                    }
                    onValueChange(StickVector(x, y))
                    onMagnitudeFeedback(sqrt(x * x + y * y))
                }
                detectDragGestures(
                    onDragStart = {
                        lockedAxis = null
                        update(it)
                    },
                    onDragEnd = {
                        lockedAxis = null
                        onValueChange(StickVector())
                        onReleased()
                    },
                    onDragCancel = {
                        lockedAxis = null
                        onValueChange(StickVector())
                        onReleased()
                    },
                    onDrag = { change, _ -> update(change.position) },
                )
            },
    ) {
        val radius = size.minDimension / 2f
        val magnitude = sqrt(value.x * value.x + value.y * value.y).coerceIn(0f, 1f)
        drawCircle(Color(0x5539C6F4), radius)
        if (constraint == JoystickConstraint.CROSS) {
            drawLine(
                color = Color(0xAA50D6FF),
                start = Offset(center.x - radius * 0.72f, center.y),
                end = Offset(center.x + radius * 0.72f, center.y),
                strokeWidth = radius * 0.28f,
                cap = StrokeCap.Round,
            )
            drawLine(
                color = Color(0xAA50D6FF),
                start = Offset(center.x, center.y - radius * 0.72f),
                end = Offset(center.x, center.y + radius * 0.72f),
                strokeWidth = radius * 0.28f,
                cap = StrokeCap.Round,
            )
        } else {
            drawCircle(Color(0xAA50D6FF), radius * 0.31f)
        }
        drawCircle(Color(0x6650D6FF), radius * (0.24f + magnitude * 0.12f), center = Offset(
            center.x + value.x * radius * 0.68f,
            center.y - value.y * radius * 0.68f,
        ))
        drawCircle(
            color = Color.White,
            radius = radius * 0.22f,
            center = Offset(
                center.x + value.x * radius * 0.68f,
                center.y - value.y * radius * 0.68f,
            ),
        )
    }
}
