package com.dronecontrol.app.data

import com.dronecontrol.app.model.StickVector
import kotlin.math.ceil
import kotlin.math.sqrt

object JoystickQuantizer {
    const val LEVELS = 8
    private const val DEAD_ZONE = 0.08f

    fun free(value: StickVector): StickVector {
        val rawMagnitude = sqrt(value.x * value.x + value.y * value.y)
        if (rawMagnitude <= DEAD_ZONE) return StickVector()
        val cappedMagnitude = rawMagnitude.coerceAtMost(1f)
        val quantized = ceil(cappedMagnitude * LEVELS).toInt().coerceIn(1, LEVELS) / LEVELS.toFloat()
        return StickVector(value.x / rawMagnitude * quantized, value.y / rawMagnitude * quantized)
    }

    fun cross(value: StickVector): StickVector {
        val axis = if (kotlin.math.abs(value.x) >= kotlin.math.abs(value.y)) value.x else value.y
        if (kotlin.math.abs(axis) <= DEAD_ZONE) return StickVector()
        val level = ceil(kotlin.math.abs(axis).coerceAtMost(1f) * LEVELS).toInt().coerceIn(1, LEVELS)
        val quantized = level / LEVELS.toFloat() * if (axis < 0f) -1f else 1f
        return if (kotlin.math.abs(value.x) >= kotlin.math.abs(value.y)) StickVector(x = quantized)
        else StickVector(y = quantized)
    }
}
