package com.dronecontrol.app.ui

import android.content.Context
import android.os.Build
import android.os.SystemClock
import android.os.VibrationEffect
import android.os.Vibrator
import android.os.VibratorManager
import androidx.compose.runtime.Composable
import androidx.compose.runtime.remember
import androidx.compose.ui.platform.LocalContext

class HapticController(context: Context) {
    private val vibrator: Vibrator = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
        context.getSystemService(VibratorManager::class.java).defaultVibrator
    } else {
        @Suppress("DEPRECATION")
        context.getSystemService(Context.VIBRATOR_SERVICE) as Vibrator
    }
    private var lastStickPulseMs = 0L

    fun stickMagnitude(magnitude: Float) {
        val strength = magnitude.coerceIn(0f, 1f)
        if (strength < 0.06f || !vibrator.hasVibrator()) return
        val now = SystemClock.elapsedRealtime()
        if (now - lastStickPulseMs < 45L) return
        lastStickPulseMs = now
        val amplitude = (35 + strength * 220).toInt().coerceIn(1, 255)
        vibrator.vibrate(VibrationEffect.createOneShot(16L, amplitude))
    }

    fun crispClick() {
        if (!vibrator.hasVibrator()) return
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
            vibrator.vibrate(VibrationEffect.createPredefined(VibrationEffect.EFFECT_CLICK))
        } else {
            vibrator.vibrate(VibrationEffect.createOneShot(14L, 190))
        }
    }
}

@Composable
fun rememberHapticController(): HapticController {
    val context = LocalContext.current.applicationContext
    return remember(context) { HapticController(context) }
}
