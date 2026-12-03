package tw.taiwanfly.tflink.diagnostics

import android.os.SystemClock
import tw.taiwanfly.tflink.domain.flight.Clock

object SystemMonotonicClock : Clock {
    override fun elapsedMs(): Long = runCatching {
        val v = SystemClock.elapsedRealtime()
        if (v > 0L) v else System.nanoTime() / 1_000_000L
    }.getOrElse { System.nanoTime() / 1_000_000L }

    fun elapsedNanos(): Long = runCatching {
        val v = SystemClock.elapsedRealtimeNanos()
        if (v > 0L) v else System.nanoTime()
    }.getOrElse { System.nanoTime() }
}

class AdjustableFakeClock(initialMs: Long = 1000L) : Clock {
    var currentMs: Long = initialMs
        private set

    override fun elapsedMs(): Long = currentMs

    fun advanceBy(deltaMs: Long) {
        require(deltaMs >= 0)
        currentMs += deltaMs
    }

    fun setTo(ms: Long) {
        currentMs = ms
    }
}
