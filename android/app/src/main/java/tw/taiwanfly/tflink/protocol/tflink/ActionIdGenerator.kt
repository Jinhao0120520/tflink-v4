package tw.taiwanfly.tflink.protocol.tflink

import java.util.concurrent.atomic.AtomicLong

class ActionIdGenerator(
    val sessionId: UInt,
    initialValue: UInt = 0u
) {
    init {
        require(sessionId != 0u) { "sessionId must be non-zero" }
    }

    private val counter = AtomicLong(initialValue.toLong())

    fun nextActionId(): UInt {
        val next = counter.incrementAndGet().toUInt()
        return if (next == 0u) counter.incrementAndGet().toUInt() else next
    }
}
