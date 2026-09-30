package com.dronecontrol.app.data

import com.dronecontrol.app.model.StatusMessage
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.asStateFlow

/** Shared, bounded log; repeated retry errors cannot flood the screen. */
class MessageLog(private val clock: () -> Long = { System.nanoTime() / 1_000_000 }) {
    private val state = MutableStateFlow<List<StatusMessage>>(emptyList())
    val messages = state.asStateFlow()
    private val recent = LinkedHashMap<Pair<String, String>, Long>()

    private companion object {
        const val LIVE_APRILTAG_PREFIX = "[AprilTag中心]"
    }

    @Synchronized
    fun add(message: StatusMessage) {
        val safeMessage = message.copy(text = message.text.take(2_000))
        if (safeMessage.text.startsWith(LIVE_APRILTAG_PREFIX)) {
            state.value = (listOf(safeMessage) + state.value.filterNot {
                it.text.startsWith(LIVE_APRILTAG_PREFIX)
            }).take(100)
            return
        }
        val key = safeMessage.severity.name to safeMessage.text
        val now = clock()
        val previous = recent[key]
        if (previous != null && now - previous < 30_000) return
        recent.remove(key)
        recent[key] = now
        if (recent.size > 100) recent.remove(recent.keys.first())
        state.value = (listOf(safeMessage) + state.value).take(100)
    }
}
