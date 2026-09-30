package com.dronecontrol.app.data

import com.dronecontrol.app.model.Severity
import com.dronecontrol.app.model.StatusMessage
import org.junit.Assert.*
import org.junit.Test

class MessageLogTest {
    @Test fun interleavedRetryErrorsAreDeduplicated() {
        val log = MessageLog { 0 }
        repeat(10) {
            log.add(StatusMessage(Severity.ERROR, "[影像] EPERM"))
            log.add(StatusMessage(Severity.WARNING, "[網路] 重試"))
            log.add(StatusMessage(Severity.ERROR, "[控制] 斷線"))
        }
        assertEquals(3, log.messages.value.size)
        assertEquals("[控制] 斷線", log.messages.value.first().text)
    }

    @Test fun persistentErrorCanBeReportedAgainAfterCooldown() {
        var now = 0L
        val log = MessageLog { now }
        val message = StatusMessage(Severity.ERROR, "[影像] 斷線")
        log.add(message)
        now = 29_999
        log.add(message)
        assertEquals(1, log.messages.value.size)
        now = 30_000
        log.add(message)
        assertEquals(2, log.messages.value.size)
    }

    @Test fun keepsOnlyLatestHundredMessages() {
        val log = MessageLog { 0 }
        repeat(150) { log.add(StatusMessage(Severity.INFO, "訊息 $it")) }
        assertEquals(100, log.messages.value.size)
        assertEquals("訊息 149", log.messages.value.first().text)
        assertEquals("訊息 50", log.messages.value.last().text)
    }

    @Test fun preservesSeverityAndBoundsLongMessages() {
        val log = MessageLog { 0 }
        log.add(StatusMessage(Severity.CRITICAL, "x".repeat(5_000)))
        assertEquals(Severity.CRITICAL, log.messages.value.single().severity)
        assertEquals(2_000, log.messages.value.single().text.length)
    }

    @Test fun permissionAndTimeoutErrorsHaveActionableMessages() {
        assertTrue(connectionErrorMessage(java.io.IOException("EPERM")).contains("權限"))
        assertTrue(connectionErrorMessage(java.net.SocketTimeoutException("timeout")).contains("瀏覽器"))
    }
}
