package com.dronecontrol.app.data

import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.runBlocking
import org.junit.Assert.*
import org.junit.Test
import java.io.IOException

class ConnectionFallbackTest {
    @Test fun successfulDefaultDoesNotBindWifi() = runBlocking {
        val result = connectWithWifiFallback(
            defaultConnection = { "default" },
            wifiConnection = { error("Wi-Fi must not be requested") },
            onFallback = { error("No failure expected") },
        )
        assertEquals("default", result)
    }

    @Test fun failedDefaultRequestsWifiAndReportsReason() = runBlocking {
        var reported = false
        val result = connectWithWifiFallback(
            defaultConnection = { throw IOException("timeout") },
            wifiConnection = { "wifi" },
            onFallback = { reported = it.message == "timeout" },
        )
        assertTrue(reported)
        assertEquals("wifi", result)
    }

    @Test fun permissionFailureCanRequestPermittedWifi() = runBlocking {
        assertEquals("wifi", connectWithWifiFallback(
            defaultConnection = { throw SecurityException("denied") },
            wifiConnection = { "wifi" },
            onFallback = {},
        ))
    }

    @Test fun cancellationNeverStartsFallback() {
        assertThrows(CancellationException::class.java) {
            runBlocking {
                connectWithWifiFallback(
                    defaultConnection = { throw CancellationException("background") },
                    wifiConnection = { error("Unexpected Wi-Fi request") },
                    onFallback = { error("Unexpected fallback notice") },
                )
            }
        }
    }

    @Test fun wifiFailurePropagatesForLogAndRetry() {
        val failure = assertThrows(IOException::class.java) {
            runBlocking {
                connectWithWifiFallback(
                    defaultConnection = { throw IOException("default") },
                    wifiConnection = { throw IOException("wifi") },
                    onFallback = {},
                )
            }
        }
        assertEquals("wifi", failure.message)
    }
}
