package com.dronecontrol.app.data

import java.io.IOException

/** Retry only connection/permission failures, never coroutine cancellation. */
internal suspend fun <T> connectWithWifiFallback(
    defaultConnection: suspend () -> T,
    wifiConnection: suspend () -> T,
    onFallback: suspend (Exception) -> Unit,
): T {
    try {
        return defaultConnection()
    } catch (error: IOException) {
        onFallback(error)
    } catch (error: SecurityException) {
        onFallback(error)
    }
    return wifiConnection()
}
