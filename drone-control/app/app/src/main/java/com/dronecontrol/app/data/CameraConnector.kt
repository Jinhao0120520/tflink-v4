package com.dronecontrol.app.data

import android.content.Context
import android.net.ConnectivityManager
import android.net.LinkProperties
import android.net.Network
import android.net.NetworkCapabilities
import android.net.NetworkRequest
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.withTimeoutOrNull
import java.io.Closeable
import java.io.IOException
import java.net.HttpURLConnection
import java.net.InetAddress
import java.net.URL

internal class CameraConnection(
    val http: HttpURLConnection,
    private val release: () -> Unit = {},
) : Closeable {
    override fun close() {
        try { http.disconnect() } finally { release() }
    }
}

/** Uses only the default route or a network explicitly provided to this app. */
internal class CameraConnector(context: Context) {
    private val connectivity = context.getSystemService(ConnectivityManager::class.java)

    fun openDefault(host: String): CameraConnection = CameraConnection(
        validate(URL("http://$host:8080/stream").openConnection() as HttpURLConnection),
    )

    suspend fun openRequestedWifi(host: String): CameraConnection {
        val result = CompletableDeferred<Network>()
        val target = InetAddress.getByName(host)
        val callback = object : ConnectivityManager.NetworkCallback() {
            override fun onLinkPropertiesChanged(network: Network, properties: LinkProperties) {
                if (properties.routes.any { it.destination.prefixLength > 0 && it.matches(target) }) {
                    result.complete(network)
                }
            }
            override fun onUnavailable() {
                result.completeExceptionally(IOException("找不到可用的 Wi-Fi，請連上 DroneControl-S3 並保持連線"))
            }
        }
        val request = NetworkRequest.Builder()
            .addTransportType(NetworkCapabilities.TRANSPORT_WIFI)
            .addCapability(NetworkCapabilities.NET_CAPABILITY_NOT_RESTRICTED)
            .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)
            .build()
        var registered = false
        var handedOff = false
        try {
            connectivity.requestNetwork(request, callback, 5_000)
            registered = true
            val network = withTimeoutOrNull(5_500) { result.await() }
                ?: throw IOException("Wi-Fi 未取得相機路由；請確認已連上 DroneControl-S3")
            val http = validate(network.openConnection(URL("http://$host:8080/stream")) as HttpURLConnection)
            handedOff = true
            return CameraConnection(http) { connectivity.unregisterNetworkCallback(callback) }
        } finally {
            if (registered && !handedOff) connectivity.unregisterNetworkCallback(callback)
        }
    }

    private fun validate(http: HttpURLConnection): HttpURLConnection {
        var successful = false
        try {
            http.connectTimeout = 3_000
            http.readTimeout = 3_000
            http.useCaches = false
            http.instanceFollowRedirects = false
            http.setRequestProperty("Accept", "multipart/x-mixed-replace")
            if (http.responseCode != 200) throw IOException("相機 HTTP ${http.responseCode}")
            if (!http.contentType.orEmpty().startsWith("multipart/x-mixed-replace", true)) {
                throw IOException("相機回傳的不是 MJPEG 串流")
            }
            successful = true
            return http
        } finally {
            if (!successful) http.disconnect()
        }
    }
}
