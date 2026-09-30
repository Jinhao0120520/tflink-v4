package com.dronecontrol.app.data

import android.content.Context
import android.net.ConnectivityManager
import android.net.LinkProperties
import android.net.Network
import android.net.NetworkCapabilities
import android.net.NetworkRequest
import com.dronecontrol.app.model.DeviceConfig
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.withTimeoutOrNull
import org.json.JSONObject
import java.io.IOException
import java.net.HttpURLConnection
import java.net.InetAddress
import java.net.URL

class EspConfigClient(context: Context) {
    private val connectivity = context.getSystemService(ConnectivityManager::class.java)

    suspend fun save(config: DeviceConfig) {
        connectWithWifiFallback(
            defaultConnection = { post(URL(CONFIG_URL).openConnection() as HttpURLConnection, config) },
            wifiConnection = { postOnRequestedWifi(config) },
            onFallback = {},
        )
    }

    private suspend fun postOnRequestedWifi(config: DeviceConfig) {
        val result = CompletableDeferred<Network>()
        val target = InetAddress.getByName(CONFIG_HOST)
        val callback = object : ConnectivityManager.NetworkCallback() {
            override fun onLinkPropertiesChanged(network: Network, properties: LinkProperties) {
                if (properties.routes.any { it.destination.prefixLength > 0 && it.matches(target) }) {
                    result.complete(network)
                }
            }
            override fun onUnavailable() {
                result.completeExceptionally(IOException("找不到 DroneControl-S3 熱點"))
            }
        }
        val request = NetworkRequest.Builder()
            .addTransportType(NetworkCapabilities.TRANSPORT_WIFI)
            .addCapability(NetworkCapabilities.NET_CAPABILITY_NOT_RESTRICTED)
            .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)
            .build()
        connectivity.requestNetwork(request, callback, 5_000)
        try {
            val network = withTimeoutOrNull(5_500) { result.await() }
                ?: throw IOException("未取得 S3 設定路由")
            post(network.openConnection(URL(CONFIG_URL)) as HttpURLConnection, config)
        } finally {
            connectivity.unregisterNetworkCallback(callback)
        }
    }

    private fun post(http: HttpURLConnection, config: DeviceConfig) {
        try {
            val body = config.toJson().toByteArray(Charsets.UTF_8)
            http.requestMethod = "POST"
            http.connectTimeout = 4_000
            http.readTimeout = 5_000
            http.doOutput = true
            http.useCaches = false
            http.instanceFollowRedirects = false
            http.setRequestProperty("Content-Type", "application/json; charset=utf-8")
            http.setRequestProperty("Accept", "application/json")
            http.setRequestProperty("X-Drone-Key", DEVICE_PAIRING_KEY)
            http.setFixedLengthStreamingMode(body.size)
            http.outputStream.use { it.write(body) }
            val responseCode = http.responseCode
            val responseText = (if (responseCode in 200..299) http.inputStream else http.errorStream)
                ?.bufferedReader()?.use { it.readText() }.orEmpty()
            if (responseCode !in 200..299) throw IOException("ESP32 HTTP $responseCode：$responseText")
            if (!JSONObject(responseText).optBoolean("ok", false)) throw IOException("ESP32 未確認設定")
        } finally {
            http.disconnect()
        }
    }

    companion object {
        private const val CONFIG_HOST = "192.168.4.1"
        private const val CONFIG_URL = "http://$CONFIG_HOST:8081/config"
        private const val DEVICE_PAIRING_KEY = "DroneCam1234"
    }
}