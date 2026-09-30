package com.dronecontrol.app.data

import android.os.SystemClock
import com.dronecontrol.app.model.ControlState
import com.dronecontrol.app.model.SafetyCommand
import com.dronecontrol.app.model.Severity
import com.dronecontrol.app.model.StatusMessage
import com.dronecontrol.app.model.Telemetry
import com.dronecontrol.app.protocol.ControlPacketEncoder
import com.dronecontrol.app.protocol.MavlinkTelemetryParser
import kotlinx.coroutines.CoroutineDispatcher
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.withContext
import java.io.IOException
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.Inet4Address
import java.net.InetAddress
import java.net.NetworkInterface
import java.net.SocketTimeoutException
import java.util.concurrent.atomic.AtomicInteger

class DroneLinkRepository(
    private val port: Int = 14560,
    private val ioDispatcher: CoroutineDispatcher = Dispatchers.IO,
    private val onMessage: (StatusMessage) -> Unit = {},
    private val onTelemetry: (Telemetry) -> Unit = {},
) {
    private val sequence = AtomicInteger(0)
    @Volatile private var controlState = ControlState()

    fun updateControl(state: ControlState) {
        controlState = state
    }

    suspend fun runControlLoop() = withContext(ioDispatcher) {
        while (isActive) {
            try {
                DatagramSocket().use { socket ->
                    var currentHost = ""
                    var address = InetAddress.getByName(DroneEndpoint.DEFAULT_HOST)
                    while (isActive) {
                        val selectedHost = DroneEndpoint.host.value
                        if (selectedHost != currentHost) {
                            address = InetAddress.getByName(selectedHost)
                            currentHost = selectedHost
                        }
                        val bytes = ControlPacketEncoder.encode(
                            sequence.getAndIncrement().toUInt(),
                            SystemClock.elapsedRealtime(),
                            controlState,
                        )
                        socket.send(DatagramPacket(bytes, bytes.size, address, port))
                        delay(20) // 50 Hz；正式版應記錄 jitter 並採固定時基補償。
                    }
                }
            } catch (error: IOException) {
                onMessage(StatusMessage(Severity.ERROR, "[控制] ${connectionErrorMessage(error)}；正在重試"))
                // Loss of Wi-Fi must not crash the UI/video player.
                delay(1_000)
            } catch (error: SecurityException) {
                onMessage(StatusMessage(Severity.ERROR, "[控制] ${connectionErrorMessage(error)}"))
                // Android 17 may still be awaiting local-network permission.
                delay(1_000)
            }
        }
    }

    suspend fun runDiscoveryLoop() = withContext(ioDispatcher) {
        var lastReportedHost = ""
        while (isActive) {
            try {
                DatagramSocket().use { socket ->
                    socket.broadcast = true
                    socket.soTimeout = 1_500
                    val request = DISCOVERY_REQUEST.toByteArray(Charsets.US_ASCII)
                    discoveryTargets().forEach { target ->
                        runCatching {
                            socket.send(DatagramPacket(request, request.size, target, DISCOVERY_PORT))
                        }
                    }
                    val responseBytes = ByteArray(256)
                    val response = DatagramPacket(responseBytes, responseBytes.size)
                    socket.receive(response)
                    val text = String(response.data, response.offset, response.length, Charsets.US_ASCII)
                    if (text.startsWith(DISCOVERY_RESPONSE)) {
                        val foundHost = response.address.hostAddress ?: throw IOException("S3 回覆沒有 IP")
                        DroneEndpoint.update(foundHost)
                        if (foundHost != lastReportedHost) {
                            lastReportedHost = foundHost
                            onMessage(StatusMessage(Severity.INFO, "[網路] 已找到 ESP32-S3：$foundHost"))
                        }
                    }
                }
            } catch (_: SocketTimeoutException) {
                // Normal while S3 is rebooting or joining the saved hotspot.
            } catch (error: IOException) {
                onMessage(StatusMessage(Severity.WARNING, "[網路] 搜尋 ESP32-S3：" + connectionErrorMessage(error)))
            } catch (error: SecurityException) {
                onMessage(StatusMessage(Severity.ERROR, "[權限] " + connectionErrorMessage(error)))
            }
            delay(2_000)
        }
    }

    suspend fun runTelemetryLoop() = withContext(ioDispatcher) {
        val parser = MavlinkTelemetryParser()
        while (isActive) {
            try {
                DatagramSocket(TELEMETRY_PORT).use { socket ->
                    socket.soTimeout = 1_000
                    val bytes = ByteArray(2048)
                    while (isActive) {
                        try {
                            val packet = DatagramPacket(bytes, bytes.size)
                            socket.receive(packet)
                            val now = SystemClock.elapsedRealtime()
                            parser.feed(packet.data.copyOfRange(packet.offset, packet.offset + packet.length), now)
                                ?.let(onTelemetry)
                        } catch (_: SocketTimeoutException) {
                            val lastHeartbeat = parser.lastHeartbeatElapsedMs
                            if (lastHeartbeat > 0 && SystemClock.elapsedRealtime() - lastHeartbeat > 3_000) {
                                onTelemetry(parser.disconnected())
                            }
                        }
                    }
                }
            } catch (error: IOException) {
                onMessage(StatusMessage(Severity.ERROR, "[MAVLink] " + connectionErrorMessage(error) + "；正在重試"))
                delay(1_000)
            } catch (error: SecurityException) {
                onMessage(StatusMessage(Severity.ERROR, "[權限] " + connectionErrorMessage(error)))
                delay(1_000)
            }
        }
    }

    suspend fun sendSafetyCommand(command: SafetyCommand) = withContext(ioDispatcher) {
        // TODO: 實作具 commandId、ACK、去重與有限重試的可靠事件封包。
        require(command in SafetyCommand.entries)
    }

    private fun discoveryTargets(): Set<InetAddress> {
        val targets = linkedSetOf(
            InetAddress.getByName("255.255.255.255"),
            InetAddress.getByName(DroneEndpoint.DEFAULT_HOST),
        )
        NetworkInterface.getNetworkInterfaces()?.toList().orEmpty().forEach { network ->
            if (network.isUp && !network.isLoopback) {
                network.interfaceAddresses.forEach { interfaceAddress ->
                    interfaceAddress.broadcast?.let(targets::add)
                    val local = interfaceAddress.address
                    if (local is Inet4Address && local.isSiteLocalAddress) {
                        val octets = local.address
                        val localLast = octets[3].toInt() and 0xff
                        for (last in 1..254) {
                            if (last != localLast) {
                                targets += InetAddress.getByAddress(
                                    byteArrayOf(octets[0], octets[1], octets[2], last.toByte()),
                                )
                            }
                        }
                    }
                }
            }
        }
        return targets
    }

    companion object {
        private const val DISCOVERY_PORT = 14559
        private const val TELEMETRY_PORT = 14550
        private const val DISCOVERY_REQUEST = "DRONE_DISCOVER_V1"
        private const val DISCOVERY_RESPONSE = "DRONE_S3_V1"
    }
}
