package tw.taiwanfly.tflink.transport

import android.net.Network
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.channels.BufferOverflow
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import tw.taiwanfly.tflink.protocol.tflink.TfFrame
import tw.taiwanfly.tflink.protocol.tflink.TfSenderId
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress
import java.net.InetSocketAddress

/**
 * Auto-discovery snapshot of the Air XIAO S3, learned purely from received TFLink AIR frames
 * (the S3 broadcasts TELEMETRY_RAW / VIDEO_FRAME_CHUNK to 192.168.4.255 from boot).
 */
data class UdpDiscovery(
    val airHost: String? = null,
    val telemetryPort: Int = 17302,
    val videoPort: Int = 17303,
    val controlPort: Int = 17301,
    val telemetryPackets: Long = 0L,
    val videoPackets: Long = 0L,
    val lastTelemetryRxMs: Long = 0L,
    val lastVideoRxMs: Long = 0L
)

/**
 * Wi-Fi UDP transport for Air XIAO ESP32-S3 SoftAP (§4.1, §11.2, P05):
 * - Control TX -> 192.168.4.1:17301
 * - Telemetry RX <- UDP 17302
 * - Video RX <- UDP 17303 (up to 1200 bytes datagram)
 * - Binds individual DatagramSockets to the provided Android Wi-Fi [Network] (if available)
 *   without calling ConnectivityManager.bindProcessToNetwork, preserving cellular internet for map tiles.
 * - Auto-discovers the S3 IP from the source address of received TFLink AIR frames; control TX
 *   then targets the discovered IP (falls back to [airHost] until something is heard).
 */
class UdpTransport(
    private val airHost: String = "192.168.4.1",
    private val controlPort: Int = 17301,
    private val telemetryPort: Int = 17302,
    private val videoPort: Int = 17303,
    private val wifiNetworkProvider: () -> Network? = { null },
    private val externalScope: CoroutineScope = CoroutineScope(SupervisorJob() + Dispatchers.IO),
    private val multicastLockProvider: () -> MulticastLockHandle? = { null }
) : TfTransport {

    /** Minimal wrapper so the JVM unit tests never touch android.net.wifi.WifiManager. */
    interface MulticastLockHandle {
        fun acquire()
        fun release()
    }

    override val name: String = "WIFI_UDP"
    override val isEspNowConstrained: Boolean = false

    private val _state = MutableStateFlow(TransportState.DISCONNECTED)
    override val state: StateFlow<TransportState> = _state.asStateFlow()

    private val _discovery = MutableStateFlow(
        UdpDiscovery(telemetryPort = telemetryPort, videoPort = videoPort, controlPort = controlPort)
    )
    val discovery: StateFlow<UdpDiscovery> = _discovery.asStateFlow()

    private val _incoming = MutableSharedFlow<ByteArray>(
        replay = 0,
        extraBufferCapacity = 64,
        onBufferOverflow = BufferOverflow.DROP_OLDEST
    )

    private var controlSocket: DatagramSocket? = null
    private var telemetrySocket: DatagramSocket? = null
    private var videoSocket: DatagramSocket? = null
    private var rxJobs: List<Job> = emptyList()
    private var multicastLock: MulticastLockHandle? = null

    override suspend fun open(): Result<Unit> = withContext(Dispatchers.IO) {
        runCatching {
            close()
            _state.value = TransportState.CONNECTING
            val wifiNet = wifiNetworkProvider()
            multicastLock = runCatching { multicastLockProvider()?.also { it.acquire() } }.getOrNull()

            val ctrlSock = DatagramSocket(null).apply {
                reuseAddress = true
                bind(InetSocketAddress(0))
                wifiNet?.bindSocket(this)
            }
            val telemSock = DatagramSocket(null).apply {
                reuseAddress = true
                broadcast = true
                bind(InetSocketAddress(telemetryPort))
                wifiNet?.bindSocket(this)
            }
            val vidSock = DatagramSocket(null).apply {
                reuseAddress = true
                broadcast = true
                bind(InetSocketAddress(videoPort))
                wifiNet?.bindSocket(this)
            }

            controlSocket = ctrlSock
            telemetrySocket = telemSock
            videoSocket = vidSock

            val j1 = startRxLoop(telemSock, TfFrame.MAX_CONTROL_FRAME_BYTES, isVideo = false)
            val j2 = startRxLoop(vidSock, TfFrame.MAX_VIDEO_FRAME_BYTES, isVideo = true)
            rxJobs = listOf(j1, j2)
            _state.value = TransportState.CONNECTED
        }.onFailure {
            _state.value = TransportState.ERROR
        }
    }

    private fun startRxLoop(socket: DatagramSocket, maxDatagramBytes: Int, isVideo: Boolean): Job {
        return externalScope.launch(Dispatchers.IO) {
            val buf = ByteArray(maxDatagramBytes)
            while (isActive && !socket.isClosed) {
                try {
                    val pkt = DatagramPacket(buf, buf.size)
                    socket.receive(pkt)
                    if (pkt.length >= TfFrame.OVERHEAD_BYTES) {
                        val copy = buf.copyOfRange(pkt.offset, pkt.offset + pkt.length)
                        if (looksLikeAirFrame(copy)) {
                            recordDiscovery(pkt.address, isVideo)
                        }
                        _incoming.tryEmit(copy)
                    }
                } catch (_: Throwable) {
                    if (socket.isClosed) break
                }
            }
        }
    }

    /** Cheap pre-check (magic "TF", version 3, sender AIR) before trusting the source IP. */
    private fun looksLikeAirFrame(b: ByteArray): Boolean =
        b.size >= 6 &&
            b[0] == 'T'.code.toByte() &&
            b[1] == 'F'.code.toByte() &&
            b[2] == 0x03.toByte() &&
            b[5] == TfSenderId.AIR.id.toByte()

    private fun recordDiscovery(src: InetAddress?, isVideo: Boolean) {
        val host = src?.hostAddress ?: return
        val now = System.nanoTime() / 1_000_000L
        val cur = _discovery.value
        _discovery.value = if (isVideo) {
            cur.copy(airHost = host, videoPackets = cur.videoPackets + 1, lastVideoRxMs = now)
        } else {
            cur.copy(airHost = host, telemetryPackets = cur.telemetryPackets + 1, lastTelemetryRxMs = now)
        }
    }

    override suspend fun sendControlFrame(bytes: ByteArray): Result<Unit> = withContext(Dispatchers.IO) {
        runCatching {
            val sock = controlSocket ?: error("UDP controlSocket is not open")
            // Defensive copy of ByteArray snapshot per §11.4
            val snapshot = bytes.copyOf()
            val targetAddr = InetAddress.getByName(_discovery.value.airHost ?: airHost)
            val packet = DatagramPacket(snapshot, snapshot.size, targetAddr, controlPort)
            sock.send(packet)
        }
    }

    override fun incomingFrames(): Flow<ByteArray> = _incoming.asSharedFlow()

    override suspend fun close() = withContext(Dispatchers.IO) {
        rxJobs.forEach { it.cancel() }
        rxJobs = emptyList()
        runCatching { controlSocket?.close() }
        runCatching { telemetrySocket?.close() }
        runCatching { videoSocket?.close() }
        runCatching { multicastLock?.release() }
        multicastLock = null
        controlSocket = null
        telemetrySocket = null
        videoSocket = null
        _state.value = TransportState.DISCONNECTED
    }
}
