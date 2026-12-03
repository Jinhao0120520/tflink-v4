package tw.taiwanfly.tflink.transport

import android.app.PendingIntent
import android.content.Context
import android.content.Intent
import android.hardware.usb.UsbConstants
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbEndpoint
import android.hardware.usb.UsbInterface
import android.hardware.usb.UsbManager
import kotlinx.coroutines.channels.BufferOverflow
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import tw.taiwanfly.tflink.protocol.tflink.TfFrame
import tw.taiwanfly.tflink.protocol.tflink.TfFrameCodec
import tw.taiwanfly.tflink.protocol.tflink.TfType
import tw.taiwanfly.tflink.protocol.tflink.UsbCdcFrameCodec

/**
 * Abstraction over Android UsbManager / UsbDeviceConnection so USB CDC framing, permission guards,
 * and hot-plug disconnect/reconnect recovery can be unit-tested on JVM and run on Android hardware (§12.2, P06).
 */
interface UsbSerialEndpoint {
    fun isDevicePresent(): Boolean
    fun hasPermission(): Boolean
    fun requestPermission()
    fun openEndpoint(): Boolean
    fun writeBulk(bytes: ByteArray): Int
    fun readBulk(buffer: ByteArray, timeoutMs: Int = 20): Int = -1
    fun closeEndpoint()
}

object NoOpUsbSerialEndpoint : UsbSerialEndpoint {
    override fun isDevicePresent(): Boolean = false
    override fun hasPermission(): Boolean = false
    override fun requestPermission() = Unit
    override fun openEndpoint(): Boolean = false
    override fun writeBulk(bytes: ByteArray): Int = -1
    override fun closeEndpoint() = Unit
}

class AndroidUsbSerialEndpoint(
    private val context: Context,
    private val vendorId: Int = 0x303A // Espressif Systems TinyUSB VID
) : UsbSerialEndpoint {
    private val usbManager: UsbManager? =
        context.getSystemService(Context.USB_SERVICE) as? UsbManager

    private var connection: UsbDeviceConnection? = null
    private var dataInterface: UsbInterface? = null
    private var bulkOut: UsbEndpoint? = null
    private var bulkIn: UsbEndpoint? = null

    private fun findEspBridgeDevice(): UsbDevice? {
        val list = usbManager?.deviceList ?: return null
        return list.values.firstOrNull { it.vendorId == vendorId } ?: list.values.firstOrNull()
    }

    override fun isDevicePresent(): Boolean = findEspBridgeDevice() != null

    override fun hasPermission(): Boolean {
        val dev = findEspBridgeDevice() ?: return false
        return usbManager?.hasPermission(dev) == true
    }

    override fun requestPermission() {
        val dev = findEspBridgeDevice() ?: return
        val pi = PendingIntent.getBroadcast(
            context,
            0,
            Intent("tw.taiwanfly.tflink.USB_PERMISSION"),
            PendingIntent.FLAG_IMMUTABLE
        )
        usbManager?.requestPermission(dev, pi)
    }

    override fun openEndpoint(): Boolean {
        val dev = findEspBridgeDevice() ?: return false
        val conn = usbManager?.openDevice(dev) ?: return false
        for (i in 0 until dev.interfaceCount) {
            val intf = dev.getInterface(i)
            var foundIn: UsbEndpoint? = null
            var foundOut: UsbEndpoint? = null
            for (e in 0 until intf.endpointCount) {
                val ep = intf.getEndpoint(e)
                if (ep.type == UsbConstants.USB_ENDPOINT_XFER_BULK) {
                    if (ep.direction == UsbConstants.USB_DIR_IN) foundIn = ep
                    if (ep.direction == UsbConstants.USB_DIR_OUT) foundOut = ep
                }
            }
            if (foundIn != null && foundOut != null && conn.claimInterface(intf, true)) {
                connection = conn
                dataInterface = intf
                bulkIn = foundIn
                bulkOut = foundOut
                return true
            }
        }
        conn.close()
        return false
    }

    override fun writeBulk(bytes: ByteArray): Int {
        val conn = connection ?: return -1
        val out = bulkOut ?: return -1
        return conn.bulkTransfer(out, bytes, bytes.size, 50)
    }

    override fun readBulk(buffer: ByteArray, timeoutMs: Int): Int {
        val conn = connection ?: return -1
        val inp = bulkIn ?: return -1
        return conn.bulkTransfer(inp, buffer, buffer.size, timeoutMs)
    }

    override fun closeEndpoint() {
        runCatching {
            dataInterface?.let { connection?.releaseInterface(it) }
            connection?.close()
        }
        dataInterface = null
        bulkIn = null
        bulkOut = null
        connection = null
    }
}

class UsbCdcTransport(
    private val endpoint: UsbSerialEndpoint = NoOpUsbSerialEndpoint,
    private val cdcCodec: UsbCdcFrameCodec = UsbCdcFrameCodec()
) : TfTransport {

    override val name: String = "USB_ESPNOW"
    override val isEspNowConstrained: Boolean = true

    private val _state = MutableStateFlow(TransportState.DISCONNECTED)
    override val state: StateFlow<TransportState> = _state.asStateFlow()

    private val _incoming = MutableSharedFlow<ByteArray>(
        replay = 0,
        extraBufferCapacity = 64,
        onBufferOverflow = BufferOverflow.DROP_OLDEST
    )

    private var rxJob: kotlinx.coroutines.Job? = null
    private val ioScope = kotlinx.coroutines.CoroutineScope(
        kotlinx.coroutines.SupervisorJob() + kotlinx.coroutines.Dispatchers.IO
    )

    override suspend fun open(): Result<Unit> = runCatching {
        rxJob?.cancel()
        rxJob = null
        if (!endpoint.isDevicePresent()) {
            _state.value = TransportState.DISCONNECTED
            error("Ground USB ESP32-S3 bridge not attached")
        }
        if (!endpoint.hasPermission()) {
            _state.value = TransportState.PERMISSION_REQUIRED
            endpoint.requestPermission()
            error("USB Host runtime permission required")
        }
        _state.value = TransportState.CONNECTING
        cdcCodec.reset()
        if (!endpoint.openEndpoint()) {
            _state.value = TransportState.ERROR
            error("Failed to open USB CDC bulk endpoints")
        }
        _state.value = TransportState.CONNECTED
        if (endpoint is AndroidUsbSerialEndpoint) {
            rxJob = ioScope.launch {
                val buf = ByteArray(512)
                while (isActive && _state.value == TransportState.CONNECTED) {
                    val n = runCatching { endpoint.readBulk(buf, 20) }.getOrDefault(-1)
                    if (n > 0) {
                        val slice = buf.copyOfRange(0, n)
                        onUsbBytesReceived(slice, tw.taiwanfly.tflink.diagnostics.SystemMonotonicClock.elapsedMs())
                    } else {
                        kotlinx.coroutines.delay(4)
                    }
                }
            }
        }
    }

    override suspend fun sendControlFrame(bytes: ByteArray): Result<Unit> = runCatching {
        if (_state.value != TransportState.CONNECTED) {
            error("USB CDC transport is not connected (${_state.value})")
        }
        if (bytes.size < TfFrame.OVERHEAD_BYTES || bytes.size > TfFrame.MAX_CONTROL_FRAME_BYTES) {
            error("ESP-NOW USB bridge frame size ${bytes.size} out of bounds (22..250)")
        }
        // Reject VIDEO_FRAME_CHUNK (0x20) over USB ESP-NOW bridge (§9.7)
        val typeId = bytes[3].toInt() and 0xFF
        if (typeId == TfType.VIDEO_FRAME_CHUNK.id) {
            error("VIDEO_FRAME_CHUNK (0x20) is forbidden over USB ESP-NOW bridge")
        }

        val framed = ByteArray(2 + bytes.size)
        TfFrameCodec.writeU16Le(framed, 0, bytes.size.toUShort())
        bytes.copyInto(framed, destinationOffset = 2)

        val written = endpoint.writeBulk(framed)
        if (written != framed.size) {
            _state.value = TransportState.ERROR
            error("USB bulk write incomplete ($written/${framed.size})")
        }
    }

    /**
     * Feeds raw bytes read from the USB CDC IN bulk endpoint into the stateful 2-byte LE length parser (T04).
     */
    fun onUsbBytesReceived(rawUsbChunk: ByteArray, nowMonoMs: Long): List<TfFrame> {
        val frames = cdcCodec.feed(rawUsbChunk, nowMonoMs = nowMonoMs)
        for (f in frames) {
            TfFrameCodec.encode(f, espNowOnly = true).onSuccess { encoded ->
                _incoming.tryEmit(encoded)
            }
        }
        return frames
    }

    fun onUsbDetached() {
        rxJob?.cancel()
        rxJob = null
        cdcCodec.reset()
        endpoint.closeEndpoint()
        _state.value = TransportState.DISCONNECTED
    }

    override fun incomingFrames(): Flow<ByteArray> = _incoming.asSharedFlow()

    override suspend fun close() {
        rxJob?.cancel()
        rxJob = null
        cdcCodec.reset()
        endpoint.closeEndpoint()
        _state.value = TransportState.DISCONNECTED
    }
}
