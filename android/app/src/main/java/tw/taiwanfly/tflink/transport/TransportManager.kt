package tw.taiwanfly.tflink.transport

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import tw.taiwanfly.tflink.data.PreferredControlTransport
import tw.taiwanfly.tflink.protocol.tflink.TfFrame
import tw.taiwanfly.tflink.protocol.tflink.TfFrameCodec
import tw.taiwanfly.tflink.protocol.tflink.TfType

/**
 * Enforces single-control-transport ownership while allowing passive UDP 17303 video reception
 * when control is routed over USB ESP-NOW (§9.4, §16.2, P06, T05).
 */
class TransportManager(
    var activeSessionId: UInt,
    private val udpTransport: TfTransport,
    private val usbEspNowTransport: TfTransport,
    private val sitlMockTransport: TfTransport
) {
    init {
        require(activeSessionId != 0u) { "activeSessionId must be non-zero" }
    }

    private val _selectedMode = MutableStateFlow(PreferredControlTransport.WIFI_UDP)
    val selectedMode: StateFlow<PreferredControlTransport> = _selectedMode.asStateFlow()

    val activeControlTransport: TfTransport
        get() = when (_selectedMode.value) {
            PreferredControlTransport.WIFI_UDP -> udpTransport
            PreferredControlTransport.USB_ESPNOW -> usbEspNowTransport
            PreferredControlTransport.SITL_MOCK -> sitlMockTransport
        }

    /**
     * Switches the active control transport and rotates to a new sessionId per §16.2 so stale frames
     * on the previous transport cannot inject control commands.
     */
    suspend fun switchControlTransport(newMode: PreferredControlTransport, newSessionId: UInt) {
        require(newSessionId != 0u) { "newSessionId must be non-zero" }
        if (_selectedMode.value != newMode) {
            activeControlTransport.close()
            activeSessionId = newSessionId
            _selectedMode.value = newMode
            activeControlTransport.open()
        }
    }

    suspend fun sendControlFrame(bytes: ByteArray): Result<Unit> {
        return activeControlTransport.sendControlFrame(bytes)
    }

    /**
     * Validates that an inbound frame belongs to the currently authorized sessionId (T05).
     * Passive VIDEO_FRAME_CHUNK (0x20) from Wi-Fi UDP is permitted even when control is on USB_ESPNOW (§9.4).
     */
    fun isAuthorizedInboundFrame(frame: TfFrame, sourceTransportName: String): Boolean {
        val sessionOk = frame.sessionId == activeSessionId ||
            (frame.senderId == tw.taiwanfly.tflink.protocol.tflink.TfSenderId.AIR.id && frame.sessionId == READONLY_BROADCAST_SESSION_ID)
        if (!sessionOk) {
            return false
        }
        if (frame.type == TfType.VIDEO_FRAME_CHUNK) {
            return sourceTransportName == udpTransport.name || sourceTransportName == sitlMockTransport.name
        }
        return sourceTransportName == activeControlTransport.name
    }

    companion object {
        const val READONLY_BROADCAST_SESSION_ID: UInt = 0x01020304u
    }

    fun decodeAuthorizedInbound(rawBytes: ByteArray, sourceTransportName: String): TfFrame? {
        val espNowOnly = sourceTransportName == usbEspNowTransport.name
        val decoded = TfFrameCodec.decode(rawBytes, espNowOnly = espNowOnly).getOrNull() ?: return null
        return if (isAuthorizedInboundFrame(decoded, sourceTransportName)) decoded else null
    }
}
