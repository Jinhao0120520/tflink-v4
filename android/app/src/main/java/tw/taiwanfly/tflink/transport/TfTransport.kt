package tw.taiwanfly.tflink.transport

import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.StateFlow

enum class TransportState {
    DISCONNECTED,
    CONNECTING,
    PERMISSION_REQUIRED,
    CONNECTED,
    ERROR
}

interface TfTransport {
    val name: String
    val isEspNowConstrained: Boolean
    val state: StateFlow<TransportState>
    suspend fun open(): Result<Unit>
    suspend fun sendControlFrame(bytes: ByteArray): Result<Unit>
    fun incomingFrames(): Flow<ByteArray>
    suspend fun close()
}
