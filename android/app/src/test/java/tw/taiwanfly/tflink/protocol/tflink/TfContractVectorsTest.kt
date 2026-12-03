package tw.taiwanfly.tflink.protocol.tflink

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

class TfContractVectorsTest {

    private fun hexToBytes(hex: String): ByteArray {
        require(hex.length % 2 == 0) { "Odd hex length: ${hex.length}" }
        return ByteArray(hex.length / 2) { idx ->
            hex.substring(idx * 2, idx * 2 + 2).toInt(16).toByte()
        }
    }

    private fun bytesToHex(bytes: ByteArray): String =
        bytes.joinToString("") { "%02x".format(it.toInt() and 0xFF) }

    private fun resolveRepoFile(relativePath: String): File {
        val candidates = listOf(
            File(relativePath),
            File("../$relativePath"),
            File("../../$relativePath")
        )
        return candidates.firstOrNull { it.exists() }
            ?: error("Could not locate $relativePath from working directory ${File(".").absolutePath}")
    }

    @Test
    fun `T00 fixture files exist and match asset copy`() {
        val sharedProfile = resolveRepoFile("shared/fixtures/aircraft_4oo.json")
        val assetProfile = resolveRepoFile("android/app/src/main/assets/aircraft_4oo.json")
        val vectorsFile = resolveRepoFile("shared/fixtures/tf_contract_vectors.json")

        assertTrue(sharedProfile.exists())
        assertTrue(assetProfile.exists())
        assertTrue(vectorsFile.exists())
        assertEquals(
            sharedProfile.readText(Charsets.UTF_8).replace("\r\n", "\n"),
            assetProfile.readText(Charsets.UTF_8).replace("\r\n", "\n")
        )
    }

    @Test
    fun `T01 CRC-16 X25 known vector and MAVLink2 CRC difference`() {
        val asciiBytes = "123456789".toByteArray(Charsets.US_ASCII)
        assertEquals(0x906Eu.toUShort(), CrcX25.compute(asciiBytes))

        val sample = byteArrayOf(0x01, 0x02, 0x03, 0x04)
        val x25 = CrcX25.compute(sample)
        val mav = CrcX25.mavlinkCrc(sample, 0, sample.size, crcExtra = 50u)
        assertTrue("TFLink CRC-16/X25 and MAVLink2 CRC must not be identical", x25 != mav)
    }

    @Test
    fun `T01 golden TFLink v0x03 vectors encode and decode identically`() {
        val sessionId = 0x01020304u
        val timestampMs = 123456u

        data class GoldenVector(
            val name: String,
            val type: TfType,
            val senderId: UByte,
            val sequence: UInt,
            val payloadHex: String,
            val frameHex: String
        )

        val vectors = listOf(
            GoldenVector(
                name = "rc_min",
                type = TfType.RC_DATA,
                senderId = TfSenderId.APP.id,
                sequence = 100u,
                payloadHex = "fd1200000affbe460000e705e1055104eb05ffffffffffffffff01014b7b",
                frameHex = "5446030100011e00640000000403020140e20100fd1200000affbe460000e705e1055104eb05ffffffffffffffff01014b7bea25"
            ),
            GoldenVector(
                name = "arm_action",
                type = TfType.ACTION_EVENT,
                senderId = TfSenderId.APP.id,
                sequence = 101u,
                payloadHex = "4e000000fd2000000bffbe4c00000000803f00000000000000000000000000000000000000000000000090010101fed6",
                frameHex = "5446030300013000650000000403020140e201004e000000fd2000000bffbe4c00000000803f00000000000000000000000000000000000000000000000090010101fed61579"
            ),
            GoldenVector(
                name = "mode_althold_with_rc",
                type = TfType.MODE_EVENT,
                senderId = TfSenderId.APP.id,
                sequence = 102u,
                payloadHex = "4d0000002c001e00fd2000000cffbe4c00000000803f000000400000000000000000000000000000000000000000b00001015d91fd1200000affbe460000e705e1055104eb05ffffffffffffffff01014b7b",
                frameHex = "5446030200015200660000000403020140e201004d0000002c001e00fd2000000cffbe4c00000000803f000000400000000000000000000000000000000000000000b00001015d91fd1200000affbe460000e705e1055104eb05ffffffffffffffff01014b7b58d8"
            ),
            GoldenVector(
                name = "emergency_stop",
                type = TfType.EMERGENCY_STOP,
                senderId = TfSenderId.APP.id,
                sequence = 103u,
                payloadHex = "4f000000fd2000000dffbe4c0000000000000098a546000000000000000000000000000000000000000090010101a9c4",
                frameHex = "5446030400013000670000000403020140e201004f000000fd2000000dffbe4c0000000000000098a546000000000000000000000000000000000000000090010101a9c42a7e"
            ),
            GoldenVector(
                name = "telemetry_stream_fragment",
                type = TfType.TELEMETRY_RAW,
                senderId = TfSenderId.AIR.id,
                sequence = 5u,
                payloadHex = "54455354",
                frameHex = "5446031000020400050000000403020140e20100544553546772"
            )
        )

        for (vector in vectors) {
            val payload = hexToBytes(vector.payloadHex)
            val frame = TfFrame(
                type = vector.type,
                flags = 0u,
                senderId = vector.senderId,
                payload = payload,
                sequence = vector.sequence,
                sessionId = sessionId,
                senderMonoMs = timestampMs
            )
            val encoded = TfFrameCodec.encode(frame).getOrThrow()
            assertEquals("Vector ${vector.name} encoded hex mismatch", vector.frameHex, bytesToHex(encoded))

            val decodedFrame = TfFrameCodec.decode(encoded).getOrThrow()
            assertEquals(vector.type, decodedFrame.type)
            assertEquals(vector.senderId, decodedFrame.senderId)
            assertEquals(vector.sequence, decodedFrame.sequence)
            assertEquals(sessionId, decodedFrame.sessionId)
            assertEquals(timestampMs, decodedFrame.senderMonoMs)
            assertArrayEquals(payload, decodedFrame.payload)
        }
    }

    @Test
    fun `T01 payload sub-layouts MODE_EVENT ACTION_EVENT VIDEO_FRAME_CHUNK round-trip`() {
        val modeBytes = hexToBytes("fd2000000cffbe4c00000000803f000000400000000000000000000000000000000000000000b00001015d91")
        val rcBytes = hexToBytes("fd1200000affbe460000e705e1055104eb05ffffffffffffffff01014b7b")
        val modePayload = TfFrameCodec.encodeModeEventPayload(77u, modeBytes, rcBytes)
        assertEquals(
            "4d0000002c001e00fd2000000cffbe4c00000000803f000000400000000000000000000000000000000000000000b00001015d91fd1200000affbe460000e705e1055104eb05ffffffffffffffff01014b7b",
            bytesToHex(modePayload)
        )
        val parsedMode = TfFrameCodec.decodeModeEventPayload(modePayload).getOrThrow()
        assertEquals(77u, parsedMode.actionId)
        assertArrayEquals(modeBytes, parsedMode.commandFrame)
        assertArrayEquals(rcBytes, parsedMode.rcFrame)

        val armBytes = hexToBytes("fd2000000bffbe4c00000000803f00000000000000000000000000000000000000000000000090010101fed6")
        val actionPayload = TfFrameCodec.encodeActionEventPayload(78u, armBytes)
        assertEquals(
            "4e000000fd2000000bffbe4c00000000803f00000000000000000000000000000000000000000000000090010101fed6",
            bytesToHex(actionPayload)
        )
        val parsedAction = TfFrameCodec.decodeActionEventPayload(actionPayload).getOrThrow()
        assertEquals(78u, parsedAction.actionId)
        assertArrayEquals(armBytes, parsedAction.commandFrame)

        val jpegSlice = ByteArray(1150) { 0x58 }
        jpegSlice[0] = 0xFF.toByte()
        jpegSlice[1] = 0xD8.toByte()
        jpegSlice[1148] = 0xFF.toByte()
        jpegSlice[1149] = 0xD9.toByte()
        val videoPayload = TfFrameCodec.encodeVideoChunkPayload(
            frameId = 55u,
            chunkIndex = 0u,
            chunkCount = 2u,
            jpegTotalLength = 2000u,
            captureMonoMs = 123456u,
            jpegSlice = jpegSlice
        )
        val videoFrame = TfFrame(
            type = TfType.VIDEO_FRAME_CHUNK,
            flags = 0u,
            senderId = TfSenderId.AIR.id,
            payload = videoPayload,
            sequence = 20u,
            sessionId = 0x01020304u,
            senderMonoMs = 123456u
        )
        val encodedVideo = TfFrameCodec.encode(videoFrame).getOrThrow()
        assertEquals(1188, encodedVideo.size)
        assertEquals(0xDE.toByte(), encodedVideo[1186])
        assertEquals(0x61.toByte(), encodedVideo[1187])

        val parsedVideo = TfFrameCodec.decodeVideoChunkPayload(videoPayload).getOrThrow()
        assertEquals(55u, parsedVideo.frameId)
        assertEquals(0u.toUShort(), parsedVideo.chunkIndex)
        assertEquals(2u.toUShort(), parsedVideo.chunkCount)
        assertEquals(2000u, parsedVideo.jpegTotalLength)
        assertEquals(123456u, parsedVideo.captureMonoMs)
        assertArrayEquals(jpegSlice, parsedVideo.jpegSlice)
    }

    @Test
    fun `T02 SequenceManager wraparound duplicate and out-of-order rules`() {
        assertTrue(SequenceManager.isStrictlyNewer(101u, 100u))
        assertFalse(SequenceManager.isStrictlyNewer(100u, 100u))
        assertFalse(SequenceManager.isStrictlyNewer(99u, 100u))
        assertTrue(SequenceManager.isStrictlyNewer(0u, 0xFFFFFFFFu))
        assertFalse(SequenceManager.isStrictlyNewer(0xFFFFFFFFu, 0u))

        val sessionId = 0x01020304u
        val mgr = SequenceManager(sessionId = sessionId)
        val sender = TfSenderId.APP.id
        assertTrue(mgr.acceptInbound(sessionId, sender, TfType.RC_DATA, 100u))
        assertFalse(mgr.acceptInbound(sessionId, sender, TfType.RC_DATA, 100u))
        assertFalse(mgr.acceptInbound(sessionId, sender, TfType.RC_DATA, 99u))
        assertTrue(mgr.acceptInbound(sessionId, sender, TfType.RC_DATA, 101u))

        // Wraparound across u32 max on a separate message type stream
        assertTrue(mgr.acceptInbound(sessionId, sender, TfType.TELEMETRY_RAW, 0xFFFFFFFEu))
        assertTrue(mgr.acceptInbound(sessionId, sender, TfType.TELEMETRY_RAW, 0xFFFFFFFFu))
        assertTrue(mgr.acceptInbound(sessionId, sender, TfType.TELEMETRY_RAW, 0u))
        assertTrue(mgr.acceptInbound(sessionId, sender, TfType.TELEMETRY_RAW, 1u))
        assertFalse(mgr.acceptInbound(sessionId, sender, TfType.TELEMETRY_RAW, 0xFFFFFFFFu))
    }

    @Test
    fun `T03 TfFrameCodec rejects corrupted CRC bad magic version flags length and session`() {
        val validBytes = hexToBytes(
            "5446030100011e00640000000403020140e20100fd1200000affbe460000e705e1055104eb05ffffffffffffffff01014b7bea25"
        )

        // 1. Corrupted CRC
        val badCrc = validBytes.clone().also { it[it.lastIndex] = (it.last().toInt() xor 0xFF).toByte() }
        assertTrue(TfFrameCodec.decode(badCrc).exceptionOrNull() is TfCodecError.BadCrc)

        // 2. Bad magic
        val badMagic = validBytes.clone().also { it[0] = 0x00 }
        assertTrue(TfFrameCodec.decode(badMagic).exceptionOrNull() is TfCodecError.BadMagic)

        // 3. Bad version
        val badVer = validBytes.clone().also { it[2] = 0x02 }
        assertTrue(TfFrameCodec.decode(badVer).exceptionOrNull() is TfCodecError.BadVersion)

        // 4. Bad flags
        val badFlags = validBytes.clone().also { it[4] = 0x80.toByte() }
        assertTrue(TfFrameCodec.decode(badFlags).exceptionOrNull() is TfCodecError.BadFlags)

        // 5. Length mismatch
        val badLen = validBytes.copyOf(validBytes.size - 1)
        assertTrue(TfFrameCodec.decode(badLen).exceptionOrNull() is TfCodecError.LengthMismatch)

        // 6. Session zero (recompute CRC so BadSession is reached)
        val zeroSession = validBytes.clone().also {
            it[12] = 0
            it[13] = 0
            it[14] = 0
            it[15] = 0
            val newCrc = CrcX25.compute(it, 0, it.size - 2)
            TfFrameCodec.writeU16Le(it, it.size - 2, newCrc)
        }
        assertTrue(TfFrameCodec.decode(zeroSession).exceptionOrNull() is TfCodecError.BadSession)
    }

    @Test
    fun `T04 UsbCdcFrameCodec handles split and merged USB CDC packets`() {
        val expectedUsbHex = "34005446030100011e00640000000403020140e20100fd1200000affbe460000e705e1055104eb05ffffffffffffffff01014b7bea25"
        val tfFrameBytes = hexToBytes(
            "5446030100011e00640000000403020140e20100fd1200000affbe460000e705e1055104eb05ffffffffffffffff01014b7bea25"
        )
        val frame = TfFrameCodec.decode(tfFrameBytes).getOrThrow()

        val usbWrapped = UsbCdcFrameCodec.encodeUsbCdcFrame(frame).getOrThrow()
        assertEquals(expectedUsbHex, bytesToHex(usbWrapped))

        val codec = UsbCdcFrameCodec()
        // Split across 3 chunks
        val part1 = usbWrapped.copyOfRange(0, 7)
        val part2 = usbWrapped.copyOfRange(7, 29)
        val part3 = usbWrapped.copyOfRange(29, usbWrapped.size)

        assertTrue(codec.feed(part1, nowMonoMs = 10L).isEmpty())
        assertTrue(codec.feed(part2, nowMonoMs = 15L).isEmpty())
        val outSingle = codec.feed(part3, nowMonoMs = 20L)
        assertEquals(1, outSingle.size)
        assertEquals(frame, outSingle[0])

        // Two frames merged into a single USB bulk transfer
        val merged = usbWrapped + usbWrapped
        val outMerged = codec.feed(merged, nowMonoMs = 30L)
        assertEquals(2, outMerged.size)
        assertEquals(frame, outMerged[0])
        assertEquals(frame, outMerged[1])
    }
}
