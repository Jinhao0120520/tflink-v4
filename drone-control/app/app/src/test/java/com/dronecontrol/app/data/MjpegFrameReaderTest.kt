package com.dronecontrol.app.data

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertThrows
import org.junit.Test
import java.io.ByteArrayInputStream
import java.io.IOException

class MjpegFrameReaderTest {
    private val jpeg = byteArrayOf(0xff.toByte(), 0xd8.toByte(), 1, 2, 0xff.toByte(), 0xd9.toByte())
    private fun part(header: String = "Content-Length: ${jpeg.size}", data: ByteArray = jpeg) =
        "\r\n--frame\r\nContent-Type: image/jpeg\r\n$header\r\n\r\n".toByteArray() + data

    @Test fun readsConsecutiveFrames() {
        val reader = MjpegFrameReader(ByteArrayInputStream(part() + part()))
        assertArrayEquals(jpeg, reader.readFrame())
        assertArrayEquals(jpeg, reader.readFrame())
    }

    @Test fun handlesFragmentedReadsAndCaseInsensitiveHeaders() {
        val input = object : ByteArrayInputStream(part("content-length: 6")) {
            override fun read(bytes: ByteArray, off: Int, len: Int): Int = super.read(bytes, off, minOf(1, len))
        }
        assertArrayEquals(jpeg, MjpegFrameReader(input).readFrame())
    }

    @Test fun rejectsInvalidAndOversizeLengths() {
        listOf("-1", "0", "3", "999999999", "abc", "1048577").forEach { size ->
            assertThrows(IOException::class.java) {
                MjpegFrameReader(ByteArrayInputStream(part("Content-Length: $size"))).readFrame()
            }
        }
    }

    @Test fun rejectsTruncatedFrame() {
        assertThrows(IOException::class.java) {
            MjpegFrameReader(ByteArrayInputStream(part(data = jpeg.copyOf(3)))).readFrame()
        }
    }

    @Test fun rejectsInvalidJpeg() {
        assertThrows(IOException::class.java) {
            MjpegFrameReader(ByteArrayInputStream(part(data = ByteArray(6)))).readFrame()
        }
    }

    @Test fun rejectsUnboundedHeaders() {
        assertThrows(IOException::class.java) {
            MjpegFrameReader(ByteArrayInputStream("x".repeat(1025).toByteArray())).readFrame()
        }
        assertThrows(IOException::class.java) {
            MjpegFrameReader(ByteArrayInputStream("x\r\n".repeat(3000).toByteArray())).readFrame()
        }
    }

    @Test fun rejectsDuplicateLength() {
        assertThrows(IOException::class.java) {
            MjpegFrameReader(ByteArrayInputStream(part("Content-Length: 6\r\nContent-Length: 6"))).readFrame()
        }
    }
}
