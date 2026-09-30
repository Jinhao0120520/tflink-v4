package com.dronecontrol.app.data

import java.io.EOFException
import java.io.IOException
import java.io.InputStream

/** Bounded multipart reader for the ESP32 camera's Content-Length JPEG frames. */
class MjpegFrameReader(private val input: InputStream) {
    fun readFrame(): ByteArray {
        var headerBytes = 0
        var length: Int? = null
        while (true) {
            val line = readLine()
            headerBytes += line.length + 2
            if (headerBytes > MAX_HEADERS) throw IOException("MJPEG headers too large")
            if (line.isEmpty() && length != null) break
            if (line.substringBefore(':').equals("Content-Length", ignoreCase = true)) {
                if (length != null) throw IOException("Duplicate Content-Length")
                length = line.substringAfter(':', "").trim().toIntOrNull()
                    ?: throw IOException("Invalid Content-Length")
                if (length !in 4..MAX_FRAME) throw IOException("JPEG frame size out of bounds")
            }
        }
        val frame = ByteArray(length)
        var offset = 0
        while (offset < frame.size) {
            val read = input.read(frame, offset, frame.size - offset)
            if (read < 0) throw EOFException("Incomplete JPEG frame")
            if (read == 0) throw IOException("Empty stream read")
            offset += read
        }
        if (frame[0] != 0xff.toByte() || frame[1] != 0xd8.toByte() ||
            frame[frame.lastIndex - 1] != 0xff.toByte() || frame.last() != 0xd9.toByte()
        ) throw IOException("Invalid JPEG markers")
        return frame
    }

    private fun readLine(): String {
        val line = StringBuilder()
        while (true) {
            val next = input.read()
            if (next < 0) throw EOFException("Stream closed")
            if (next == 10) return line.toString().removeSuffix("\r")
            if (line.length >= MAX_LINE) throw IOException("MJPEG header line too long")
            line.append(next.toChar())
        }
    }

    companion object {
        const val MAX_FRAME = 1024 * 1024
        private const val MAX_HEADERS = 8192
        private const val MAX_LINE = 1024
    }
}
