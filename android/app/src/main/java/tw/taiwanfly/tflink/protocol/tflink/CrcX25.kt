package tw.taiwanfly.tflink.protocol.tflink

object CrcX25 {
    private const val INIT_VALUE: Int = 0xFFFF
    private const val REFLECTED_POLY: Int = 0x8408
    private const val FINAL_XOR: Int = 0xFFFF

    /**
     * Raw X.25 CRC-16 accumulator (init=0xFFFF, reflected poly=0x8408, xorout=0x0000).
     * Used by MAVLink 2 checksums (when combined with CRC_EXTRA) and as the base for TFLink CRC.
     */
    fun accumulate(bytes: ByteArray, offset: Int = 0, length: Int = bytes.size - offset): UShort {
        require(offset >= 0 && length >= 0 && offset + length <= bytes.size) {
            "Invalid slice offset=$offset length=$length size=${bytes.size}"
        }
        var crc = INIT_VALUE
        for (i in offset until (offset + length)) {
            crc = crc xor (bytes[i].toInt() and 0xFF)
            for (bit in 0 until 8) {
                crc = if ((crc and 1) != 0) {
                    (crc ushr 1) xor REFLECTED_POLY
                } else {
                    crc ushr 1
                }
            }
        }
        return (crc and 0xFFFF).toUShort()
    }

    /**
     * MAVLink 2 X.25 checksum over bytes[offset..offset+length-1] followed by crcExtra.
     * Note: MAVLink 2 does NOT apply final XOR 0xFFFF.
     */
    fun mavlinkCrc(bytes: ByteArray, offset: Int, length: Int, crcExtra: UByte): UShort {
        val baseCrc = accumulate(bytes, offset, length).toInt()
        var crc = baseCrc xor (crcExtra.toInt() and 0xFF)
        for (bit in 0 until 8) {
            crc = if ((crc and 1) != 0) {
                (crc ushr 1) xor REFLECTED_POLY
            } else {
                crc ushr 1
            }
        }
        return (crc and 0xFFFF).toUShort()
    }

    /**
     * TFLink outer frame CRC-16/X25 (init=0xFFFF, reflected poly=0x8408, xorout=0xFFFF).
     * Known reference vector: ASCII "123456789" -> 0x906E.
     */
    fun compute(bytes: ByteArray, offset: Int = 0, length: Int = bytes.size - offset): UShort {
        val raw = accumulate(bytes, offset, length).toInt()
        return ((raw xor FINAL_XOR) and 0xFFFF).toUShort()
    }
}
