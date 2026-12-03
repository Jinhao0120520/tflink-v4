#pragma once
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Compute raw X.25 CRC-16 accumulator (init=0xFFFF, reflected poly=0x8408, no final XOR).
 * Used as the building block for both MAVLink 2 checksums and TFLink CRC-16/X25.
 */
uint16_t tf_crc16_x25_Accumulator(const uint8_t *data, size_t len);

/**
 * Compute TFLink outer frame CRC-16/X25 (init=0xFFFF, reflected poly=0x8408, xorout=0xFFFF).
 * Known test vector: ASCII "123456789" -> 0x906E.
 */
uint16_t tf_crc16_x25(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif
