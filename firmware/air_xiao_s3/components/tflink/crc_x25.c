#include "crc_x25.h"

uint16_t tf_crc16_x25_Accumulator(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFu;
    if (data == NULL && len > 0u) {
        return 0u;
    }
    for (size_t i = 0u; i < len; ++i) {
        crc ^= (uint16_t)data[i];
        for (unsigned int bit = 0u; bit < 8u; ++bit) {
            if ((crc & 0x0001u) != 0u) {
                crc = (uint16_t)((crc >> 1u) ^ 0x8408u);
            } else {
                crc = (uint16_t)(crc >> 1u);
            }
        }
    }
    return crc;
}

uint16_t tf_crc16_x25(const uint8_t *data, size_t len) {
    return (uint16_t)(tf_crc16_x25_Accumulator(data, len) ^ 0xFFFFu);
}
