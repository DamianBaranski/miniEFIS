// CRC-32 as used by zlib, Ethernet and Python's binascii.crc32
// (reflected, polynomial 0xEDB88320, initial and final XOR 0xFFFFFFFF).
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace crc32 {

// Start with crc = 0 and feed the data in pieces; the result of each call
// is the CRC of everything so far.
uint32_t update(uint32_t crc, const uint8_t *data, size_t len);

inline uint32_t compute(const uint8_t *data, size_t len) { return update(0, data, len); }

} // namespace crc32
