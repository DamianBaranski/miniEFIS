#include "miniefis/crc32.h"

namespace crc32 {

// Nibble table: 64 bytes of flash, fast enough to check a 56 KB image in a
// few milliseconds at 72 MHz.
static const uint32_t TABLE[16] = {
    0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4, 0x4DB26158, 0x5005713C,
    0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C, 0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C,
};

uint32_t update(uint32_t crc, const uint8_t *data, size_t len)
{
    crc = ~crc;
    while(len--)
    {
        crc ^= *data++;
        crc = (crc >> 4) ^ TABLE[crc & 0x0F];
        crc = (crc >> 4) ^ TABLE[crc & 0x0F];
    }
    return ~crc;
}

} // namespace crc32
