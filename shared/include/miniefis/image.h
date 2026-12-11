// The application image as the bootloader sees it: memory map, the header
// at offset 0x100 and the validity check. Portable (host tests use it).
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace image {

constexpr uint32_t FLASH_START = 0x08000000;
constexpr uint32_t RAM_START = 0x20000000;
constexpr uint32_t RAM_SIZE = 20 * 1024;
constexpr uint32_t PAGE_SIZE = 1024;           // medium density F103
constexpr uint32_t HEADER_OFFSET = 0x100;
constexpr uint32_t HEADER_MAGIC = 0x5346454D;  // "MEFS" little-endian
constexpr uint16_t HEADER_VERSION = 1;

// Device type the image is built for, as in the heartbeat
// (docs/CAN_PROTOCOL.md section 5). The unit is updated as the air data
// node, GPS or not.
constexpr uint8_t DEVICE_AIR_DATA = 3;

struct Header {
    uint32_t magic;
    uint16_t header_version;
    uint8_t device_type;
    uint8_t reserved0;
    uint32_t image_size;  // bytes from the start of the image; set by sign_image.py
    uint32_t image_crc;   // CRC-32 of the image with this field read as 0; ditto
    uint8_t version_major;
    uint8_t version_minor;
    uint8_t version_patch;
    uint8_t reserved1;
    char build[16];       // free text, e.g. git describe
};
static_assert(sizeof(Header) == 36, "header layout is shared with tools/sign_image.py");
constexpr uint32_t CRC_FIELD_OFFSET = HEADER_OFFSET + offsetof(Header, image_crc);

enum class Check : uint8_t {
    Ok,
    NoHeader,      // magic or header version wrong: erased or not an image
    WrongDevice,   // built for another node
    BadSize,       // unsigned, or larger than the region
    BadVectors,    // stack pointer or reset vector implausible
    BadCrc,
};

const char *check_name(Check c);

// Checks an image that is `region_size` bytes of flash (or a copy of it)
// at `data`, linked to run at `base`. `crc_out`, if given, gets the CRC
// computed over the image (0 if it was not computed).
Check check(const uint8_t *data, uint32_t region_size, uint32_t base,
            uint8_t device_type, uint32_t *crc_out = nullptr);

// CRC over `size` bytes with the CRC field taken as zero.
uint32_t compute_crc(const uint8_t *data, uint32_t size);

} // namespace image
