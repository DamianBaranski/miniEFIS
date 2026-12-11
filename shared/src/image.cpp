#include "miniefis/image.h"

#include <string.h>

#include "miniefis/crc32.h"

namespace image {

const char *check_name(Check c)
{
    switch(c)
    {
    case Check::Ok: return "ok";
    case Check::NoHeader: return "no header";
    case Check::WrongDevice: return "wrong device";
    case Check::BadSize: return "bad size";
    case Check::BadVectors: return "bad vectors";
    case Check::BadCrc: return "bad CRC";
    }
    return "?";
}

uint32_t compute_crc(const uint8_t *data, uint32_t size)
{
    static const uint8_t zeros[4] = {0, 0, 0, 0};
    uint32_t crc = crc32::update(0, data, CRC_FIELD_OFFSET);
    crc = crc32::update(crc, zeros, 4);
    return crc32::update(crc, data + CRC_FIELD_OFFSET + 4, size - CRC_FIELD_OFFSET - 4);
}

Check check(const uint8_t *data, uint32_t region_size, uint32_t base, uint8_t device_type,
            uint32_t *crc_out)
{
    if(crc_out)
        *crc_out = 0;
    if(region_size < HEADER_OFFSET + sizeof(Header))
        return Check::BadSize;

    Header h;
    memcpy(&h, data + HEADER_OFFSET, sizeof h);
    if(h.magic != HEADER_MAGIC || h.header_version != HEADER_VERSION)
        return Check::NoHeader;
    if(h.device_type != device_type)
        return Check::WrongDevice;
    if(h.image_size < HEADER_OFFSET + sizeof(Header) || h.image_size > region_size ||
       h.image_size % 4 != 0)
        return Check::BadSize;

    uint32_t sp, reset;
    memcpy(&sp, data, 4);
    memcpy(&reset, data + 4, 4);
    const bool sp_ok = sp > RAM_START && sp <= RAM_START + RAM_SIZE && sp % 4 == 0;
    const bool reset_ok = (reset & 1) != 0 && reset > base && reset < base + h.image_size;
    if(!sp_ok || !reset_ok)
        return Check::BadVectors;

    const uint32_t crc = compute_crc(data, h.image_size);
    if(crc_out)
        *crc_out = crc;
    return crc == h.image_crc ? Check::Ok : Check::BadCrc;
}

} // namespace image
