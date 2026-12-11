// The application asks the bootloader to stay (instead of starting the
// application again) through the first 16 bytes of RAM, which neither
// image's linker script uses and a reset does not clear.
#pragma once

#include <stdint.h>

namespace boot_request {

constexpr uint32_t MAGIC = 0xB007CA11;

struct Slot {
    uint32_t magic;
    uint32_t magic_inverted;
    uint32_t reserved[2];
};

inline volatile Slot &slot() { return *reinterpret_cast<volatile Slot *>(0x20000000); }

inline void set()
{
    slot().magic = MAGIC;
    slot().magic_inverted = ~MAGIC;
}

// True if a request was left; clears it either way.
inline bool take()
{
    const bool requested = slot().magic == MAGIC && slot().magic_inverted == ~MAGIC;
    slot().magic = 0;
    slot().magic_inverted = 0;
    return requested;
}

} // namespace boot_request
