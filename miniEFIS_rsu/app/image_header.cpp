// The header the bootloader checks before starting the application.
// image_size and image_crc are left 0 here and filled in by
// tools/sign_image.py after the link: an unsigned image never starts.

#include "miniefis/image.h"

#ifndef FW_BUILD
#define FW_BUILD "dev"
#endif

extern "C" __attribute__((section(".image_header"), used))
const image::Header g_image_header = {
    image::HEADER_MAGIC,
    image::HEADER_VERSION,
    image::DEVICE_AIR_DATA,
    0,
    0,  // image_size
    0,  // image_crc
    FW_VERSION_MAJOR,
    FW_VERSION_MINOR,
    FW_VERSION_PATCH,
    0,
    FW_BUILD,
};
