// STM32F1 internal flash, for the bootloader.
#pragma once

#include "miniefis/boot_engine.h"

class FlashF1 final : public boot::FlashOps
{
public:
    bool erase_page(uint32_t address) override;
    bool program(uint32_t address, const uint8_t *data, uint32_t len) override;
    const uint8_t *read(uint32_t address, uint32_t len) override;
};
