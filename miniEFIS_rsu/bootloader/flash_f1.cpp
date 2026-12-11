#include "flash_f1.h"

#include "stm32f1xx.h"

namespace {

void unlock()
{
    if(FLASH->CR & FLASH_CR_LOCK)
    {
        FLASH->KEYR = 0x45670123;
        FLASH->KEYR = 0xCDEF89AB;
    }
}

void lock() { FLASH->CR |= FLASH_CR_LOCK; }

// Waits for the operation to end; false on a programming or protection error.
bool wait_done()
{
    while(FLASH->SR & FLASH_SR_BSY)
    {
    }
    const uint32_t sr = FLASH->SR;
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;  // write 1 to clear
    return (sr & (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) == 0;
}

} // namespace

bool FlashF1::erase_page(uint32_t address)
{
    unlock();
    wait_done();
    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR = address;
    FLASH->CR |= FLASH_CR_STRT;
    const bool ok = wait_done();
    FLASH->CR &= ~FLASH_CR_PER;
    lock();
    return ok;
}

bool FlashF1::program(uint32_t address, const uint8_t *data, uint32_t len)
{
    unlock();
    wait_done();
    bool ok = true;
    FLASH->CR |= FLASH_CR_PG;
    for(uint32_t i = 0; i + 1 < len && ok; i += 2)
    {
        *reinterpret_cast<volatile uint16_t *>(address + i) =
            (uint16_t)(data[i] | (data[i + 1] << 8));
        ok = wait_done();
    }
    FLASH->CR &= ~FLASH_CR_PG;
    lock();
    return ok;
}

const uint8_t *FlashF1::read(uint32_t address, uint32_t)
{
    return reinterpret_cast<const uint8_t *>(address);
}
