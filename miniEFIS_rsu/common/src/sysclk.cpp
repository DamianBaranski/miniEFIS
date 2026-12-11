#include "sysclk.h"

#include "board.h"
#include "stm32f1xx.h"

uint32_t SystemCoreClock = 8000000;

namespace sysclk {
namespace {

Info s_info = {8000000, 8000000, 8000000, false};

bool wait_for(volatile uint32_t &reg, uint32_t mask, uint32_t value, uint32_t tries)
{
    while(tries--)
        if((reg & mask) == value)
            return true;
    return false;
}

} // namespace

Info init()
{
    static_assert(board::HSE_HZ == 8000000, "PLL settings below assume an 8 MHz crystal");

    // Start from HSI with the PLL off, whatever ran before.
    deinit();

    RCC->CR |= RCC_CR_HSEON;
    const bool crystal = wait_for(RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY, 200000);

    // 2 wait states up to 72 MHz, prefetch on.
    FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2;

    uint32_t cfgr = RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1 | RCC_CFGR_HPRE_DIV1 |
                    RCC_CFGR_ADCPRE_DIV6;
    if(crystal)
    {
        cfgr |= RCC_CFGR_PLLSRC | RCC_CFGR_PLLMULL9;  // 8 MHz x 9 = 72 MHz
        s_info = {72000000, 36000000, 72000000, true};
    }
    else
    {
        RCC->CR &= ~RCC_CR_HSEON;
        cfgr |= RCC_CFGR_PLLMULL16;                    // 4 MHz (HSI / 2) x 16 = 64 MHz
        s_info = {64000000, 32000000, 64000000, false};
    }
    RCC->CFGR = cfgr;

    RCC->CR |= RCC_CR_PLLON;
    if(!wait_for(RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY, 200000))
    {
        // Stay on HSI 8 MHz. Everything still works but CAN at 500 kbit/s
        // needs 8 MHz / 1 / 16 tq: see can.cpp.
        RCC->CFGR = 0;
        s_info = {8000000, 8000000, 8000000, false};
        SystemCoreClock = s_info.sysclk_hz;
        return s_info;
    }

    RCC->CFGR |= RCC_CFGR_SW_PLL;
    wait_for(RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL, 200000);

    SystemCoreClock = s_info.sysclk_hz;
    return s_info;
}

void deinit()
{
    RCC->CR |= RCC_CR_HSION;
    wait_for(RCC->CR, RCC_CR_HSIRDY, RCC_CR_HSIRDY, 200000);
    RCC->CFGR &= ~RCC_CFGR_SW;  // HSI
    wait_for(RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_HSI, 200000);
    RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_CSSON);
    wait_for(RCC->CR, RCC_CR_PLLRDY, 0, 200000);
    RCC->CR &= ~(RCC_CR_HSEON | RCC_CR_HSEBYP);
    RCC->CFGR = 0;
    RCC->CIR = 0x009F0000;  // interrupts off, flags cleared
    s_info = {8000000, 8000000, 8000000, false};
    SystemCoreClock = 8000000;
}

const Info &info() { return s_info; }

void cycle_counter_start()
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t cycles() { return DWT->CYCCNT; }

void delay_ms(uint32_t ms)
{
    const uint32_t start = cycles();
    const uint32_t wait = ms * cycles_per_ms();
    while(cycles() - start < wait)
    {
    }
}

} // namespace sysclk
