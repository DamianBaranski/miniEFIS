// CAN bootloader for the MiniEFIS remote sensor unit (RSU).
//
// After reset it stays in the bootloader when the application asked for
// it (boot_request.h) or when there is no valid application. Otherwise it
// listens on the bus for LISTEN_WINDOW_MS, so a unit whose application is
// broken can still be caught by a host sending Enter while it powers up,
// and then starts the application. docs/BOOTLOADER.md has the protocol.

#include "miniefis/boot_engine.h"
#include "boot_request.h"
#include "board.h"
#include "can.h"
#include "flash_f1.h"
#include "miniefis/image.h"
#include "miniefis/protocol.h"
#include "sysclk.h"
#include "stm32f1xx.h"

namespace {

constexpr uint32_t LISTEN_WINDOW_MS = 150;

void led_init()
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
    GPIOC->CRH = (GPIOC->CRH & ~0x00F00000u) | 0x00200000u;  // PC13 push-pull 2 MHz
}

void led_set(bool on)
{
    const bool high = board::LED_ACTIVE_LOW ? !on : on;
    GPIOC->BSRR = high ? GPIO_BSRR_BS13 : GPIO_BSRR_BR13;
}

// Milliseconds since start, from the cycle counter; call at least once
// every 59 s (its wrap at 72 MHz).
uint32_t millis()
{
    static uint32_t last_cycles = 0, ms = 0, rest = 0;
    const uint32_t now = sysclk::cycles();
    rest += now - last_cycles;
    last_cycles = now;
    const uint32_t per_ms = sysclk::cycles_per_ms();
    ms += rest / per_ms;
    rest %= per_ms;
    return ms;
}

bool send(const boot::Frame &f)
{
    const uint32_t start = millis();
    while(!can::send(f.id, f.data, f.len))
        if(millis() - start > 20)
            return false;
    return true;
}

[[noreturn]] void start_application()
{
    const uint32_t start = millis();
    while(!can::tx_idle() && millis() - start < 20)
    {
    }

    // Leave the hardware as reset left it: the application initialises
    // everything itself, as after power-up.
    can::deinit();
    RCC->APB2RSTR = RCC_APB2RSTR_IOPCRST | RCC_APB2RSTR_IOPARST | RCC_APB2RSTR_IOPBRST |
                    RCC_APB2RSTR_AFIORST;
    RCC->APB2RSTR = 0;
    RCC->APB2ENR = 0;
    RCC->APB1ENR = 0;
    sysclk::deinit();
    SysTick->CTRL = 0;

    const uint32_t *vectors = reinterpret_cast<const uint32_t *>(APP_BASE);
    __disable_irq();
    SCB->VTOR = APP_BASE;
    __set_MSP(vectors[0]);
    __DSB();
    __ISB();
    __enable_irq();
    reinterpret_cast<void (*)()>(vectors[1])();
    for(;;)
    {
    }
}

} // namespace

// The engine's FlashOps has virtual functions; a pure virtual call cannot
// happen, but the toolchain wants the symbol.
extern "C" void __cxa_pure_virtual() { NVIC_SystemReset(); }

int main()
{
    const bool requested = boot_request::take();
    sysclk::init();
    sysclk::cycle_counter_start();
    led_init();

    uint32_t flash_kb = *reinterpret_cast<const uint16_t *>(FLASHSIZE_BASE);
    if(flash_kb == 0 || flash_kb > FLASH_SIZE_KB)
        flash_kb = FLASH_SIZE_KB;  // what the part says, at most what we built for

    static FlashF1 flash;
    static boot::Engine engine(
        boot::Config{protocol::NODE_AIR_DATA, image::DEVICE_AIR_DATA,
                     BOOTLOADER_VERSION_MAJOR, BOOTLOADER_VERSION_MINOR, APP_BASE,
                     image::FLASH_START + flash_kb * 1024 - APP_BASE, image::PAGE_SIZE},
        flash);

    const bool app_ok = engine.app_valid();
    const bool stay = requested || !app_ok;
    if(!stay && LISTEN_WINDOW_MS == 0)
        start_application();

    const uint16_t ids[] = {protocol::boot_cmd_id(protocol::NODE_AIR_DATA),
                            protocol::boot_data_id(protocol::NODE_AIR_DATA)};
    can::init(ids, 2);

    uint32_t last_heartbeat = 0xFFFFFFFF - protocol::HEARTBEAT_PERIOD_MS;  // send one at once
    uint32_t last_led = 0;
    uint32_t uptime_s = 0, last_second = 0;
    bool led = false;

    for(;;)
    {
        const uint32_t now = millis();

        boot::Frame rx, rsp;
        can::Frame frame;
        while(can::receive(frame))
        {
            rx.id = frame.id;
            rx.len = frame.len;
            for(uint8_t i = 0; i < 8; i++)
                rx.data[i] = frame.data[i];
            if(engine.on_frame(rx, millis(), rsp))
                send(rsp);
        }
        if(engine.poll(millis(), rsp))
            send(rsp);

        if(engine.run_requested() && engine.app_valid())
            start_application();
        if(!stay && !engine.session_active() && now >= LISTEN_WINDOW_MS)
            start_application();

        if(now - last_second >= 1000)
        {
            last_second += 1000;
            uptime_s++;
        }
        if(now - last_heartbeat >= protocol::HEARTBEAT_PERIOD_MS)
        {
            last_heartbeat = now;
            uint8_t hb[8];
            protocol::encode_heartbeat(hb, protocol::NodeState::Booting, image::DEVICE_AIR_DATA,
                                       BOOTLOADER_VERSION_MAJOR, BOOTLOADER_VERSION_MINOR,
                                       uptime_s);
            can::send(protocol::ID_HEARTBEAT_BASE + protocol::NODE_AIR_DATA, hb, 8);
        }

        // Fast blink: in the bootloader.
        if(now - last_led >= 100)
        {
            last_led = now;
            led = !led;
            led_set(led);
        }
    }
}
