// MiniEFIS remote sensor unit (RSU): differential pressure (pitot minus static) from
// a Honeywell ASDXRRX001PGAA5 onto the MiniEFIS CAN bus, and, with a GPS
// receiver fitted (board::GPS_FITTED), the bus's GPS node as well.
//
//   0x100 DIFF_PRESSURE  20 Hz
//   0x200 GPS_POSITION   } one burst per fix, board::GPS_RATE_HZ
//   0x201 GPS_VELOCITY   }
//   0x202 GPS_ALTITUDE   }
//   0x203 GPS_QUALITY     1 Hz
//   0x204 GPS_TIME        1 Hz
//   0x702 HEARTBEAT       1 Hz, GPS node
//   0x703 HEARTBEAT       1 Hz, air data node
//
// and answers the bootloader's Enter command (docs/BOOTLOADER.md).

#include "adc.h"
#include "board.h"
#include "boot_request.h"
#include "can.h"
#include "gps.h"
#include "gps_link.h"
#include "gps_uart.h"
#include "miniefis/image.h"
#include "nmea.h"
#include "ubx.h"
#include "pressure.h"
#include "miniefis/protocol.h"
#include "sysclk.h"
#include "stm32f1xx.h"

namespace {

// The bootloader is not entered above this differential pressure (about
// 30 kt): below any stall speed, so never in flight. On the ground in a
// strong wind, cover the pitot.
constexpr float ENTER_BOOTLOADER_MAX_PA = 150.0f;
// Nor above this GPS ground speed (about 30 kt), with a fix.
constexpr uint16_t ENTER_BOOTLOADER_MAX_GROUND_CMS = 1500;

// A fix older than this is not used for anything.
constexpr uint32_t GPS_FIX_STALE_MS = 3000;

constexpr pressure::SensorConfig SENSOR = pressure::asdx_001pg_5v(board::DIVIDER_RATIO);

volatile uint32_t s_ms = 0;

uint32_t millis() { return s_ms; }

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

// Independent watchdog, about 500 ms (LSI 40 kHz / 32 / 625), stopped
// while a debugger halts the core.
void watchdog_start()
{
    DBGMCU->CR |= DBGMCU_CR_DBG_IWDG_STOP;
    IWDG->KR = 0x5555;
    IWDG->PR = 3;  // /32
    IWDG->RLR = 625;
    IWDG->KR = 0xAAAA;
    IWDG->KR = 0xCCCC;
}

void watchdog_feed() { IWDG->KR = 0xAAAA; }

// Frames wait here for one of the three mailboxes, in order: a GPS burst
// and the 1 Hz frames can come in the same millisecond.
class TxQueue {
public:
    void push(uint16_t id, const uint8_t data[8])
    {
        if(m_count == SIZE)
        {
            m_dropped++;
            return;
        }
        Entry &e = m_entries[(m_head + m_count) % SIZE];
        e.id = id;
        for(int i = 0; i < 8; i++)
            e.data[i] = data[i];
        m_count++;
    }

    void pump()
    {
        while(m_count > 0 && can::tx_mailbox_free())
        {
            const Entry &e = m_entries[m_head];
            can::send(e.id, e.data, 8);
            m_head = (uint8_t)((m_head + 1) % SIZE);
            m_count--;
        }
    }

    bool empty() const { return m_count == 0; }

private:
    static constexpr uint8_t SIZE = 16;
    struct Entry {
        uint16_t id;
        uint8_t data[8];
    };
    Entry m_entries[SIZE];
    uint8_t m_head = 0;
    uint8_t m_count = 0;
    uint32_t m_dropped = 0;
};

TxQueue s_tx;

struct GpsNode {
    gps_uart::Uart uart;
    gps::Link link{uart, board::GPS_SETUP_UBLOX, board::GPS_RATE_HZ};
    nmea::Assembler assembler;
    ubx::Assembler ubx_frames;   // NAV-PVT, on the same line
    gps::Receiver receiver;
    uint8_t sequence = 0;
    bool have_fix = false;       // a fix has been completed, ever
    uint32_t fix_ms = 0;         // when
    uint32_t next_second = 0;    // 0x203 and 0x204 due

    bool fresh(uint32_t now) const { return have_fix && now - fix_ms < GPS_FIX_STALE_MS; }

    bool moving(uint32_t now) const
    {
        const gps::Fix &f = receiver.fix();
        return fresh(now) && f.speed_valid && f.speed_cms > ENTER_BOOTLOADER_MAX_GROUND_CMS;
    }

    void start(uint32_t now)
    {
        uart.init();
        link.start(now);
        next_second = now;
    }

    // A NAV-PVT, if this byte completed one; any valid UBX frame shows the
    // receiver is there.
    bool ubx_fix(uint8_t byte, uint32_t now)
    {
        if(!ubx_frames.feed(byte))
            return false;
        link.on_sentence(now);
        ubx::NavPvt pvt;
        return ubx_frames.cls() == ubx::CLS_NAV && ubx_frames.id() == ubx::ID_NAV_PVT &&
               ubx::parse_nav_pvt(ubx_frames.payload(), ubx_frames.length(), pvt) &&
               receiver.on_nav_pvt(pvt);
    }

    void poll(uint32_t now)
    {
        uint8_t byte;
        while(uart.read(byte))
        {
            if(!ubx_fix(byte, now))
            {
                if(!assembler.feed(byte))
                    continue;
                link.on_sentence(now);
                if(!receiver.on_sentence(assembler.sentence(), assembler.length()))
                    continue;
            }

            have_fix = true;
            fix_ms = now;
            gps::Frame frames[3];
            gps::Receiver::burst(receiver.fix(), sequence++, frames);
            for(const gps::Frame &f : frames)
                s_tx.push(f.id, f.data);

            // The 1 Hz frames follow the burst of the fix they describe.
            if((int32_t)(now - next_second) >= 0)
            {
                next_second = now + 1000 - 1000 / (2 * board::GPS_RATE_HZ);
                gps::Frame f;
                gps::Receiver::quality(receiver.fix(), f);
                s_tx.push(f.id, f.data);
                gps::Receiver::time(receiver.fix(), f);
                s_tx.push(f.id, f.data);
            }
        }
        link.update(now);
    }

    protocol::NodeState state(uint32_t now) const
    {
        if(!link.receiving())
            return protocol::NodeState::Fault;  // silent, or still being set up
        if(!fresh(now) || receiver.fix().fix_type < protocol::FIX_3D || !sysclk::info().from_crystal)
            return protocol::NodeState::Degraded;
        return protocol::NodeState::Running;
    }
};

GpsNode s_gps;

void handle_boot_command(const can::Frame &f, const pressure::Reading &last, uint32_t now)
{
    using protocol::BootOp;
    using protocol::BootStatus;

    uint8_t rsp[8] = {f.len > 0 ? f.data[0] : (uint8_t)0, 0, 0, 0, 0, 0, 0, 0};
    const uint16_t rsp_id = protocol::boot_rsp_id(protocol::NODE_AIR_DATA);

    if(!protocol::is_enter_command(f.data, f.len))
    {
        // Everything but Enter belongs to the bootloader.
        rsp[1] = (uint8_t)BootStatus::NoSession;
        s_tx.push(rsp_id, rsp);
        return;
    }

    const bool airborne = (last.valid && last.pressure_pa > ENTER_BOOTLOADER_MAX_PA) ||
                          (board::GPS_FITTED && s_gps.moving(now));
    rsp[1] = (uint8_t)(airborne ? BootStatus::Busy : BootStatus::Ok);
    rsp[2] = FW_VERSION_MAJOR;
    rsp[3] = FW_VERSION_MINOR;
    rsp[4] = protocol::BOOT_FLAG_APP_VALID;  // and not in the bootloader
    rsp[5] = image::DEVICE_AIR_DATA;
    s_tx.push(rsp_id, rsp);
    if(airborne)
        return;

    // Let the answer, and whatever was queued before it, go out.
    const uint32_t start = millis();
    while((!s_tx.empty() || !can::tx_idle()) && millis() - start < 50)
        s_tx.pump();
    boot_request::set();
    NVIC_SystemReset();
}

protocol::NodeState node_state(const pressure::Reading &r)
{
    if(!r.valid)
        return protocol::NodeState::Fault;
    if(!sysclk::info().from_crystal || (r.status & protocol::STATUS_OVER_RANGE))
        return protocol::NodeState::Degraded;
    return protocol::NodeState::Running;
}

void send_heartbeat(uint8_t node, protocol::NodeState state, uint8_t device_type, uint32_t now)
{
    uint8_t frame[8];
    protocol::encode_heartbeat(frame, state, device_type, FW_VERSION_MAJOR, FW_VERSION_MINOR,
                               now / 1000);
    s_tx.push(protocol::ID_HEARTBEAT_BASE + node, frame);
}

} // namespace

extern "C" void SysTick_Handler() { s_ms = s_ms + 1; }

int main()
{
    sysclk::init();
    sysclk::cycle_counter_start();
    SysTick_Config(sysclk::info().sysclk_hz / 1000);
    led_init();
    watchdog_start();

    const uint16_t ids[] = {protocol::boot_cmd_id(protocol::NODE_AIR_DATA)};
    can::init(ids, 1);
    adc::init();
    if(board::GPS_FITTED)
        s_gps.start(millis());

    pressure::Reading last{};
    uint8_t sequence = 0;
    uint32_t next_sample = millis() + protocol::DIFF_PRESSURE_PERIOD_MS;
    uint32_t next_heartbeat = millis();
    uint32_t next_led = millis();
    bool led = false;

    for(;;)
    {
        watchdog_feed();
        const uint32_t now = millis();

        if((int32_t)(now - next_sample) >= 0)
        {
            next_sample += protocol::DIFF_PRESSURE_PERIOD_MS;
            const adc::Sums sums = adc::take();
            if(sums.count == 0)
            {
                last = pressure::Reading{};
                last.status = protocol::STATUS_SENSOR_FAULT;
            }
            else
            {
                const float n = (float)sums.count;
                last = pressure::convert({(float)sums.sensor / n, (float)sums.supply / n,
                                          (float)sums.vrefint / n},
                                         SENSOR);
            }
            // The ASDX analog part has no temperature output.
            uint8_t frame[8];
            protocol::encode_diff_pressure(frame, pressure::to_centi_pa(last),
                                           protocol::I16_NOT_AVAILABLE, last.status, sequence++);
            s_tx.push(protocol::ID_DIFF_PRESSURE, frame);
        }

        if(board::GPS_FITTED)
            s_gps.poll(now);

        if((int32_t)(now - next_heartbeat) >= 0)
        {
            next_heartbeat += protocol::HEARTBEAT_PERIOD_MS;
            send_heartbeat(protocol::NODE_AIR_DATA, node_state(last),
                           protocol::DEVICE_TYPE_AIR_DATA, now);
            if(board::GPS_FITTED)
                send_heartbeat(protocol::NODE_GPS, s_gps.state(now), protocol::DEVICE_TYPE_GPS,
                               now);
        }

        s_tx.pump();

        can::Frame rx;
        while(can::receive(rx))
            if(rx.id == protocol::boot_cmd_id(protocol::NODE_AIR_DATA))
                handle_boot_command(rx, last, now);

        // LED, for the air data: slow blink running, faster degraded,
        // steady on fault.
        const protocol::NodeState state = node_state(last);
        if(state == protocol::NodeState::Fault)
            led_set(true);
        else if((int32_t)(now - next_led) >= 0)
        {
            next_led = now + (state == protocol::NodeState::Running ? 500 : 250);
            led = !led;
            led_set(led);
        }

        // SysTick every 1 ms, ADC DMA every 2 ms. The GPS's bytes arrive by
        // DMA too, at most about 12 a millisecond.
        __WFI();
    }
}
