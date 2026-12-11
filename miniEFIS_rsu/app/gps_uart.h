// USART2 to the GPS receiver: PA2 TX (to the receiver's RX), PA3 RX (from
// its TX). Both ways by DMA, no interrupts: DMA1 channel 6 fills a
// circular buffer the main loop reads, channel 7 sends.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "gps_link.h"

namespace gps_uart {

class Uart final : public gps::Port {
public:
    void init();

    void set_baud(uint32_t baud) override;
    void write(const uint8_t *data, size_t length) override;  // copies; up to 256 bytes
    bool tx_done() override;

    // Next received byte, if any. The buffer holds about 40 ms at 115200
    // baud: read it at least every few ms.
    bool read(uint8_t &byte);

private:
    uint16_t m_tail = 0;
};

} // namespace gps_uart
