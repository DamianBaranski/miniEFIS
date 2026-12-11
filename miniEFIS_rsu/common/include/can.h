// bxCAN driver: classic frames, 11-bit IDs, polled.
#pragma once

#include <stdint.h>

namespace can {

struct Frame {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
};

struct Status {
    bool bus_off;
    bool error_passive;
    uint8_t tx_errors;
    uint8_t rx_errors;
    uint32_t rx_overruns;
    uint32_t tx_dropped;  // no free mailbox
};

// Starts the controller at board::CAN_BITRATE, accepting only the
// standard data frames whose IDs are listed (up to 28). Returns false if
// the controller did not reach normal mode (no transceiver, bus stuck
// dominant); it then keeps trying in the background, by hardware.
bool init(const uint16_t *accept_ids, uint8_t count);

// Resets the peripheral and releases the pins.
void deinit();

// Queues a frame; false if all three mailboxes are busy.
bool send(uint32_t id, const uint8_t *data, uint8_t len);
bool receive(Frame &frame);
bool tx_idle();
bool tx_mailbox_free();

Status status();

} // namespace can
