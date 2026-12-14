// Finding and setting up the GPS receiver on its serial port. Portable
// (host tested): the UART is behind Port.
//
// The link looks for valid NMEA at each baud rate in turn. Once it hears
// the receiver, and if asked to set up a u-blox, it sends it to 115200
// baud, the fix rate from board.h, and only the sentences the node uses
// (GGA, RMC, GSA, GST) plus UBX NAV-PVT (ubx.h, u-blox 7 and later), in
// both u-blox dialects: the legacy CFG-PRT,
// CFG-RATE and CFG-MSG for the M6 to M8, CFG-VALSET for the M9 and M10.
// Each part ignores the other's messages. Nothing is saved in the
// receiver: after its power is cycled it is found again at its default
// rate and set up again.
//
// A receiver that is not a u-blox keeps its own rate and sentences;
// after two set-ups that lose it, the link stops trying.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace gps {

class Port {
public:
    virtual void set_baud(uint32_t baud) = 0;
    // Starts sending; a previous write must have finished.
    virtual void write(const uint8_t *data, size_t length) = 0;
    virtual bool tx_done() = 0;

protected:
    ~Port() = default;
};

// Builds a UBX message: sync, class, id, length, payload, checksum.
// Returns its length, payload + 8.
size_t ubx_message(uint8_t *out, uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t length);

class Link {
public:
    enum class State : uint8_t {
        Searching,   // no valid NMEA at the current rate
        Configuring, // sending the set-up
        Receiving,
    };

    static constexpr uint32_t TARGET_BAUD = 115200;
    static constexpr uint32_t SEARCH_DWELL_MS = 1500;  // per rate: > 1 s between fixes
    static constexpr uint32_t LOST_MS = 2500;          // no valid sentence: search again
    static constexpr uint32_t SETTLE_MS = 100;         // after a rate change
    static constexpr uint8_t MAX_SETUPS = 2;

    Link(Port &port, bool configure_ublox, uint16_t rate_hz);

    void start(uint32_t now_ms);
    // Every valid NMEA sentence.
    void on_sentence(uint32_t now_ms);
    void update(uint32_t now_ms);

    State state() const { return m_state; }
    bool receiving() const { return m_state == State::Receiving; }
    uint32_t baud() const { return m_baud; }

private:
    enum class Step : uint8_t { SendBaud, WaitBaudSent, Settle, SendRest, WaitRestSent };

    void search_at(uint8_t index, uint32_t now_ms);
    void step_configuration(uint32_t now_ms);

    Port &m_port;
    const bool m_configure;
    const uint16_t m_rate_hz;
    State m_state = State::Searching;
    Step m_step = Step::SendBaud;
    uint8_t m_index = 0;
    uint32_t m_baud = 0;
    uint32_t m_since = 0;        // entered the state or step
    uint32_t m_last_valid = 0;
    bool m_configured = false;   // set up since it was last found
    bool m_proven = false;       // a sentence arrived after the set-up
    uint8_t m_setups = 0;        // set-ups not yet followed by a sentence
};

} // namespace gps
