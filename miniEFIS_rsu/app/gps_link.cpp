#include "gps_link.h"

#include "miniefis/protocol.h"

namespace gps {
namespace {

// Tried in this order: the set-up rate first (the receiver kept it over
// a restart of this unit), then the usual defaults.
constexpr uint32_t BAUDS[] = {115200, 9600, 38400, 57600, 4800};
constexpr uint8_t BAUD_COUNT = sizeof BAUDS / sizeof BAUDS[0];

constexpr uint32_t TX_TIMEOUT_MS = 1000;

// UBX classes and ids.
constexpr uint8_t CLS_CFG = 0x06;
constexpr uint8_t ID_CFG_PRT = 0x00;
constexpr uint8_t ID_CFG_MSG = 0x01;
constexpr uint8_t ID_CFG_RATE = 0x08;
constexpr uint8_t ID_CFG_VALSET = 0x8A;

// NMEA message ids, class 0xF0, for CFG-MSG.
constexpr uint8_t CLS_NMEA = 0xF0;
struct Output {
    uint8_t nmea_id;     // CFG-MSG
    uint32_t key;        // CFG-MSGOUT-NMEA_ID_xxx_UART1, CFG-VALSET
    bool on;
};
constexpr Output OUTPUTS[] = {
    {0x00, 0x209100BB, true},   // GGA
    {0x04, 0x209100AC, true},   // RMC
    {0x02, 0x209100C0, true},   // GSA
    {0x07, 0x209100D4, true},   // GST
    {0x03, 0x209100C5, false},  // GSV
    {0x01, 0x209100CA, false},  // GLL
    {0x05, 0x209100B1, false},  // VTG
};

constexpr uint32_t KEY_UART1_BAUDRATE = 0x40520001;  // U4
constexpr uint32_t KEY_RATE_MEAS = 0x30210001;       // U2, ms
constexpr uint32_t KEY_UART1OUTPROT_UBX = 0x10740001; // L
constexpr uint32_t KEY_MSGOUT_NAV_PVT_UART1 = 0x20910007;  // U1

// UBX NAV-PVT (ubx.h), for CFG-MSG; a u-blox 6 has none and refuses it.
constexpr uint8_t CLS_NAV = 0x01;
constexpr uint8_t ID_NAV_PVT = 0x07;

class Writer {
public:
    explicit Writer(uint8_t *buf) : m_buf(buf) {}
    void u8(uint8_t v) { m_buf[m_len++] = v; }
    void u16(uint16_t v) { protocol::put_u16(&m_buf[m_len], v); m_len += 2; }
    void u32(uint32_t v) { protocol::put_u32(&m_buf[m_len], v); m_len += 4; }
    size_t length() const { return m_len; }

private:
    uint8_t *m_buf;
    size_t m_len = 0;
};

// Starts a CFG-VALSET payload: version 0, RAM layer only.
void valset_header(Writer &w)
{
    w.u8(0x00);
    w.u8(0x01);
    w.u16(0);
}

} // namespace

size_t ubx_message(uint8_t *out, uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t length)
{
    out[0] = 0xB5;
    out[1] = 0x62;
    out[2] = cls;
    out[3] = id;
    protocol::put_u16(&out[4], length);
    for(uint16_t i = 0; i < length; i++)
        out[6 + i] = payload[i];
    uint8_t a = 0, b = 0;
    for(size_t i = 2; i < 6u + length; i++)
    {
        a = (uint8_t)(a + out[i]);
        b = (uint8_t)(b + a);
    }
    out[6 + length] = a;
    out[7 + length] = b;
    return 8u + length;
}

Link::Link(Port &port, bool configure_ublox, uint16_t rate_hz)
    : m_port(port), m_configure(configure_ublox), m_rate_hz(rate_hz == 0 ? 1 : rate_hz)
{
}

void Link::start(uint32_t now_ms) { search_at(0, now_ms); }

void Link::search_at(uint8_t index, uint32_t now_ms)
{
    m_index = index;
    m_baud = BAUDS[index];
    m_port.set_baud(m_baud);
    m_state = State::Searching;
    m_since = now_ms;
}

void Link::on_sentence(uint32_t now_ms)
{
    m_last_valid = now_ms;
    switch(m_state)
    {
    case State::Searching:
        if(m_configure && !m_configured && m_setups < MAX_SETUPS)
        {
            m_setups++;
            m_state = State::Configuring;
            m_step = Step::SendBaud;
            m_since = now_ms;
        }
        else
        {
            m_state = State::Receiving;
        }
        break;
    case State::Receiving:
        if(m_configured && !m_proven)
        {
            m_proven = true;
            m_setups = 0;
        }
        break;
    case State::Configuring:
        break;  // the rate may be changing
    }
}

void Link::update(uint32_t now_ms)
{
    switch(m_state)
    {
    case State::Searching:
        if(now_ms - m_since >= SEARCH_DWELL_MS)
            search_at((uint8_t)((m_index + 1) % BAUD_COUNT), now_ms);
        break;
    case State::Configuring:
        step_configuration(now_ms);
        break;
    case State::Receiving:
        if(now_ms - m_last_valid >= LOST_MS)
        {
            // Gone: unplugged, or restarted at its default rate.
            m_configured = false;
            m_proven = false;
            search_at(0, now_ms);
        }
        break;
    }
}

void Link::step_configuration(uint32_t now_ms)
{
    uint8_t buf[200];
    uint8_t payload[64];

    switch(m_step)
    {
    case Step::SendBaud:
    {
        if(m_baud == TARGET_BAUD)
        {
            m_step = Step::SendRest;
            break;
        }
        size_t n = 0;
        Writer prt(payload);
        prt.u8(1);            // UART1
        prt.u8(0);
        prt.u16(0);           // no TX ready pin
        prt.u32(0x000008D0);  // 8N1
        prt.u32(TARGET_BAUD);
        prt.u16(0x0003);      // in: UBX, NMEA
        prt.u16(0x0003);      // out: UBX (NAV-PVT), NMEA
        prt.u16(0);
        prt.u16(0);
        n += ubx_message(&buf[n], CLS_CFG, ID_CFG_PRT, payload, (uint16_t)prt.length());

        Writer val(payload);
        valset_header(val);
        val.u32(KEY_UART1_BAUDRATE);
        val.u32(TARGET_BAUD);
        n += ubx_message(&buf[n], CLS_CFG, ID_CFG_VALSET, payload, (uint16_t)val.length());

        m_port.write(buf, n);
        m_step = Step::WaitBaudSent;
        m_since = now_ms;
        break;
    }
    case Step::WaitBaudSent:
        if(m_port.tx_done())
        {
            m_baud = TARGET_BAUD;
            m_port.set_baud(m_baud);
            m_step = Step::Settle;
            m_since = now_ms;
        }
        else if(now_ms - m_since >= TX_TIMEOUT_MS)
        {
            search_at(0, now_ms);
        }
        break;
    case Step::Settle:
        if(now_ms - m_since >= SETTLE_MS)
            m_step = Step::SendRest;
        break;
    case Step::SendRest:
    {
        size_t n = 0;
        Writer rate(payload);
        rate.u16((uint16_t)(1000 / m_rate_hz));  // measurement period, ms
        rate.u16(1);                             // one fix per measurement
        rate.u16(1);                             // GPS time
        n += ubx_message(&buf[n], CLS_CFG, ID_CFG_RATE, payload, (uint16_t)rate.length());

        for(const Output &o : OUTPUTS)
        {
            const uint8_t msg[3] = {CLS_NMEA, o.nmea_id, (uint8_t)(o.on ? 1 : 0)};
            n += ubx_message(&buf[n], CLS_CFG, ID_CFG_MSG, msg, 3);
        }
        const uint8_t pvt[3] = {CLS_NAV, ID_NAV_PVT, 1};   // every fix
        n += ubx_message(&buf[n], CLS_CFG, ID_CFG_MSG, pvt, 3);

        Writer val(payload);
        valset_header(val);
        val.u32(KEY_RATE_MEAS);
        val.u16((uint16_t)(1000 / m_rate_hz));
        for(const Output &o : OUTPUTS)
        {
            val.u32(o.key);
            val.u8(o.on ? 1 : 0);
        }
        val.u32(KEY_UART1OUTPROT_UBX);
        val.u8(1);
        val.u32(KEY_MSGOUT_NAV_PVT_UART1);
        val.u8(1);
        n += ubx_message(&buf[n], CLS_CFG, ID_CFG_VALSET, payload, (uint16_t)val.length());

        m_port.write(buf, n);
        m_step = Step::WaitRestSent;
        m_since = now_ms;
        break;
    }
    case Step::WaitRestSent:
        if(m_port.tx_done() || now_ms - m_since >= TX_TIMEOUT_MS)
        {
            m_configured = true;
            m_proven = false;
            m_state = State::Receiving;
            m_last_valid = now_ms;  // it has LOST_MS to show up at the new rate
        }
        break;
    }
}

} // namespace gps
