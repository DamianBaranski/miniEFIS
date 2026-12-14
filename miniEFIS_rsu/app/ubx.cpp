#include "ubx.h"

#include "miniefis/protocol.h"

namespace ubx {

using protocol::get_u16;
using protocol::get_u32;

bool Assembler::feed(uint8_t byte)
{
    switch(m_state)
    {
    case State::Sync1:
        if(byte == 0xB5)
            m_state = State::Sync2;
        return false;
    case State::Sync2:
        m_state = byte == 0x62 ? State::Class : (byte == 0xB5 ? State::Sync2 : State::Sync1);
        return false;
    case State::Class:
        m_cls = byte;
        m_ck_a = byte;
        m_ck_b = m_ck_a;
        m_state = State::Id;
        return false;
    case State::Id:
        m_id = byte;
        break;
    case State::Len1:
        m_len = byte;
        break;
    case State::Len2:
        m_len = (uint16_t)(m_len | (byte << 8));
        break;
    case State::Payload:
        if(!m_skip)
            m_payload[m_pos] = byte;
        m_pos++;
        break;
    case State::CkA:
        m_state = byte == m_ck_a ? State::CkB : State::Sync1;
        if(m_state == State::Sync1)
            m_rejected++;
        return false;
    case State::CkB:
        m_state = State::Sync1;
        if(byte != m_ck_b)
        {
            m_rejected++;
            return false;
        }
        m_accepted++;
        return !m_skip;  // a skipped frame was valid, but is not kept
    }

    // Id, the length and the payload count towards the checksum.
    m_ck_a = (uint8_t)(m_ck_a + byte);
    m_ck_b = (uint8_t)(m_ck_b + m_ck_a);

    switch(m_state)
    {
    case State::Id:
        m_state = State::Len1;
        break;
    case State::Len1:
        m_state = State::Len2;
        break;
    case State::Len2:
        m_pos = 0;
        m_skip = m_len > MAX_PAYLOAD;
        m_state = m_len == 0 ? State::CkA : State::Payload;
        break;
    case State::Payload:
        if(m_pos >= m_len)
            m_state = State::CkA;
        break;
    default:
        break;
    }
    return false;
}

bool parse_nav_pvt(const uint8_t *p, uint16_t length, NavPvt &out)
{
    if(length < NAV_PVT_LENGTH)
        return false;

    out.itow_ms = get_u32(&p[0]);
    out.year = get_u16(&p[4]);
    out.month = p[6];
    out.day = p[7];
    out.hour = p[8];
    out.minute = p[9];
    out.second = p[10];
    out.date_valid = (p[11] & 0x01) != 0;
    out.time_valid = (p[11] & 0x02) != 0;
    out.fully_resolved = (p[11] & 0x04) != 0;
    out.nano = (int32_t)get_u32(&p[16]);
    out.fix_type = p[20];
    out.gnss_fix_ok = (p[21] & 0x01) != 0;
    out.diff_soln = (p[21] & 0x02) != 0;
    out.carr_soln = (uint8_t)(p[21] >> 6);
    out.satellites = p[23];
    out.lon_e7 = (int32_t)get_u32(&p[24]);
    out.lat_e7 = (int32_t)get_u32(&p[28]);
    out.height_mm = (int32_t)get_u32(&p[32]);
    out.height_msl_mm = (int32_t)get_u32(&p[36]);
    out.hacc_mm = get_u32(&p[40]);
    out.vacc_mm = get_u32(&p[44]);
    out.vel_n_mms = (int32_t)get_u32(&p[48]);
    out.vel_e_mms = (int32_t)get_u32(&p[52]);
    out.vel_d_mms = (int32_t)get_u32(&p[56]);
    out.ground_speed_mms = (int32_t)get_u32(&p[60]);
    out.heading_motion_e5 = (int32_t)get_u32(&p[64]);
    out.sacc_mms = get_u32(&p[68]);
    out.pdop_e2 = get_u16(&p[76]);
    return true;
}

} // namespace ubx
