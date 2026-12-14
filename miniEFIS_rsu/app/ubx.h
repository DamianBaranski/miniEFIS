// u-blox UBX from the GPS receiver: frame assembly with the checksum, and
// NAV-PVT, the one message the GPS node reads. It comes on the same
// serial line as the NMEA; NMEA is ASCII and never contains UBX's 0xB5
// sync byte, so the two assemblers can be fed the same bytes.
// Portable (host tested).
//
// NAV-PVT (u-blox 7 and later) carries a whole fix in one message,
// including what NMEA has not: the vertical velocity, the speed accuracy
// and whether the UTC time is fully resolved (leap seconds known).
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace ubx {

constexpr uint8_t CLS_NAV = 0x01;
constexpr uint8_t ID_NAV_PVT = 0x07;
constexpr uint16_t NAV_PVT_LENGTH = 92;
constexpr uint16_t MAX_PAYLOAD = 100;   // longer frames are skipped

// Collects bytes into frames: B5 62, class, id, u16 length, payload, two
// checksum bytes. A frame is accepted only with a correct checksum.
class Assembler {
public:
    // True when the byte completed a valid frame.
    bool feed(uint8_t byte);
    uint8_t cls() const { return m_cls; }
    uint8_t id() const { return m_id; }
    const uint8_t *payload() const { return m_payload; }
    uint16_t length() const { return m_len; }

    uint32_t accepted() const { return m_accepted; }
    uint32_t rejected() const { return m_rejected; }

private:
    enum class State : uint8_t { Sync1, Sync2, Class, Id, Len1, Len2, Payload, CkA, CkB };

    State m_state = State::Sync1;
    uint8_t m_cls = 0, m_id = 0;
    uint16_t m_len = 0, m_pos = 0;
    uint8_t m_ck_a = 0, m_ck_b = 0;
    bool m_skip = false;     // too long to keep: checked, not stored
    uint8_t m_payload[MAX_PAYLOAD] = {};
    uint32_t m_accepted = 0;
    uint32_t m_rejected = 0;
};

struct NavPvt {
    uint32_t itow_ms;
    uint16_t year;
    uint8_t month, day, hour, minute, second;
    bool date_valid;
    bool time_valid;
    bool fully_resolved;     // UTC with no seconds uncertainty: leap seconds known
    int32_t nano;            // -1e9..1e9, to add to the second
    uint8_t fix_type;        // 0 none, 1 dead reckoning, 2 2D, 3 3D, 4 GNSS + DR, 5 time only
    bool gnss_fix_ok;
    bool diff_soln;          // differential corrections (SBAS, DGPS)
    uint8_t carr_soln;       // 0 none, 1 RTK float, 2 RTK fixed
    uint8_t satellites;
    int32_t lon_e7, lat_e7;  // 1e-7 deg
    int32_t height_mm;       // above the ellipsoid
    int32_t height_msl_mm;
    uint32_t hacc_mm, vacc_mm;
    int32_t vel_n_mms, vel_e_mms, vel_d_mms;
    int32_t ground_speed_mms;
    int32_t heading_motion_e5;  // 1e-5 deg
    uint32_t sacc_mms;
    uint16_t pdop_e2;
};

// Parses a NAV-PVT payload. False if it is too short.
bool parse_nav_pvt(const uint8_t *payload, uint16_t length, NavPvt &out);

} // namespace ubx
