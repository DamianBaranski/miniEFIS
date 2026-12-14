// The GPS node (node 2) of the MiniEFIS bus, built from a receiver's
// NMEA, or its UBX NAV-PVT when it sends that: one fix ("epoch") at a
// time, as the 0x200-0x204 frames. Portable (host tested).
//
// From NMEA, a fix is complete when its GGA and RMC have both arrived
// with the same UTC time, whatever order the receiver sends them in. GSA
// (2D or 3D) and GST (accuracy) carry no time, or come after the fix:
// the most recent ones are used, while they are at most two fixes old.
//
// A u-blox set up by gps_link also sends NAV-PVT, the whole fix in one
// message and more of it: the vertical velocity, the speed accuracy and
// whether the leap seconds are known, all "not available" from NMEA.
// While NAV-PVT comes, each one is a fix and the NMEA pairs are not
// (HDOP still comes from the latest GGA); if it stops, NMEA takes over
// again after two fixes.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "nmea.h"
#include "ubx.h"

namespace gps {

struct Fix {
    uint8_t fix_type;    // protocol::FIX_*
    bool position_valid;
    int32_t lat_e7;
    int32_t lon_e7;
    bool speed_valid;
    uint16_t speed_cms;
    bool track_valid;
    uint16_t track_cdeg;
    bool altitude_valid;
    int32_t altitude_mm;
    bool geoid_valid;
    int16_t geoid_dm;
    bool satellites_valid;
    uint8_t satellites;
    bool hdop_valid;
    uint8_t hdop_dt;
    bool hacc_valid;
    uint16_t hacc_cm;
    bool vacc_valid;
    uint16_t vacc_cm;
    bool climb_valid;    // NAV-PVT only
    int16_t climb_cms;   // up positive
    bool sacc_valid;     // NAV-PVT only
    uint16_t sacc_cms;
    bool leap_known;     // NAV-PVT only: UTC fully resolved
    bool time_valid;     // UTC time of day known
    bool date_valid;
    uint32_t utc_s;      // since 1970 when date_valid, else seconds of the day
    uint16_t utc_ms;
};

struct Frame {
    uint16_t id;
    uint8_t data[8];
};

class Receiver {
public:
    // Feeds one sentence from nmea::Assembler. True when it completed a
    // fix; fix() then holds it.
    bool on_sentence(const char *sentence, size_t length);
    // Feeds one NAV-PVT. True when it made a fix (always, for a NAV-PVT).
    bool on_nav_pvt(const ubx::NavPvt &pvt);
    const Fix &fix() const { return m_fix; }
    // Whether the fixes come from NAV-PVT now.
    bool from_ubx() const { return m_pvt_age <= MAX_PVT_AGE; }

    // 0x200, 0x201, 0x202 for the fix, in that order, carrying sequence.
    static void burst(const Fix &fix, uint8_t sequence, Frame out[3]);
    // 0x203 and 0x204, the 1 Hz frames.
    static void quality(const Fix &fix, Frame &out);
    static void time(const Fix &fix, Frame &out);

private:
    static constexpr uint8_t MAX_PVT_AGE = 2;   // NMEA fixes since the last NAV-PVT

    void complete();
    void age_fix();

    nmea::Gga m_gga{};
    nmea::Rmc m_rmc{};
    bool m_have_gga = false;
    bool m_have_rmc = false;
    nmea::Gsa m_gsa{};
    uint8_t m_gsa_age = 0xFF;  // fixes since the last GSA
    nmea::Gst m_gst{};
    uint8_t m_gst_age = 0xFF;
    nmea::Gga m_last_gga{};    // for NAV-PVT's HDOP
    uint8_t m_gga_age = 0xFF;  // fixes since it came
    uint8_t m_pvt_age = 0xFF;  // NMEA fixes since the last NAV-PVT
    Fix m_fix{};
};

} // namespace gps
