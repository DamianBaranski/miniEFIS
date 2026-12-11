// The GPS node (node 2) of the MiniEFIS bus, built from a receiver's
// NMEA: one fix ("epoch") at a time, as the 0x200-0x204 frames.
// Portable (host tested).
//
// A fix is complete when its GGA and RMC have both arrived with the same
// UTC time, whatever order the receiver sends them in. GSA (2D or 3D)
// and GST (accuracy) carry no time, or come after the fix: the most
// recent ones are used, while they are at most two fixes old.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "nmea.h"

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
    const Fix &fix() const { return m_fix; }

    // 0x200, 0x201, 0x202 for the fix, in that order, carrying sequence.
    static void burst(const Fix &fix, uint8_t sequence, Frame out[3]);
    // 0x203 and 0x204, the 1 Hz frames.
    static void quality(const Fix &fix, Frame &out);
    static void time(const Fix &fix, Frame &out);

private:
    void complete();

    nmea::Gga m_gga{};
    nmea::Rmc m_rmc{};
    bool m_have_gga = false;
    bool m_have_rmc = false;
    nmea::Gsa m_gsa{};
    uint8_t m_gsa_age = 0xFF;  // fixes since the last GSA
    nmea::Gst m_gst{};
    uint8_t m_gst_age = 0xFF;
    Fix m_fix{};
};

} // namespace gps
