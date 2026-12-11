// NMEA 0183 from a GPS receiver: sentence framing with the checksum, and
// the four sentences the GPS node needs (GGA, RMC, GSA, GST), from any
// talker (GP, GN, GL, GA, GB, BD). Values come out as scaled integers in
// the CAN protocol's units, parsed without floating point so a latitude
// keeps its 1e-7 deg. Portable (host tested).
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace nmea {

constexpr size_t MAX_SENTENCE = 100;  // the standard says 82; some receivers run over

// Collects bytes into sentences. A sentence is accepted only with a
// correct "*hh" checksum; anything else is dropped.
class Assembler {
public:
    // True when the byte completed a valid sentence; sentence() then holds
    // it from the talker on, without '$' and without "*hh".
    bool feed(uint8_t byte);
    const char *sentence() const { return m_buf; }
    size_t length() const { return m_len; }

    uint32_t accepted() const { return m_accepted; }
    uint32_t rejected() const { return m_rejected; }

private:
    char m_buf[MAX_SENTENCE + 1] = {};
    size_t m_len = 0;
    bool m_in = false;
    uint32_t m_accepted = 0;
    uint32_t m_rejected = 0;
};

struct Time {
    bool valid;
    uint32_t ms_of_day;  // UTC
};

struct Gga {
    Time time;
    bool position_valid;
    int32_t lat_e7;      // 1e-7 deg, north positive
    int32_t lon_e7;      // 1e-7 deg, east positive
    uint8_t quality;     // 0 none, 1 GPS, 2 DGPS/SBAS, 4 RTK fixed, 5 RTK float, 6 estimated
    bool satellites_valid;
    uint8_t satellites;
    bool hdop_valid;
    uint16_t hdop_dt;    // 0.1
    bool altitude_valid;
    int32_t altitude_mm; // above mean sea level
    bool geoid_valid;
    int32_t geoid_dm;    // 0.1 m
};

struct Rmc {
    Time time;
    bool active;         // status 'A' and the mode, if given, not 'N'
    bool speed_valid;
    uint32_t speed_cms;  // 0.01 m/s
    bool track_valid;
    uint16_t track_cdeg; // 0.01 deg, 0-35999
    bool date_valid;
    uint16_t year;
    uint8_t month;
    uint8_t day;
};

struct Gsa {
    uint8_t mode;        // 1 no fix, 2 2D, 3 3D
};

struct Gst {
    Time time;
    bool horizontal_valid;
    uint32_t horizontal_cm;  // 1 sigma, from the latitude and longitude errors
    bool vertical_valid;
    uint32_t vertical_cm;
};

enum class Type : uint8_t { Other, Gga, Rmc, Gsa, Gst };

struct Sentence {
    Type type;
    union {
        Gga gga;
        Rmc rmc;
        Gsa gsa;
        Gst gst;
    };
};

// Parses a sentence as Assembler gives it. False if it is malformed;
// true with Type::Other for sentences of no interest.
bool parse(const char *sentence, size_t length, Sentence &out);

// Days since 1970-01-01 of a Gregorian date.
int32_t days_from_civil(int32_t year, uint32_t month, uint32_t day);

} // namespace nmea
