#include "nmea.h"

#include <string.h>

namespace nmea {
namespace {

int hex_value(char c)
{
    if(c >= '0' && c <= '9')
        return c - '0';
    if(c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    if(c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    return -1;
}

struct Field {
    const char *p;
    size_t n;
};

constexpr size_t MAX_FIELDS = 24;

size_t split(const char *s, size_t len, Field *fields)
{
    size_t count = 0;
    size_t start = 0;
    for(size_t i = 0; i <= len; i++)
    {
        if(i == len || s[i] == ',')
        {
            if(count == MAX_FIELDS)
                return count;
            fields[count++] = {s + start, i - start};
            start = i + 1;
        }
    }
    return count;
}

bool empty(const Field &f) { return f.n == 0; }

// A decimal number, times 10^decimals, rounded half away from zero.
// Accepts an optional sign, digits and an optional fraction; nothing else.
bool parse_fixed(const Field &f, unsigned decimals, int64_t &out)
{
    size_t i = 0;
    bool negative = false;
    if(i < f.n && (f.p[i] == '-' || f.p[i] == '+'))
    {
        negative = f.p[i] == '-';
        i++;
    }
    int64_t value = 0;
    unsigned digits = 0;
    unsigned fraction_digits = 0;
    bool in_fraction = false;
    bool round_up = false;
    for(; i < f.n; i++)
    {
        const char c = f.p[i];
        if(c == '.' && !in_fraction)
        {
            in_fraction = true;
            continue;
        }
        if(c < '0' || c > '9')
            return false;
        const int d = c - '0';
        digits++;
        if(in_fraction)
        {
            if(fraction_digits < decimals)
                value = value * 10 + d;
            else if(fraction_digits == decimals)
                round_up = d >= 5;  // only the first digit past the precision counts
            if(fraction_digits <= decimals)
                fraction_digits++;
            continue;
        }
        if(value > 100000000000LL)
            return false;  // far beyond anything NMEA carries
        value = value * 10 + d;
    }
    if(digits == 0)
        return false;
    unsigned kept = fraction_digits > decimals ? decimals : fraction_digits;
    for(; kept < decimals; kept++)
        value *= 10;
    if(round_up)
        value++;
    out = negative ? -value : value;
    return true;
}

bool parse_uint(const Field &f, uint32_t &out)
{
    if(f.n == 0 || f.n > 9)
        return false;
    uint32_t v = 0;
    for(size_t i = 0; i < f.n; i++)
    {
        if(f.p[i] < '0' || f.p[i] > '9')
            return false;
        v = v * 10 + (uint32_t)(f.p[i] - '0');
    }
    out = v;
    return true;
}

// "hhmmss" or "hhmmss.sss".
Time parse_time(const Field &f)
{
    Time t{false, 0};
    int64_t v;
    if(f.n < 6 || !parse_fixed(f, 3, v) || v < 0)
        return t;
    const uint32_t ms = (uint32_t)(v % 1000);
    const uint32_t ss = (uint32_t)(v / 1000 % 100);
    const uint32_t mm = (uint32_t)(v / 100000 % 100);
    const int64_t hh = v / 10000000;
    if(hh > 23 || mm > 59 || ss > 60)
        return t;
    t.valid = true;
    t.ms_of_day = (((uint32_t)hh * 60 + mm) * 60 + ss) * 1000 + ms;
    return t;
}

// "ddmm.mmmm" (latitude) or "dddmm.mmmm" (longitude) and its hemisphere.
bool parse_angle(const Field &value, const Field &hemisphere, int32_t max_deg, int32_t &out_e7)
{
    int64_t v;  // ddmm.mmmmmmm x 1e7
    if(empty(value) || hemisphere.n != 1 || !parse_fixed(value, 7, v) || v < 0)
        return false;
    const int64_t deg = v / 1000000000LL;
    const int64_t min_e7 = v % 1000000000LL;
    if(min_e7 >= 600000000LL)
        return false;
    int64_t e7 = deg * 10000000LL + (min_e7 + 30) / 60;
    if(e7 > (int64_t)max_deg * 10000000LL)
        return false;
    const char h = hemisphere.p[0];
    if(h == 'S' || h == 'W')
        e7 = -e7;
    else if(h != 'N' && h != 'E')
        return false;
    out_e7 = (int32_t)e7;
    return true;
}

uint32_t isqrt(uint64_t x)
{
    uint64_t r = 0;
    uint64_t bit = 1ULL << 62;
    while(bit > x)
        bit >>= 2;
    while(bit)
    {
        if(x >= r + bit)
        {
            x -= r + bit;
            r = (r >> 1) + bit;
        }
        else
        {
            r >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t)r;
}

bool parse_gga(const Field *f, size_t n, Gga &g)
{
    if(n < 12)
        return false;
    memset(&g, 0, sizeof g);
    g.time = parse_time(f[1]);
    g.position_valid = parse_angle(f[2], f[3], 90, g.lat_e7) && parse_angle(f[4], f[5], 180, g.lon_e7);
    uint32_t u;
    if(parse_uint(f[6], u) && u <= 9)
        g.quality = (uint8_t)u;
    if(parse_uint(f[7], u) && u < 0xFF)
    {
        g.satellites_valid = true;
        g.satellites = (uint8_t)u;
    }
    int64_t v;
    if(parse_fixed(f[8], 1, v) && v >= 0 && v <= 0xFFFF)
    {
        g.hdop_valid = true;
        g.hdop_dt = (uint16_t)v;
    }
    if(parse_fixed(f[9], 3, v) && v > INT32_MIN && v <= INT32_MAX)
    {
        g.altitude_valid = true;
        g.altitude_mm = (int32_t)v;
    }
    if(parse_fixed(f[11], 1, v) && v > INT32_MIN && v <= INT32_MAX)
    {
        g.geoid_valid = true;
        g.geoid_dm = (int32_t)v;
    }
    return true;
}

bool parse_rmc(const Field *f, size_t n, Rmc &r)
{
    if(n < 10)
        return false;
    memset(&r, 0, sizeof r);
    r.time = parse_time(f[1]);
    r.active = f[2].n == 1 && f[2].p[0] == 'A';
    if(n > 12 && f[12].n == 1 && f[12].p[0] == 'N')
        r.active = false;  // NMEA 2.3 mode indicator: data not valid
    int64_t v;
    if(parse_fixed(f[7], 3, v) && v >= 0)
    {
        // knots x 1000 -> 0.01 m/s: x 0.514444 x 100 / 1000
        const int64_t cms = (v * 514444 + 5000000) / 10000000;
        if(cms <= 0xFFFFFFFF)
        {
            r.speed_valid = true;
            r.speed_cms = (uint32_t)cms;
        }
    }
    if(parse_fixed(f[8], 2, v) && v >= 0 && v <= 36000)
    {
        r.track_valid = true;
        r.track_cdeg = (uint16_t)(v % 36000);
    }
    uint32_t date;
    if(f[9].n == 6 && parse_uint(f[9], date))
    {
        const uint32_t dd = date / 10000, mm = date / 100 % 100, yy = date % 100;
        if(dd >= 1 && dd <= 31 && mm >= 1 && mm <= 12)
        {
            r.date_valid = true;
            r.day = (uint8_t)dd;
            r.month = (uint8_t)mm;
            r.year = (uint16_t)(yy < 80 ? 2000 + yy : 1900 + yy);
        }
    }
    return true;
}

bool parse_gsa(const Field *f, size_t n, Gsa &g)
{
    uint32_t mode;
    if(n < 3 || !parse_uint(f[2], mode) || mode < 1 || mode > 3)
        return false;
    g.mode = (uint8_t)mode;
    return true;
}

bool parse_gst(const Field *f, size_t n, Gst &g)
{
    if(n < 9)
        return false;
    memset(&g, 0, sizeof g);
    g.time = parse_time(f[1]);
    int64_t lat, lon, alt;
    const bool have_lat = parse_fixed(f[6], 2, lat) && lat >= 0 && lat < 100000000;
    const bool have_lon = parse_fixed(f[7], 2, lon) && lon >= 0 && lon < 100000000;
    if(have_lat && have_lon)
    {
        g.horizontal_valid = true;
        const uint64_t sq = (uint64_t)(lat * lat + lon * lon);
        uint32_t r = isqrt(sq);
        if(sq - (uint64_t)r * r > r)
            r++;  // to the nearest
        g.horizontal_cm = r;
    }
    if(parse_fixed(f[8], 2, alt) && alt >= 0 && alt <= 0xFFFFFFFF)
    {
        g.vertical_valid = true;
        g.vertical_cm = (uint32_t)alt;
    }
    return true;
}

} // namespace

bool Assembler::feed(uint8_t byte)
{
    const char c = (char)byte;
    if(c == '$')
    {
        if(m_in)
            m_rejected++;  // the last one never ended
        m_in = true;
        m_len = 0;
        return false;
    }
    if(!m_in)
        return false;

    if(c == '\r' || c == '\n')
    {
        m_in = false;
        // "...*hh"
        if(m_len < 4 || m_buf[m_len - 3] != '*')
        {
            m_rejected++;
            return false;
        }
        const int hi = hex_value(m_buf[m_len - 2]);
        const int lo = hex_value(m_buf[m_len - 1]);
        uint8_t sum = 0;
        for(size_t i = 0; i < m_len - 3; i++)
            sum ^= (uint8_t)m_buf[i];
        if(hi < 0 || lo < 0 || sum != (uint8_t)(hi << 4 | lo))
        {
            m_rejected++;
            return false;
        }
        m_len -= 3;
        m_buf[m_len] = '\0';
        m_accepted++;
        return true;
    }

    if(byte < 0x20 || byte > 0x7E || m_len == MAX_SENTENCE)
    {
        // Binary (a UBX message) or noise at the wrong baud rate.
        m_in = false;
        m_rejected++;
        return false;
    }
    m_buf[m_len++] = c;
    return false;
}

bool parse(const char *sentence, size_t length, Sentence &out)
{
    Field f[MAX_FIELDS];
    const size_t n = split(sentence, length, f);
    out.type = Type::Other;
    // Address: two-letter talker and three-letter formatter ("GNGGA").
    // Proprietary sentences ("PUBX") are not used.
    if(n == 0 || f[0].n != 5 || f[0].p[0] == 'P')
        return n > 0;
    const char *formatter = f[0].p + 2;
    if(memcmp(formatter, "GGA", 3) == 0)
    {
        out.type = Type::Gga;
        return parse_gga(f, n, out.gga);
    }
    if(memcmp(formatter, "RMC", 3) == 0)
    {
        out.type = Type::Rmc;
        return parse_rmc(f, n, out.rmc);
    }
    if(memcmp(formatter, "GSA", 3) == 0)
    {
        out.type = Type::Gsa;
        return parse_gsa(f, n, out.gsa);
    }
    if(memcmp(formatter, "GST", 3) == 0)
    {
        out.type = Type::Gst;
        return parse_gst(f, n, out.gst);
    }
    return true;
}

int32_t days_from_civil(int32_t y, uint32_t m, uint32_t d)
{
    // Howard Hinnant's algorithm.
    y -= m <= 2;
    const int32_t era = (y >= 0 ? y : y - 399) / 400;
    const uint32_t yoe = (uint32_t)(y - era * 400);
    const uint32_t doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
    const uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (int32_t)doe - 719468;
}

} // namespace nmea
