#include "gps.h"

#include <string.h>

#include "miniefis/protocol.h"

namespace gps {
namespace {

constexpr uint8_t MAX_AGE = 2;  // fixes a GSA or GST stays in use

uint16_t clamp_u16(uint32_t v) { return v > 0xFFFE ? (uint16_t)0xFFFE : (uint16_t)v; }

int16_t clamp_i16(int32_t v)
{
    if(v > INT16_MAX)
        return INT16_MAX;
    if(v < -INT16_MAX)
        return -INT16_MAX;  // INT16_MIN is "not available"
    return (int16_t)v;
}

uint8_t fix_type(const nmea::Gga &gga, const nmea::Rmc &rmc, bool have_gsa, const nmea::Gsa &gsa)
{
    // GGA quality: 0 invalid, 1 GPS, 2 DGPS/SBAS, 3 PPS, 4 RTK fixed,
    // 5 RTK float, 6 dead reckoning, 7 manual, 8 simulator.
    const uint8_t q = gga.quality;
    if(q == 0 || q >= 6 || !rmc.active || !gga.position_valid)
        return protocol::FIX_NONE;
    const uint8_t dimensions = have_gsa ? gsa.mode : 3;
    if(dimensions < 2)
        return protocol::FIX_NONE;
    if(dimensions == 2)
        return protocol::FIX_2D;
    if(q == 4 || q == 5)
        return protocol::FIX_RTK;
    if(q == 2)
        return protocol::FIX_3D_DGPS;
    return protocol::FIX_3D;
}

} // namespace

bool Receiver::on_sentence(const char *sentence, size_t length)
{
    nmea::Sentence s;
    if(!nmea::parse(sentence, length, s))
        return false;

    switch(s.type)
    {
    case nmea::Type::Gga:
        m_gga = s.gga;
        m_have_gga = true;
        m_last_gga = s.gga;
        m_gga_age = 0;
        break;
    case nmea::Type::Rmc:
        m_rmc = s.rmc;
        m_have_rmc = true;
        break;
    case nmea::Type::Gsa:
        m_gsa = s.gsa;
        m_gsa_age = 0;
        return false;
    case nmea::Type::Gst:
        m_gst = s.gst;
        m_gst_age = 0;
        return false;
    default:
        return false;
    }

    // A pair from the same fix: both times equal, or both missing (no fix
    // and no time yet, still worth reporting as "no fix").
    if(!m_have_gga || !m_have_rmc || m_gga.time.valid != m_rmc.time.valid ||
       (m_gga.time.valid && m_gga.time.ms_of_day != m_rmc.time.ms_of_day))
        return false;

    m_have_gga = false;
    m_have_rmc = false;

    // NAV-PVT is making the fixes: this pair only says NMEA still comes.
    if(m_pvt_age < 0xFF)
        m_pvt_age++;
    if(m_pvt_age <= MAX_PVT_AGE)
        return false;

    complete();
    age_fix();
    return true;
}

void Receiver::age_fix()
{
    if(m_gsa_age < 0xFF)
        m_gsa_age++;
    if(m_gst_age < 0xFF)
        m_gst_age++;
    if(m_gga_age < 0xFF)
        m_gga_age++;
}

bool Receiver::on_nav_pvt(const ubx::NavPvt &p)
{
    Fix f;
    memset(&f, 0, sizeof f);

    // flags: gnssFixOK, differential, carrier phase. Dead reckoning alone
    // and time-only fixes are not fixes here.
    if(!p.gnss_fix_ok || (p.fix_type != 2 && p.fix_type != 3 && p.fix_type != 4))
        f.fix_type = protocol::FIX_NONE;
    else if(p.fix_type == 2)
        f.fix_type = protocol::FIX_2D;
    else if(p.carr_soln != 0)
        f.fix_type = protocol::FIX_RTK;
    else if(p.diff_soln)
        f.fix_type = protocol::FIX_3D_DGPS;
    else
        f.fix_type = protocol::FIX_3D;

    const bool fix = f.fix_type >= protocol::FIX_2D;
    const bool fix_3d = f.fix_type >= protocol::FIX_3D;

    f.position_valid = fix;
    f.lat_e7 = p.lat_e7;
    f.lon_e7 = p.lon_e7;
    f.speed_valid = fix && p.ground_speed_mms >= 0;
    f.speed_cms = clamp_u16((uint32_t)(p.ground_speed_mms / 10));
    f.track_valid = fix;
    int32_t track = (p.heading_motion_e5 / 1000) % 36000;
    if(track < 0)
        track += 36000;
    f.track_cdeg = (uint16_t)track;
    f.altitude_valid = fix_3d;
    f.altitude_mm = p.height_msl_mm;
    f.geoid_valid = fix_3d;
    f.geoid_dm = clamp_i16((p.height_mm - p.height_msl_mm) / 100);
    f.satellites_valid = true;
    f.satellites = p.satellites;
    f.hdop_valid = fix && m_gga_age <= MAX_AGE && m_last_gga.hdop_valid;
    f.hdop_dt = m_last_gga.hdop_dt > 0xFE ? (uint8_t)0xFE : (uint8_t)m_last_gga.hdop_dt;
    f.hacc_valid = fix;
    f.hacc_cm = clamp_u16(p.hacc_mm / 10);
    f.vacc_valid = fix_3d;
    f.vacc_cm = clamp_u16(p.vacc_mm / 10);
    f.climb_valid = fix_3d;
    f.climb_cms = clamp_i16(-p.vel_d_mms / 10);
    f.sacc_valid = fix;
    f.sacc_cms = clamp_u16(p.sacc_mms / 10);

    // The second plus nano, which may be negative: carried into the date.
    f.time_valid = p.time_valid;
    f.date_valid = p.time_valid && p.date_valid;
    f.leap_known = f.date_valid && p.fully_resolved;
    const int64_t day_s = (int64_t)p.hour * 3600 + p.minute * 60 + p.second;
    const int64_t nano_ms = p.nano >= 0 ? p.nano / 1000000 : -((-(int64_t)p.nano + 999999) / 1000000);
    int64_t t_ms = (day_s + (f.date_valid ? (int64_t)nmea::days_from_civil(p.year, p.month, p.day) * 86400 : 0)) * 1000 + nano_ms;
    if(t_ms < 0)
        t_ms = 0;
    f.utc_s = (uint32_t)(t_ms / 1000);
    f.utc_ms = (uint16_t)(t_ms % 1000);

    m_fix = f;
    m_pvt_age = 0;
    age_fix();
    return true;
}

void Receiver::complete()
{
    Fix f;
    memset(&f, 0, sizeof f);
    const bool have_gsa = m_gsa_age <= MAX_AGE;
    f.fix_type = fix_type(m_gga, m_rmc, have_gsa, m_gsa);
    const bool fix = f.fix_type >= protocol::FIX_2D;
    const bool fix_3d = f.fix_type >= protocol::FIX_3D;

    f.position_valid = fix;
    f.lat_e7 = m_gga.lat_e7;
    f.lon_e7 = m_gga.lon_e7;
    f.speed_valid = fix && m_rmc.speed_valid;
    f.speed_cms = clamp_u16(m_rmc.speed_cms);
    f.track_valid = fix && m_rmc.track_valid;
    f.track_cdeg = m_rmc.track_cdeg;
    f.altitude_valid = fix_3d && m_gga.altitude_valid;
    f.altitude_mm = m_gga.altitude_mm;
    f.geoid_valid = fix_3d && m_gga.geoid_valid;
    f.geoid_dm = clamp_i16(m_gga.geoid_dm);
    f.satellites_valid = m_gga.satellites_valid;
    f.satellites = m_gga.satellites;
    f.hdop_valid = fix && m_gga.hdop_valid;
    f.hdop_dt = m_gga.hdop_dt > 0xFE ? (uint8_t)0xFE : (uint8_t)m_gga.hdop_dt;

    const bool have_gst = m_gst_age <= MAX_AGE;
    f.hacc_valid = fix && have_gst && m_gst.horizontal_valid;
    f.hacc_cm = clamp_u16(m_gst.horizontal_cm);
    f.vacc_valid = fix_3d && have_gst && m_gst.vertical_valid;
    f.vacc_cm = clamp_u16(m_gst.vertical_cm);

    f.time_valid = m_rmc.time.valid;
    f.date_valid = m_rmc.time.valid && m_rmc.date_valid;
    const uint32_t tod_s = m_rmc.time.ms_of_day / 1000;
    f.utc_ms = (uint16_t)(m_rmc.time.ms_of_day % 1000);
    if(f.date_valid)
        f.utc_s = (uint32_t)nmea::days_from_civil(m_rmc.year, m_rmc.month, m_rmc.day) * 86400u + tod_s;
    else
        f.utc_s = tod_s;
    m_fix = f;
}

void Receiver::burst(const Fix &f, uint8_t sequence, Frame out[3])
{
    using namespace protocol;

    out[0].id = ID_GPS_POSITION;
    encode_gps_position(out[0].data, f.position_valid ? f.lat_e7 : I32_NOT_AVAILABLE,
                        f.position_valid ? f.lon_e7 : I32_NOT_AVAILABLE);

    // NMEA carries no vertical velocity; NAV-PVT does.
    out[1].id = ID_GPS_VELOCITY;
    encode_gps_velocity(out[1].data, f.speed_valid ? f.speed_cms : U16_NOT_AVAILABLE,
                        f.track_valid ? f.track_cdeg : U16_NOT_AVAILABLE,
                        f.climb_valid ? f.climb_cms : I16_NOT_AVAILABLE, sequence, f.fix_type);

    out[2].id = ID_GPS_ALTITUDE;
    encode_gps_altitude(out[2].data, f.altitude_valid ? f.altitude_mm : I32_NOT_AVAILABLE,
                        f.geoid_valid ? f.geoid_dm : I16_NOT_AVAILABLE, sequence);
}

void Receiver::quality(const Fix &f, Frame &out)
{
    using namespace protocol;
    // Speed accuracy: not in NMEA; in NAV-PVT.
    out.id = ID_GPS_QUALITY;
    encode_gps_quality(out.data, f.satellites_valid ? f.satellites : U8_NOT_AVAILABLE,
                       f.hdop_valid ? f.hdop_dt : U8_NOT_AVAILABLE,
                       f.hacc_valid ? f.hacc_cm : U16_NOT_AVAILABLE,
                       f.vacc_valid ? f.vacc_cm : U16_NOT_AVAILABLE,
                       f.sacc_valid ? f.sacc_cms : U16_NOT_AVAILABLE);
}

void Receiver::time(const Fix &f, Frame &out)
{
    using namespace protocol;
    out.id = ID_GPS_TIME;
    // Valid only with a fix: before it, the receiver's clock may be a
    // guess from its RTC. NMEA does not say whether the receiver knows the
    // leap seconds yet; NAV-PVT does ("fully resolved").
    const bool fix = f.fix_type >= FIX_2D;
    if(!f.date_valid)
    {
        encode_gps_time(out.data, U32_NOT_AVAILABLE, U16_NOT_AVAILABLE, 0);
        return;
    }
    const uint8_t flags = (uint8_t)(TIME_VALID | DATE_VALID | (f.leap_known ? LEAP_SECONDS_KNOWN : 0));
    encode_gps_time(out.data, f.utc_s, f.utc_ms, fix ? flags : (uint8_t)0);
}

} // namespace gps
