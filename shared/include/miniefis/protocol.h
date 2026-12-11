// MiniEFIS CAN bus protocol, shared by every unit on the bus: the display
// unit (DU, ../miniEFIS), the remote sensor unit (RSU, ../miniEFIS_rsu)
// and the engine interface unit (EIU). Node numbers, identifiers, frame
// packing and the bootloader messages.
//
// ../miniEFIS/docs/CAN_PROTOCOL.md is the reference for the bus;
// ../miniEFIS_rsu/docs/BOOTLOADER.md for the bootloader. Portable:
// packing only, no hardware, no allocation.
#pragma once

#include <stdint.h>
#include <string.h>

namespace protocol {

constexpr uint8_t NODE_DISPLAY = 1;    // the DU: receives, sends only to update a node
constexpr uint8_t NODE_GPS = 2;        // the RSU's receiver, or a GPS of its own
constexpr uint8_t NODE_AIR_DATA = 3;   // the RSU
constexpr uint8_t NODE_ENGINE_1 = 4;   // EIU, engine 1
constexpr uint8_t NODE_ENGINE_2 = 5;   // EIU, engine 2
constexpr uint8_t NODE_COUNT = 16;     // node numbers 0-15

// Device types, in the heartbeat.
constexpr uint8_t DEVICE_TYPE_GPS = 2;
constexpr uint8_t DEVICE_TYPE_AIR_DATA = 3;
constexpr uint8_t DEVICE_TYPE_ENGINE = 4;

// ---- Data messages ------------------------------------------------------
constexpr uint16_t ID_DIFF_PRESSURE = 0x100;   // 20 Hz
constexpr uint16_t ID_OAT = 0x101;             // 2 Hz, optional, not sent
constexpr uint16_t ID_GPS_POSITION = 0x200;    // } one burst per fix,
constexpr uint16_t ID_GPS_VELOCITY = 0x201;    // } 5-10 Hz
constexpr uint16_t ID_GPS_ALTITUDE = 0x202;    // }
constexpr uint16_t ID_GPS_QUALITY = 0x203;     // 1 Hz
constexpr uint16_t ID_GPS_TIME = 0x204;        // 1 Hz

// Engine 1 at 0x300-0x306, engine 2 the same set at + ENGINE_STRIDE.
constexpr uint16_t ID_ENGINE_BASE = 0x300;
constexpr uint16_t ENGINE_STRIDE = 0x20;
constexpr uint8_t ENGINE_COUNT = 2;
constexpr uint8_t ENGINE_FAST = 0x0;       // 10 Hz RPM, manifold, oil and fuel pressure
constexpr uint8_t ENGINE_SLOW = 0x1;       // 2 Hz temperatures, fuel flow, volts
constexpr uint8_t ENGINE_EGT_1_4 = 0x2;    // 2 Hz
constexpr uint8_t ENGINE_CHT_1_4 = 0x3;    // 2 Hz
constexpr uint8_t ENGINE_CYL_5_6 = 0x4;    // 2 Hz
constexpr uint8_t ENGINE_FUEL = 0x5;       // 1 Hz fuel, battery current, intake
constexpr uint8_t ENGINE_TOTALS = 0x6;     // 0.2 Hz engine time, fuel used, endurance

constexpr uint16_t ID_HEARTBEAT_BASE = 0x700;  // + node, 1 Hz

// Every data message and heartbeat is a full 8 bytes.
constexpr uint8_t FRAME_LENGTH = 8;

constexpr uint32_t DIFF_PRESSURE_PERIOD_MS = 50;
constexpr uint32_t HEARTBEAT_PERIOD_MS = 1000;

constexpr int32_t I32_NOT_AVAILABLE = INT32_MIN;
constexpr int16_t I16_NOT_AVAILABLE = INT16_MIN;
constexpr uint32_t U32_NOT_AVAILABLE = 0xFFFFFFFFu;
constexpr uint16_t U16_NOT_AVAILABLE = 0xFFFF;
constexpr uint8_t U8_NOT_AVAILABLE = 0xFF;

// GPS_VELOCITY fix type
constexpr uint8_t FIX_NONE = 0;
constexpr uint8_t FIX_2D = 2;
constexpr uint8_t FIX_3D = 3;
constexpr uint8_t FIX_3D_DGPS = 4;  // SBAS or DGPS
constexpr uint8_t FIX_RTK = 5;

// GPS_TIME flags
constexpr uint8_t TIME_VALID = 0x01;
constexpr uint8_t DATE_VALID = 0x02;
constexpr uint8_t LEAP_SECONDS_KNOWN = 0x04;

// DIFF_PRESSURE status bits
constexpr uint8_t STATUS_SENSOR_FAULT = 0x01;
constexpr uint8_t STATUS_OVER_RANGE = 0x02;

// Heartbeat states
enum class NodeState : uint8_t { Booting = 0, Running = 1, Degraded = 2, Fault = 3 };

inline void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
inline void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
inline uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
inline uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// 0x100: i32 pressure 0.01 Pa, i16 temperature 0.01 degC, u8 status, u8 sequence.
inline void encode_diff_pressure(uint8_t out[8], int32_t pressure_centi_pa,
                                 int16_t temp_centi_c, uint8_t status, uint8_t sequence)
{
    put_u32(&out[0], (uint32_t)pressure_centi_pa);
    put_u16(&out[4], (uint16_t)temp_centi_c);
    out[6] = status;
    out[7] = sequence;
}

// 0x200: i32 latitude, i32 longitude, 1e-7 deg.
inline void encode_gps_position(uint8_t out[8], int32_t lat_e7, int32_t lon_e7)
{
    put_u32(&out[0], (uint32_t)lat_e7);
    put_u32(&out[4], (uint32_t)lon_e7);
}

// 0x201: u16 ground speed 0.01 m/s, u16 track 0.01 deg, i16 vertical
// velocity 0.01 m/s up, u8 fix sequence, u8 fix type.
inline void encode_gps_velocity(uint8_t out[8], uint16_t speed_cms, uint16_t track_cdeg,
                                int16_t climb_cms, uint8_t sequence, uint8_t fix_type)
{
    put_u16(&out[0], speed_cms);
    put_u16(&out[2], track_cdeg);
    put_u16(&out[4], (uint16_t)climb_cms);
    out[6] = sequence;
    out[7] = fix_type;
}

// 0x202: i32 altitude MSL 1 mm, i16 geoid separation 0.1 m, u8 fix
// sequence, u8 reserved.
inline void encode_gps_altitude(uint8_t out[8], int32_t alt_mm, int16_t geoid_dm, uint8_t sequence)
{
    put_u32(&out[0], (uint32_t)alt_mm);
    put_u16(&out[4], (uint16_t)geoid_dm);
    out[6] = sequence;
    out[7] = U8_NOT_AVAILABLE;
}

// 0x203: u8 satellites, u8 HDOP 0.1, u16 horizontal, vertical and speed
// accuracy, 0.01 m and 0.01 m/s.
inline void encode_gps_quality(uint8_t out[8], uint8_t satellites, uint8_t hdop_dt,
                               uint16_t hacc_cm, uint16_t vacc_cm, uint16_t sacc_cms)
{
    out[0] = satellites;
    out[1] = hdop_dt;
    put_u16(&out[2], hacc_cm);
    put_u16(&out[4], vacc_cm);
    put_u16(&out[6], sacc_cms);
}

// 0x204: u32 UTC seconds since 1970, u16 milliseconds, u8 flags, u8 reserved.
inline void encode_gps_time(uint8_t out[8], uint32_t utc_s, uint16_t ms, uint8_t flags)
{
    put_u32(&out[0], utc_s);
    put_u16(&out[4], ms);
    out[6] = flags;
    out[7] = U8_NOT_AVAILABLE;
}

// 0x700 + node: u8 state, u8 device type, u16 version (major << 8 | minor), u32 uptime s.
inline void encode_heartbeat(uint8_t out[8], NodeState state, uint8_t device_type,
                             uint8_t version_major, uint8_t version_minor, uint32_t uptime_s)
{
    out[0] = (uint8_t)state;
    out[1] = device_type;
    put_u16(&out[2], (uint16_t)((version_major << 8) | version_minor));
    put_u32(&out[4], uptime_s);
}

// ---- Bootloader ------------------------------------------------------------
// Host -> node commands on BOOT_CMD, node -> host responses on BOOT_RSP,
// image data host -> node on BOOT_DATA. Byte 0 of a command and of its
// response is the opcode, byte 1 of a response the status.
constexpr uint16_t ID_BOOT_CMD_BASE = 0x740;   // + node
constexpr uint16_t ID_BOOT_RSP_BASE = 0x750;   // + node
constexpr uint16_t ID_BOOT_DATA_BASE = 0x760;  // + node
constexpr uint16_t ID_BOOT_END = 0x770;        // first identifier past them

constexpr uint16_t boot_cmd_id(uint8_t node) { return (uint16_t)(ID_BOOT_CMD_BASE + node); }
constexpr uint16_t boot_rsp_id(uint8_t node) { return (uint16_t)(ID_BOOT_RSP_BASE + node); }
constexpr uint16_t boot_data_id(uint8_t node) { return (uint16_t)(ID_BOOT_DATA_BASE + node); }

enum class BootOp : uint8_t {
    Enter = 0x01,   // [op, 'B','O','O','T']  -> [op, st, bl maj, bl min, flags, dev type, u16 max image KB]
    Erase = 0x02,   // [op, 0, 0, 0, u32 size] -> [op, st, 0, 0, u32 bytes erased]
    Write = 0x03,   // [op, 0, u16 len, u32 offset], then len bytes on BOOT_DATA
                    //                         -> [op, st, u16 len, u32 crc32 of the block]
    Verify = 0x04,  // [op]                    -> [op, st, check, 0, u32 crc32 of the image]
    Run = 0x05,     // [op]                    -> [op, st], then starts the application
};

enum class BootStatus : uint8_t {
    Ok = 0,
    UnknownCommand = 1,
    BadArgument = 2,     // out of the region, misaligned, too long
    NoSession = 3,       // Enter first (or: the application answers, not the bootloader)
    FlashError = 4,
    NotErased = 5,
    Timeout = 6,         // block data stopped arriving
    InvalidImage = 7,
    Busy = 8,            // application: refused, the aircraft looks airborne
    DataOverrun = 9,     // more data than the Write announced
};

constexpr uint8_t BOOT_FLAG_APP_VALID = 0x01;
constexpr uint8_t BOOT_FLAG_IN_BOOTLOADER = 0x02;

constexpr uint8_t BOOT_KEY[4] = {'B', 'O', 'O', 'T'};
constexpr uint16_t BOOT_BLOCK_MAX = 1024;
constexpr uint32_t BOOT_BLOCK_TIMEOUT_MS = 1000;

inline bool is_enter_command(const uint8_t *d, uint8_t len)
{
    return len >= 5 && d[0] == (uint8_t)BootOp::Enter && memcmp(&d[1], BOOT_KEY, 4) == 0;
}

} // namespace protocol
