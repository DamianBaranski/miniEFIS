// Host tests for the portable parts of the RSU.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <iterator>
#include <string>
#include <vector>

#include "miniefis/boot_engine.h"
#include "miniefis/crc32.h"
#include "gps.h"
#include "gps_link.h"
#include "nmea.h"
#include "ubx.h"
#include "miniefis/image.h"
#include "pressure.h"
#include "miniefis/protocol.h"

// ---- A very small test harness ----------------------------------------------
static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond)                                                                   \
    do {                                                                              \
        g_checks++;                                                                   \
        if(!(cond)) {                                                                 \
            g_failures++;                                                             \
            std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);             \
        }                                                                             \
    } while(0)

#define CHECK_NEAR(a, b, tol) CHECK(std::fabs((double)(a) - (double)(b)) <= (tol))

struct Test {
    const char *name;
    std::function<void()> fn;
};
static std::vector<Test> &tests()
{
    static std::vector<Test> t;
    return t;
}
struct Register {
    Register(const char *n, std::function<void()> f) { tests().push_back({n, f}); }
};
#define TEST(name)                                                  \
    static void name();                                             \
    static Register reg_##name(#name, name);                        \
    static void name()

using namespace protocol;

// ---- CRC ----------------------------------------------------------------------
TEST(crc32_matches_zlib)
{
    const char *s = "123456789";
    CHECK(crc32::compute((const uint8_t *)s, 9) == 0xCBF43926u);
    // In pieces gives the same.
    uint32_t c = crc32::update(0, (const uint8_t *)s, 4);
    c = crc32::update(c, (const uint8_t *)s + 4, 5);
    CHECK(c == 0xCBF43926u);
    CHECK(crc32::compute(nullptr, 0) == 0);
}

// ---- Protocol packing ------------------------------------------------------------
TEST(diff_pressure_frame_layout)
{
    uint8_t f[8];
    encode_diff_pressure(f, -1234, I16_NOT_AVAILABLE, STATUS_OVER_RANGE, 7);
    int32_t p;
    std::memcpy(&p, f, 4);  // host is little-endian, as the bus
    CHECK(p == -1234);
    CHECK(f[4] == 0x00 && f[5] == 0x80);
    CHECK(f[6] == STATUS_OVER_RANGE);
    CHECK(f[7] == 7);
}

TEST(heartbeat_frame_layout)
{
    uint8_t f[8];
    encode_heartbeat(f, NodeState::Degraded, 3, 1, 2, 0x01020304);
    CHECK(f[0] == 2 && f[1] == 3);
    CHECK(get_u16(&f[2]) == 0x0102);
    CHECK(get_u32(&f[4]) == 0x01020304);
}

TEST(boot_ids_stay_clear_of_the_data_ranges)
{
    CHECK(boot_cmd_id(NODE_AIR_DATA) == 0x743);
    CHECK(boot_rsp_id(NODE_AIR_DATA) == 0x753);
    CHECK(boot_data_id(NODE_AIR_DATA) == 0x763);
    // Heartbeats are 0x700-0x70F.
    CHECK(boot_cmd_id(15) > 0x70F && boot_data_id(15) < 0x780);
}

// ---- Pressure ------------------------------------------------------------------------
static pressure::AdcMeans adc_for(float ratio, float supply_v)
{
    const float divider = 18.0f / 28.0f;
    const float vdda = 3.3f;
    pressure::AdcMeans m;
    m.supply = supply_v * divider / vdda * 4095.0f;
    m.sensor = m.supply * ratio;
    m.vrefint = 1.20f / vdda * 4095.0f;
    return m;
}

static const pressure::SensorConfig SENSOR = pressure::asdx_001pg_5v(18.0f / 28.0f);

TEST(pressure_transfer_function)
{
    auto r = pressure::convert(adc_for(0.10f, 5.0f), SENSOR);
    CHECK(r.valid);
    CHECK_NEAR(r.pressure_pa, 0.0, 0.01);
    CHECK_NEAR(r.supply_v, 5.0, 0.01);
    CHECK(r.status == 0);

    r = pressure::convert(adc_for(0.90f, 5.0f), SENSOR);
    CHECK_NEAR(r.pressure_pa, 6894.757, 0.1);
    CHECK(r.status == 0);

    r = pressure::convert(adc_for(0.50f, 5.0f), SENSOR);
    CHECK_NEAR(r.pressure_pa, 6894.757 / 2, 0.1);
}

TEST(pressure_is_ratiometric)
{
    // Supply 4.8 V or 5.2 V: same ratio, same pressure.
    const auto lo = pressure::convert(adc_for(0.3f, 4.8f), SENSOR);
    const auto hi = pressure::convert(adc_for(0.3f, 5.2f), SENSOR);
    CHECK(lo.valid && hi.valid);
    CHECK_NEAR(lo.pressure_pa, hi.pressure_pa, 0.01);
    CHECK_NEAR(lo.supply_v, 4.8, 0.01);
}

TEST(pressure_faults)
{
    // Open sensor wire: the divider pulls the pin to 0.
    auto r = pressure::convert(adc_for(0.0f, 5.0f), SENSOR);
    CHECK(!r.valid && (r.status & STATUS_SENSOR_FAULT));
    CHECK(pressure::to_centi_pa(r) == I32_NOT_AVAILABLE);
    // Shorted to the supply.
    r = pressure::convert(adc_for(1.0f, 5.0f), SENSOR);
    CHECK(!r.valid);
    // Supply out of tolerance.
    r = pressure::convert(adc_for(0.5f, 4.5f), SENSOR);
    CHECK(!r.valid);
    r = pressure::convert(adc_for(0.5f, 5.5f), SENSOR);
    CHECK(!r.valid);
    // No supply reading at all.
    r = pressure::convert({100.0f, 0.0f, 1489.0f}, SENSOR);
    CHECK(!r.valid);
}

TEST(pressure_over_range)
{
    auto r = pressure::convert(adc_for(0.93f, 5.0f), SENSOR);
    CHECK(r.valid && (r.status & STATUS_OVER_RANGE));
    // Slightly negative at rest is fine...
    r = pressure::convert(adc_for(0.098f, 5.0f), SENSOR);
    CHECK(r.valid && r.status == 0 && r.pressure_pa < 0);
    // ...well negative is not (pitot and static swapped).
    r = pressure::convert(adc_for(0.055f, 5.0f), SENSOR);  // -388 Pa
    CHECK(r.valid && (r.status & STATUS_OVER_RANGE));
}

TEST(pressure_wire_value)
{
    pressure::Reading r{};
    r.valid = true;
    r.pressure_pa = 42.126f;
    CHECK(pressure::to_centi_pa(r) == 4213);
    r.pressure_pa = -1.005f;
    CHECK(pressure::to_centi_pa(r) == -101 || pressure::to_centi_pa(r) == -100);
    r.pressure_pa = 1e9f;
    CHECK(pressure::to_centi_pa(r) == 2000000000);
}

// ---- Images ------------------------------------------------------------------------
constexpr uint32_t FLASH_KB = 64;
constexpr uint32_t APP_BASE_ADDR = 0x08002000;
constexpr uint32_t APP_REGION = FLASH_KB * 1024 - 8 * 1024;

// A plausible application image of `size` bytes (multiple of 8), signed.
static std::vector<uint8_t> make_image(uint32_t size, uint8_t device = image::DEVICE_AIR_DATA,
                                       bool sign = true)
{
    std::vector<uint8_t> img(size);
    for(uint32_t i = 0; i < size; i++)
        img[i] = (uint8_t)(i * 31 + 7);
    const uint32_t sp = 0x20005000, reset = APP_BASE_ADDR + 0x201;
    std::memcpy(&img[0], &sp, 4);
    std::memcpy(&img[4], &reset, 4);
    image::Header h{};
    h.magic = image::HEADER_MAGIC;
    h.header_version = image::HEADER_VERSION;
    h.device_type = device;
    h.image_size = sign ? size : 0;
    h.version_major = 0;
    h.version_minor = 1;
    std::strncpy(h.build, "test", sizeof h.build);
    std::memcpy(&img[image::HEADER_OFFSET], &h, sizeof h);
    if(sign)
    {
        const uint32_t crc = image::compute_crc(img.data(), size);
        std::memcpy(&img[image::CRC_FIELD_OFFSET], &crc, 4);
    }
    return img;
}

static image::Check check_in_region(const std::vector<uint8_t> &img)
{
    std::vector<uint8_t> region(APP_REGION, 0xFF);
    std::copy(img.begin(), img.end(), region.begin());
    return image::check(region.data(), APP_REGION, APP_BASE_ADDR, image::DEVICE_AIR_DATA);
}

TEST(image_check)
{
    CHECK(check_in_region(make_image(4096)) == image::Check::Ok);
    CHECK(check_in_region(make_image(4096, 2)) == image::Check::WrongDevice);
    CHECK(check_in_region(make_image(4096, 3, false)) == image::Check::BadSize);

    auto img = make_image(4096);
    img[3000] ^= 1;
    CHECK(check_in_region(img) == image::Check::BadCrc);

    img = make_image(4096);
    const uint32_t bad_sp = 0x08000000;
    std::memcpy(&img[0], &bad_sp, 4);
    CHECK(check_in_region(img) == image::Check::BadVectors);

    std::vector<uint8_t> erased(APP_REGION, 0xFF);
    CHECK(image::check(erased.data(), APP_REGION, APP_BASE_ADDR, 3) == image::Check::NoHeader);
}

#if defined(PYTHON) && defined(SIGN_IMAGE)
TEST(sign_image_py_agrees_with_the_bootloader)
{
    // Unsigned image of an odd length: the tool pads and signs it.
    auto img = make_image(4096, image::DEVICE_AIR_DATA, false);
    img.resize(4093);
    const std::string in = std::string(SCRATCH_DIR) + "/unsigned.bin";
    const std::string out = std::string(SCRATCH_DIR) + "/signed";
    std::ofstream(in, std::ios::binary).write((const char *)img.data(), (std::streamsize)img.size());
    const std::string cmd = std::string(PYTHON) + " " + SIGN_IMAGE + " --app " + in +
                            " --base 0x08002000 --out " + out + " > /dev/null";
    CHECK(std::system(cmd.c_str()) == 0);
    std::ifstream f(out + ".bin", std::ios::binary);
    std::vector<uint8_t> signed_img((std::istreambuf_iterator<char>(f)), {});
    CHECK(signed_img.size() == 4096);
    CHECK(check_in_region(signed_img) == image::Check::Ok);
}
#endif

// ---- Bootloader engine ------------------------------------------------------------
// Simulated F103 flash: 1 KB pages, halfword programming only onto erased
// cells, as the real part (it reports PGERR otherwise).
class FakeFlash final : public boot::FlashOps
{
public:
    std::vector<uint8_t> mem = std::vector<uint8_t>(FLASH_KB * 1024, 0xA5);
    int erases = 0;
    bool fail_program = false;

    bool erase_page(uint32_t address) override
    {
        if(address % 1024 || !inside(address, 1024))
            return false;
        std::fill_n(&mem[address - 0x08000000], 1024, 0xFF);
        erases++;
        return true;
    }
    bool program(uint32_t address, const uint8_t *data, uint32_t len) override
    {
        if(fail_program || address % 2 || len % 2 || !inside(address, len))
            return false;
        for(uint32_t i = 0; i < len; i += 2)
        {
            uint8_t *p = &mem[address - 0x08000000 + i];
            if(p[0] != 0xFF || p[1] != 0xFF)
                return false;
            p[0] = data[i];
            p[1] = data[i + 1];
        }
        return true;
    }
    const uint8_t *read(uint32_t address, uint32_t len) override
    {
        return inside(address, len) ? &mem[address - 0x08000000] : nullptr;
    }

private:
    static bool inside(uint32_t a, uint32_t len)
    {
        return a >= 0x08000000 && a + len <= 0x08000000 + FLASH_KB * 1024;
    }
};

struct Rig {
    FakeFlash flash;
    boot::Engine engine{boot::Config{NODE_AIR_DATA, image::DEVICE_AIR_DATA, 1, 0, APP_BASE_ADDR,
                                     APP_REGION, 1024},
                        flash};
    uint32_t now = 0;

    // Sends a command; returns the response (id 0 if none).
    boot::Frame cmd(std::vector<uint8_t> bytes)
    {
        boot::Frame f{boot_cmd_id(NODE_AIR_DATA), (uint8_t)bytes.size(), {}};
        std::memcpy(f.data, bytes.data(), bytes.size());
        boot::Frame rsp{};
        if(!engine.on_frame(f, now, rsp))
            rsp.id = 0;
        return rsp;
    }
    boot::Frame data(const uint8_t *d, uint8_t len)
    {
        boot::Frame f{boot_data_id(NODE_AIR_DATA), len, {}};
        std::memcpy(f.data, d, len);
        boot::Frame rsp{};
        if(!engine.on_frame(f, now, rsp))
            rsp.id = 0;
        return rsp;
    }
    boot::Frame enter() { return cmd({0x01, 'B', 'O', 'O', 'T'}); }
    boot::Frame erase(uint32_t size)
    {
        std::vector<uint8_t> c{0x02, 0, 0, 0, 0, 0, 0, 0};
        put_u32(&c[4], size);
        return cmd(c);
    }
    boot::Frame write_cmd(uint32_t offset, uint16_t len)
    {
        std::vector<uint8_t> c{0x03, 0, 0, 0, 0, 0, 0, 0};
        put_u16(&c[2], len);
        put_u32(&c[4], offset);
        return cmd(c);
    }
    // Write a whole block; returns the final response.
    boot::Frame write(uint32_t offset, const uint8_t *bytes, uint16_t len)
    {
        boot::Frame r = write_cmd(offset, len);
        if(r.id)
            return r;
        for(uint16_t i = 0; i < len; i += 8)
        {
            r = data(bytes + i, (uint8_t)std::min<int>(8, len - i));
            if(r.id)
                return r;
        }
        return r;
    }
    boot::Frame flash_image(const std::vector<uint8_t> &img)
    {
        boot::Frame r = erase((uint32_t)img.size());
        if(r.data[1] != 0)
            return r;
        for(uint32_t off = 0; off < img.size(); off += 1024)
        {
            const uint16_t len = (uint16_t)std::min<size_t>(1024, img.size() - off);
            r = write(off, &img[off], len);
            if(r.data[1] != 0)
                return r;
        }
        return cmd({0x04});
    }
};

static uint8_t st(const boot::Frame &f) { return f.data[1]; }
static constexpr uint8_t S(BootStatus s) { return (uint8_t)s; }

TEST(boot_needs_a_session)
{
    Rig rig;
    CHECK(st(rig.erase(1024)) == S(BootStatus::NoSession));
    CHECK(rig.flash.erases == 0);
    CHECK(st(rig.cmd({0x01, 'N', 'O', 'P', 'E'})) == S(BootStatus::BadArgument));
    CHECK(!rig.engine.session_active());
    CHECK(st(rig.cmd({0x77})) == S(BootStatus::UnknownCommand));
}

TEST(boot_enter_reports)
{
    Rig rig;
    const auto r = rig.enter();
    CHECK(r.id == boot_rsp_id(NODE_AIR_DATA));
    CHECK(r.data[0] == 0x01 && st(r) == 0);
    CHECK(r.data[2] == 1 && r.data[3] == 0);
    CHECK(r.data[4] == BOOT_FLAG_IN_BOOTLOADER);  // nothing valid flashed
    CHECK(r.data[5] == image::DEVICE_AIR_DATA);
    CHECK(get_u16(&r.data[6]) == 56);
    CHECK(rig.engine.session_active());
}

TEST(boot_full_update)
{
    Rig rig;
    const auto bootloader_before =
        std::vector<uint8_t>(rig.flash.mem.begin(), rig.flash.mem.begin() + 8192);
    const auto img = make_image(10 * 1024 + 520);
    rig.enter();
    const auto v = rig.flash_image(img);
    CHECK(v.data[0] == 0x04 && st(v) == 0);
    CHECK(get_u32(&v.data[4]) == image::compute_crc(img.data(), (uint32_t)img.size()));
    CHECK(rig.engine.app_valid());
    CHECK(std::equal(img.begin(), img.end(), rig.flash.mem.begin() + 8192));
    CHECK(std::equal(bootloader_before.begin(), bootloader_before.end(), rig.flash.mem.begin()));
    CHECK(rig.flash.erases == 11);
    CHECK(st(rig.cmd({0x05})) == 0);
    CHECK(rig.engine.run_requested());
}

TEST(boot_write_block_crc)
{
    Rig rig;
    rig.enter();
    rig.erase(2048);
    std::vector<uint8_t> block(1024);
    for(size_t i = 0; i < block.size(); i++)
        block[i] = (uint8_t)(i ^ 0x5A);
    const auto r = rig.write(1024, block.data(), 1024);
    CHECK(st(r) == 0);
    CHECK(get_u16(&r.data[2]) == 1024);
    CHECK(get_u32(&r.data[4]) == crc32::compute(block.data(), 1024));
}

TEST(boot_refuses_writes_outside_the_region_or_unerased)
{
    Rig rig;
    rig.enter();
    uint8_t d[8] = {};
    CHECK(st(rig.write(0, d, 8)) == S(BootStatus::NotErased));  // no erase yet
    CHECK(st(rig.erase(APP_REGION + 1)) == S(BootStatus::BadArgument));
    CHECK(st(rig.erase(0)) == S(BootStatus::BadArgument));
    CHECK(st(rig.erase(APP_REGION)) == 0);
    CHECK(st(rig.write_cmd(APP_REGION - 8, 16)) == S(BootStatus::BadArgument));
    CHECK(st(rig.write_cmd(0xFFFFFFF0u, 16)) == S(BootStatus::BadArgument));
    CHECK(st(rig.write_cmd(1, 8)) == S(BootStatus::BadArgument));
    CHECK(st(rig.write_cmd(0, 7)) == S(BootStatus::BadArgument));
    CHECK(st(rig.write_cmd(0, 1026)) == S(BootStatus::BadArgument));
    // Writing the same place twice.
    CHECK(st(rig.write(0, d, 8)) == 0);
    CHECK(st(rig.write(0, d, 8)) == S(BootStatus::NotErased));
    // The bootloader's own flash was never touched.
    for(uint32_t i = 0; i < 8192; i++)
        if(rig.flash.mem[i] != 0xA5)
        {
            CHECK(false);
            break;
        }
}

TEST(boot_block_timeout_and_overrun)
{
    Rig rig;
    rig.enter();
    rig.erase(1024);
    uint8_t d[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    CHECK(rig.write_cmd(0, 16).id == 0);
    CHECK(rig.data(d, 8).id == 0);
    boot::Frame r{};
    CHECK(!rig.engine.poll(rig.now + 500, r));
    CHECK(rig.engine.poll(rig.now + 1001, r));
    CHECK(r.data[0] == 0x03 && st(r) == S(BootStatus::Timeout));
    CHECK(get_u16(&r.data[2]) == 8);
    // Nothing reached the flash, so the block can be sent again.
    CHECK(st(rig.write(0, (const uint8_t *)"abcdefghijklmnop", 16)) == 0);

    rig.write_cmd(16, 8);
    rig.data(d, 6);
    CHECK(st(rig.data(d, 4)) == S(BootStatus::DataOverrun));
    // Stray data after that is ignored.
    CHECK(rig.data(d, 8).id == 0);
}

TEST(boot_flash_error_is_reported)
{
    Rig rig;
    rig.enter();
    rig.erase(1024);
    rig.flash.fail_program = true;
    uint8_t d[8] = {};
    CHECK(st(rig.write(0, d, 8)) == S(BootStatus::FlashError));
}

TEST(boot_interrupted_update_leaves_no_valid_image)
{
    Rig rig;
    const auto img = make_image(4096);
    rig.enter();
    CHECK(st(rig.flash_image(img)) == 0);
    CHECK(rig.engine.app_valid());
    // New update: erased, half written, then the power goes.
    rig.erase(4096);
    rig.write(0, img.data(), 1024);
    CHECK(!rig.engine.app_valid());
    CHECK(st(rig.cmd({0x04})) == S(BootStatus::InvalidImage));
    CHECK(st(rig.cmd({0x05})) == S(BootStatus::InvalidImage));
    CHECK(!rig.engine.run_requested());
}

TEST(boot_wrong_device_image_is_refused)
{
    Rig rig;
    rig.enter();
    const auto v = rig.flash_image(make_image(2048, 2));
    CHECK(st(v) == S(BootStatus::InvalidImage));
    CHECK(v.data[2] == (uint8_t)image::Check::WrongDevice);
}

TEST(boot_ignores_other_nodes)
{
    Rig rig;
    boot::Frame f{boot_cmd_id(4), 5, {0x01, 'B', 'O', 'O', 'T'}};
    boot::Frame rsp{};
    CHECK(!rig.engine.on_frame(f, 0, rsp));
    f.id = ID_DIFF_PRESSURE;
    CHECK(!rig.engine.on_frame(f, 0, rsp));
    CHECK(!rig.engine.session_active());
}

// ---- NMEA ------------------------------------------------------------------------------
// Frames a sentence body ("GPGGA,...") with '$', its checksum and CRLF.
static std::string nmea_line(const std::string &body)
{
    uint8_t sum = 0;
    for(char c : body)
        sum ^= (uint8_t)c;
    char tail[8];
    std::snprintf(tail, sizeof tail, "*%02X\r\n", sum);
    return "$" + body + tail;
}

// Feeds text to an assembler; the sentences it completes.
static std::vector<std::string> assemble(nmea::Assembler &a, const std::string &text)
{
    std::vector<std::string> out;
    for(char c : text)
        if(a.feed((uint8_t)c))
            out.emplace_back(a.sentence(), a.length());
    return out;
}

static nmea::Sentence parsed(const std::string &body)
{
    nmea::Sentence s;
    std::memset(&s, 0, sizeof s);
    CHECK(nmea::parse(body.c_str(), body.size(), s));
    return s;
}

TEST(nmea_assembler_checks_the_checksum)
{
    nmea::Assembler a;
    // The textbook example, with its published checksum.
    auto got = assemble(a, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n");
    CHECK(got.size() == 1 && got[0] == "GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,");
    got = assemble(a, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48\r\n");
    CHECK(got.empty());                                   // wrong checksum
    got = assemble(a, "$GPGGA,123519,4807.038,N\r\n");
    CHECK(got.empty());                                   // none at all
    got = assemble(a, "$GPGGA,12\xB5\x62\x01\x07" + nmea_line("GPGSA,A,3,,,,,,,,,,,,,1.0,0.9,0.5"));
    CHECK(got.size() == 1 && got[0].rfind("GPGSA", 0) == 0);  // binary in between, then a good one
    got = assemble(a, "$" + std::string(150, 'A') + "\r\n" + nmea_line("GNRMC,,V,,,,,,,,,,N"));
    CHECK(got.size() == 1);                               // too long, then a good one
    CHECK(a.accepted() == 3);
}

TEST(nmea_gga)
{
    auto s = parsed("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,");
    CHECK(s.type == nmea::Type::Gga);
    const nmea::Gga &g = s.gga;
    CHECK(g.time.valid && g.time.ms_of_day == (12 * 3600 + 35 * 60 + 19) * 1000u);
    CHECK(g.position_valid && g.lat_e7 == 481173000 && g.lon_e7 == 115166667);
    CHECK(g.quality == 1);
    CHECK(g.satellites_valid && g.satellites == 8);
    CHECK(g.hdop_valid && g.hdop_dt == 9);
    CHECK(g.altitude_valid && g.altitude_mm == 545400);
    CHECK(g.geoid_valid && g.geoid_dm == 469);

    // u-blox precision, southern and western, fractional seconds, below sea level.
    s = parsed("GNGGA,093005.20,5209.94213,S,02058.02612,W,2,12,0.62,-12.3456,M,33.95,M,,0000");
    CHECK(s.gga.lat_e7 == -521657022 && s.gga.lon_e7 == 209671020 * -1);
    CHECK(s.gga.time.ms_of_day == (9 * 3600 + 30 * 60 + 5) * 1000u + 200);
    CHECK(s.gga.altitude_mm == -12346);  // rounded half away from zero
    CHECK(s.gga.geoid_dm == 340);
    CHECK(s.gga.hdop_dt == 6);

    // No fix yet: everything empty.
    s = parsed("GPGGA,,,,,,0,00,99.99,,,,,,");
    CHECK(!s.gga.time.valid && !s.gga.position_valid && s.gga.quality == 0);
    CHECK(!s.gga.altitude_valid && s.gga.satellites_valid && s.gga.satellites == 0);

    // Nonsense is refused field by field.
    s = parsed("GPGGA,256199,4807.038,X,01171.000,E,1,08,0.9,5x5.4,M,46.9,M,,");
    CHECK(!s.gga.time.valid && !s.gga.position_valid && !s.gga.altitude_valid);
}

TEST(nmea_rmc)
{
    auto s = parsed("GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W");
    CHECK(s.type == nmea::Type::Rmc);
    const nmea::Rmc &r = s.rmc;
    CHECK(r.active);
    CHECK(r.speed_valid && r.speed_cms == 1152);  // 22.4 kn
    CHECK(r.track_valid && r.track_cdeg == 8440);
    CHECK(r.date_valid && r.year == 1994 && r.month == 3 && r.day == 23);

    s = parsed("GNRMC,093005.20,A,5209.94213,N,02058.02612,E,0.012,,111226,,,N,V");
    CHECK(!s.rmc.active);                          // mode N: not valid
    CHECK(!s.rmc.track_valid);                     // empty when standing still
    CHECK(s.rmc.year == 2026);
    s = parsed("GNRMC,093005.20,V,,,,,,,111226,,,N,V");
    CHECK(!s.rmc.active && !s.rmc.speed_valid && s.rmc.date_valid);
    s = parsed("GPRMC,000000,A,0000.000,N,00000.000,E,0,360.0,010100,,");
    CHECK(s.rmc.track_cdeg == 0);                  // 360 is north
}

TEST(nmea_gsa_gst_and_others)
{
    auto s = parsed("GNGSA,A,2,05,12,,,,,,,,,,,2.5,1.2,2.1,1");
    CHECK(s.type == nmea::Type::Gsa && s.gsa.mode == 2);
    s = parsed("GPGST,172814.0,0.006,0.023,0.020,273.6,1.25,2.50,0.059");
    CHECK(s.type == nmea::Type::Gst);
    CHECK(s.gst.horizontal_valid && s.gst.horizontal_cm == 280);  // hypot(1.25, 2.5) = 2.795
    CHECK(s.gst.vertical_valid && s.gst.vertical_cm == 6);
    s = parsed("GPGSV,3,1,11,03,03,111,00,04,15,270,00,06,01,010,00,13,06,292,00");
    CHECK(s.type == nmea::Type::Other);
    s = parsed("PUBX,00,081350.00,4717.113210,N");
    CHECK(s.type == nmea::Type::Other);
    nmea::Sentence bad;
    CHECK(!nmea::parse("GPGSA,A,7", 9, bad));
}

TEST(nmea_dates)
{
    CHECK(nmea::days_from_civil(1970, 1, 1) == 0);
    CHECK(nmea::days_from_civil(2000, 3, 1) == 11017);
    CHECK(nmea::days_from_civil(1994, 3, 23) * 86400LL + 12 * 3600 + 35 * 60 + 19 == 764426119LL);
}

// ---- GPS node ---------------------------------------------------------------------------
static bool feed(gps::Receiver &r, const std::string &body)
{
    return r.on_sentence(body.c_str(), body.size());
}

TEST(gps_fix_needs_gga_and_rmc_of_the_same_time)
{
    gps::Receiver r;
    CHECK(!feed(r, "GNRMC,093005.00,A,5209.94213,N,02058.02612,E,64.150,92.50,111226,,,A,V"));
    CHECK(!feed(r, "GNGSA,A,3,05,12,,,,,,,,,,,1.5,0.62,1.2,1"));
    CHECK(!feed(r, "GNGGA,093004.80,5209.94213,N,02058.02612,E,1,12,0.62,300.0,M,33.9,M,,"));
    CHECK(feed(r, "GNGGA,093005.00,5209.94213,N,02058.02612,E,1,12,0.62,300.0,M,33.9,M,,"));
    const gps::Fix &f = r.fix();
    CHECK(f.fix_type == FIX_3D);
    CHECK(f.position_valid && f.lat_e7 == 521657022 && f.lon_e7 == 209671020);
    CHECK(f.speed_valid && f.speed_cms == 3300);  // 64.15 kn = 33.00 m/s
    CHECK(f.track_valid && f.track_cdeg == 9250);
    CHECK(f.altitude_valid && f.altitude_mm == 300000 && f.geoid_dm == 339);
    CHECK(f.date_valid && f.utc_s == 1796981405u && f.utc_ms == 0);

    // GGA first this time, as some receivers send it.
    CHECK(!feed(r, "GNGGA,093005.20,5209.94213,N,02058.02612,E,2,12,0.62,300.0,M,33.9,M,,"));
    CHECK(feed(r, "GNRMC,093005.20,A,5209.94213,N,02058.02612,E,64.150,92.50,111226,,,D,V"));
    CHECK(r.fix().fix_type == FIX_3D_DGPS && r.fix().utc_ms == 200);
}

TEST(gps_fix_types)
{
    auto fix_with = [](const char *gsa, const char *quality) {
        gps::Receiver r;
        if(gsa)
            feed(r, gsa);
        feed(r, "GPRMC,120000,A,5000.000,N,01000.000,E,1.0,10.0,010126,,,A");
        feed(r, std::string("GPGGA,120000,5000.000,N,01000.000,E,") + quality + ",07,1.1,100.0,M,30.0,M,,");
        return r.fix();
    };
    CHECK(fix_with(nullptr, "1").fix_type == FIX_3D);  // no GSA: assumed 3D
    CHECK(fix_with("GPGSA,A,3,,,,,,,,,,,,,1,1,1", "4").fix_type == FIX_RTK);
    CHECK(fix_with("GPGSA,A,3,,,,,,,,,,,,,1,1,1", "6").fix_type == FIX_NONE);  // dead reckoning
    const gps::Fix two = fix_with("GPGSA,A,2,,,,,,,,,,,,,1,1,1", "1");
    CHECK(two.fix_type == FIX_2D && two.position_valid && !two.altitude_valid);
    CHECK(fix_with("GPGSA,A,1,,,,,,,,,,,,,,,", "1").fix_type == FIX_NONE);
}

TEST(gps_frames_with_a_fix)
{
    gps::Receiver r;
    feed(r, "GNGST,093004.80,,,,,1.25,2.50,3.10");
    feed(r, "GNRMC,093005.00,A,5209.94213,N,02058.02612,E,64.150,92.50,111226,,,A,V");
    CHECK(feed(r, "GNGGA,093005.00,5209.94213,N,02058.02612,E,1,12,0.62,300.0,M,33.9,M,,"));

    gps::Frame b[3];
    gps::Receiver::burst(r.fix(), 41, b);
    CHECK(b[0].id == 0x200 && b[1].id == 0x201 && b[2].id == 0x202);
    CHECK((int32_t)get_u32(&b[0].data[0]) == 521657022 && (int32_t)get_u32(&b[0].data[4]) == 209671020);
    CHECK(get_u16(&b[1].data[0]) == 3300 && get_u16(&b[1].data[2]) == 9250);
    CHECK(get_u16(&b[1].data[4]) == 0x8000);  // no vertical velocity in NMEA
    CHECK(b[1].data[6] == 41 && b[1].data[7] == FIX_3D);
    CHECK((int32_t)get_u32(&b[2].data[0]) == 300000 && (int16_t)get_u16(&b[2].data[4]) == 339);
    CHECK(b[2].data[6] == 41 && b[2].data[7] == 0xFF);

    gps::Frame q;
    gps::Receiver::quality(r.fix(), q);
    CHECK(q.id == 0x203 && q.data[0] == 12 && q.data[1] == 6);
    CHECK(get_u16(&q.data[2]) == 280 && get_u16(&q.data[4]) == 310 && get_u16(&q.data[6]) == 0xFFFF);

    gps::Frame t;
    gps::Receiver::time(r.fix(), t);
    CHECK(t.id == 0x204 && get_u32(&t.data[0]) == 1796981405u && get_u16(&t.data[4]) == 0);
    CHECK(t.data[6] == (TIME_VALID | DATE_VALID) && t.data[7] == 0xFF);
}

TEST(gps_frames_without_a_fix)
{
    gps::Receiver r;
    // A receiver just switched on: no time, no position.
    feed(r, "GPRMC,,V,,,,,,,,,,N");
    CHECK(feed(r, "GPGGA,,,,,,0,00,99.99,,,,,,"));
    gps::Frame b[3];
    gps::Receiver::burst(r.fix(), 0, b);
    CHECK(get_u32(&b[0].data[0]) == 0x80000000u && get_u32(&b[0].data[4]) == 0x80000000u);
    CHECK(get_u16(&b[1].data[0]) == 0xFFFF && get_u16(&b[1].data[2]) == 0xFFFF);
    CHECK(b[1].data[7] == FIX_NONE);
    CHECK(get_u32(&b[2].data[0]) == 0x80000000u && get_u16(&b[2].data[4]) == 0x8000);
    gps::Frame q, t;
    gps::Receiver::quality(r.fix(), q);
    CHECK(q.data[0] == 0 && q.data[1] == 0xFF && get_u16(&q.data[2]) == 0xFFFF);
    gps::Receiver::time(r.fix(), t);
    CHECK(get_u32(&t.data[0]) == 0xFFFFFFFFu && t.data[6] == 0);

    // Time from its clock, still no fix: sent, but not marked valid.
    feed(r, "GPRMC,120000.00,V,,,,,,,111226,,,N");
    CHECK(feed(r, "GPGGA,120000.00,,,,,0,00,99.99,,,,,,"));
    gps::Receiver::time(r.fix(), t);
    CHECK(get_u32(&t.data[0]) != 0xFFFFFFFFu && t.data[6] == 0);
}

TEST(gps_gsa_and_gst_expire)
{
    gps::Receiver r;
    feed(r, "GPGSA,A,2,,,,,,,,,,,,,1,1,1");
    feed(r, "GPGST,120000,,,,,1.0,1.0,1.0");
    int fixes = 0;
    for(int i = 0; i < 4; i++)
    {
        char t[16];
        std::snprintf(t, sizeof t, "12000%d", i);
        feed(r, std::string("GPRMC,") + t + ",A,5000.000,N,01000.000,E,1.0,10.0,010126,,,A");
        fixes += feed(r, std::string("GPGGA,") + t + ",5000.000,N,01000.000,E,1,07,1.1,100.0,M,30.0,M,,");
        if(i < 3)  // the fix it came before, and two more
            CHECK(r.fix().fix_type == FIX_2D && r.fix().hacc_valid);
        else
            CHECK(r.fix().fix_type == FIX_3D && !r.fix().hacc_valid);  // stale: dropped
    }
    CHECK(fixes == 4);
}

// ---- GPS link -----------------------------------------------------------------------------
struct FakePort final : gps::Port {
    std::vector<uint32_t> bauds;
    std::vector<std::vector<uint8_t>> writes;
    bool done = true;
    void set_baud(uint32_t b) override { bauds.push_back(b); }
    void write(const uint8_t *d, size_t n) override { writes.emplace_back(d, d + n); }
    bool tx_done() override { return done; }
};

// UBX messages in a write, as (class << 8 | id).
static std::vector<uint16_t> ubx_ids(const std::vector<uint8_t> &w)
{
    std::vector<uint16_t> ids;
    size_t i = 0;
    while(i + 8 <= w.size())
    {
        CHECK(w[i] == 0xB5 && w[i + 1] == 0x62);
        const uint16_t len = get_u16(&w[i + 4]);
        uint8_t a = 0, b = 0;
        for(size_t k = i + 2; k < i + 6 + len; k++)
        {
            a = (uint8_t)(a + w[k]);
            b = (uint8_t)(b + a);
        }
        CHECK(w[i + 6 + len] == a && w[i + 7 + len] == b);
        ids.push_back((uint16_t)(w[i + 2] << 8 | w[i + 3]));
        i += 8 + len;
    }
    CHECK(i == w.size());
    return ids;
}

TEST(gps_ubx_message)
{
    // The well-known "5 Hz" CFG-RATE.
    const uint8_t payload[] = {0xC8, 0x00, 0x01, 0x00, 0x01, 0x00};
    uint8_t out[16];
    CHECK(gps::ubx_message(out, 0x06, 0x08, payload, 6) == 14);
    const uint8_t expected[] = {0xB5, 0x62, 0x06, 0x08, 0x06, 0x00, 0xC8, 0x00,
                                0x01, 0x00, 0x01, 0x00, 0xDE, 0x6A};
    CHECK(std::memcmp(out, expected, 14) == 0);
}

TEST(gps_link_finds_and_sets_up_a_ublox)
{
    FakePort port;
    gps::Link link(port, true, 5);
    uint32_t t = 0;
    link.start(t);
    CHECK(port.bauds.back() == 115200 && link.state() == gps::Link::State::Searching);
    t += gps::Link::SEARCH_DWELL_MS;
    link.update(t);
    CHECK(port.bauds.back() == 9600);

    // Heard at 9600: rate change first...
    link.on_sentence(t);
    CHECK(link.state() == gps::Link::State::Configuring);
    port.done = false;
    link.update(t);
    CHECK(port.writes.size() == 1 && ubx_ids(port.writes[0]) == (std::vector<uint16_t>{0x0600, 0x068A}));
    CHECK(get_u32(&port.writes[0][6 + 8]) == 115200);  // CFG-PRT baud field
    link.update(t + 10);
    CHECK(port.bauds.back() == 9600);  // not until it has gone out
    port.done = true;
    link.update(t + 20);
    CHECK(port.bauds.back() == 115200);

    // ...then, at the new rate, the fix rate and the sentences.
    link.update(t + 20 + gps::Link::SETTLE_MS);
    link.update(t + 21 + gps::Link::SETTLE_MS);
    CHECK(port.writes.size() == 2);
    const auto ids = ubx_ids(port.writes[1]);
    CHECK(ids.size() == 10 && ids.front() == 0x0608 && ids.back() == 0x068A);
    CHECK(get_u16(&port.writes[1][6]) == 200);  // 5 Hz
    // NAV-PVT switched on, CFG-MSG 01 07 rate 1, after the seven NMEA ones.
    {
        size_t i = 0;
        for(int k = 0; k < 8; k++)
            i += 8 + get_u16(&port.writes[1][i + 4]);
        const uint8_t *pvt = &port.writes[1][i + 6];
        CHECK(port.writes[1][i + 3] == 0x01 && pvt[0] == 0x01 && pvt[1] == 0x07 && pvt[2] == 1);
    }
    // And UBX out on the port, NMEA too.
    CHECK(get_u16(&port.writes[0][6 + 14]) == 0x0003);
    link.update(t + 22 + gps::Link::SETTLE_MS);
    CHECK(link.receiving());

    // It answers, then goes quiet (power cycled): searched for and set up again.
    t += 1000;
    link.on_sentence(t);
    link.update(t + gps::Link::LOST_MS);
    CHECK(link.state() == gps::Link::State::Searching && port.bauds.back() == 115200);
    link.update(t + gps::Link::LOST_MS + gps::Link::SEARCH_DWELL_MS);
    link.on_sentence(t + gps::Link::LOST_MS + gps::Link::SEARCH_DWELL_MS);
    CHECK(link.state() == gps::Link::State::Configuring);
}

TEST(gps_link_gives_up_on_a_receiver_that_is_not_a_ublox)
{
    FakePort port;
    gps::Link link(port, true, 5);
    uint32_t t = 0;
    link.start(t);
    for(int attempt = 0; attempt < 3; attempt++)
    {
        // Search until 9600, where it really is.
        while(port.bauds.back() != 9600)
        {
            t += gps::Link::SEARCH_DWELL_MS;
            link.update(t);
        }
        link.on_sentence(t);
        if(attempt < gps::Link::MAX_SETUPS)
        {
            CHECK(link.state() == gps::Link::State::Configuring);
            for(int i = 0; i < 5; i++)
                link.update(t += gps::Link::SETTLE_MS);
            CHECK(link.receiving() && port.bauds.back() == 115200);
            link.update(t += gps::Link::LOST_MS);  // never heard at 115200
            CHECK(link.state() == gps::Link::State::Searching);
        }
        else
        {
            CHECK(link.receiving() && port.bauds.back() == 9600);  // taken as it is
        }
    }
    CHECK(port.writes.size() == 4);
}

// ---- UBX NAV-PVT -----------------------------------------------------------------------
struct Pvt {
    uint8_t fix_type = 3;
    uint8_t flags = 0x01;        // gnssFixOK
    uint8_t valid = 0x07;        // date, time, fully resolved
    uint16_t year = 2026;
    uint8_t month = 12, day = 11, hour = 9, minute = 30, second = 5;
    int32_t nano = 0;
    int32_t lat = 521657022, lon = 209671020;
    int32_t height = 333900, msl = 300000;
    uint32_t hacc = 1250, vacc = 3100, sacc = 180;
    int32_t vel_d = -2340;       // climbing 2.34 m/s
    int32_t gspeed = 33000;
    int32_t head = 9250000;      // 92.5 deg
    uint8_t sats = 12;
};

static std::vector<uint8_t> nav_pvt_payload(const Pvt &v)
{
    std::vector<uint8_t> p(92, 0);
    put_u32(&p[0], 123456);
    put_u16(&p[4], v.year);
    p[6] = v.month; p[7] = v.day; p[8] = v.hour; p[9] = v.minute; p[10] = v.second;
    p[11] = v.valid;
    put_u32(&p[16], (uint32_t)v.nano);
    p[20] = v.fix_type;
    p[21] = v.flags;
    p[23] = v.sats;
    put_u32(&p[24], (uint32_t)v.lon);
    put_u32(&p[28], (uint32_t)v.lat);
    put_u32(&p[32], (uint32_t)v.height);
    put_u32(&p[36], (uint32_t)v.msl);
    put_u32(&p[40], v.hacc);
    put_u32(&p[44], v.vacc);
    put_u32(&p[56], (uint32_t)v.vel_d);
    put_u32(&p[60], (uint32_t)v.gspeed);
    put_u32(&p[64], (uint32_t)v.head);
    put_u32(&p[68], v.sacc);
    put_u16(&p[76], 150);
    return p;
}

static std::vector<uint8_t> nav_pvt_frame(const Pvt &v)
{
    const auto p = nav_pvt_payload(v);
    std::vector<uint8_t> f(p.size() + 8);
    gps::ubx_message(f.data(), 0x01, 0x07, p.data(), (uint16_t)p.size());
    return f;
}

static bool feed_pvt(gps::Receiver &r, const Pvt &v)
{
    const auto p = nav_pvt_payload(v);
    ubx::NavPvt pvt;
    CHECK(ubx::parse_nav_pvt(p.data(), (uint16_t)p.size(), pvt));
    return r.on_nav_pvt(pvt);
}

TEST(ubx_assembler_among_nmea)
{
    // NMEA, a NAV-PVT, NMEA again, all on one line: each assembler finds its own.
    std::vector<uint8_t> line;
    const std::string gga = nmea_line("GNGGA,093005.00,5209.94213,N,02058.02612,E,1,12,0.62,300.0,M,33.9,M,,");
    line.insert(line.end(), gga.begin(), gga.end());
    const auto frame = nav_pvt_frame(Pvt{});
    line.insert(line.end(), frame.begin(), frame.end());
    line.insert(line.end(), gga.begin(), gga.end());

    nmea::Assembler text;
    ubx::Assembler binary;
    int sentences = 0, frames = 0;
    for(uint8_t b : line)
    {
        if(binary.feed(b))
        {
            frames++;
            CHECK(binary.cls() == 0x01 && binary.id() == 0x07 && binary.length() == 92);
        }
        if(text.feed(b))
            sentences++;
    }
    CHECK(sentences == 2 && frames == 1);

    // A damaged checksum is refused; the next good frame is still found.
    auto bad = frame;
    bad[50] ^= 0x10;
    ubx::Assembler a;
    int ok = 0;
    for(uint8_t b : bad)
        ok += a.feed(b);
    for(uint8_t b : frame)
        ok += a.feed(b);
    CHECK(ok == 1 && a.rejected() == 1);

    // Longer than kept: skipped, and the stream stays in step.
    std::vector<uint8_t> big(300, 0xB5), out(308);
    gps::ubx_message(out.data(), 0x0A, 0x04, big.data(), 300);
    ubx::Assembler s;
    ok = 0;
    for(uint8_t b : out)
        ok += s.feed(b);
    for(uint8_t b : frame)
        ok += s.feed(b);
    CHECK(ok == 1 && s.accepted() == 2 && s.cls() == 0x01);
}

TEST(nav_pvt_fix_and_frames)
{
    gps::Receiver r;
    // HDOP from the GGA before it.
    feed(r, "GNGGA,093004.80,5209.94213,N,02058.02612,E,1,12,0.62,300.0,M,33.9,M,,");
    CHECK(feed_pvt(r, Pvt{}));
    const gps::Fix &f = r.fix();
    CHECK(r.from_ubx());
    CHECK(f.fix_type == FIX_3D && f.position_valid && f.lat_e7 == 521657022);
    CHECK(f.speed_cms == 3300 && f.track_cdeg == 9250);
    CHECK(f.altitude_mm == 300000 && f.geoid_dm == 339);
    CHECK(f.hdop_valid && f.hdop_dt == 6);
    CHECK(f.hacc_cm == 125 && f.vacc_cm == 310);
    CHECK(f.climb_valid && f.climb_cms == 234);
    CHECK(f.sacc_valid && f.sacc_cms == 18);
    CHECK(f.date_valid && f.utc_s == 1796981405u && f.utc_ms == 0 && f.leap_known);

    gps::Frame b[3];
    gps::Receiver::burst(f, 9, b);
    CHECK((int16_t)get_u16(&b[1].data[4]) == 234);   // vertical velocity, no longer n/a
    gps::Frame q;
    gps::Receiver::quality(f, q);
    CHECK(get_u16(&q.data[6]) == 18);                 // speed accuracy
    gps::Frame t;
    gps::Receiver::time(f, t);
    CHECK(t.data[6] == (TIME_VALID | DATE_VALID | LEAP_SECONDS_KNOWN));

    // Negative nano: 09:30:05 less 0.25 s.
    Pvt early;
    early.nano = -250000000;
    feed_pvt(r, early);
    CHECK(r.fix().utc_s == 1796981404u && r.fix().utc_ms == 750);

    // Not fully resolved yet: the leap seconds flag stays off.
    Pvt unresolved;
    unresolved.valid = 0x03;
    feed_pvt(r, unresolved);
    gps::Receiver::time(r.fix(), t);
    CHECK(t.data[6] == (TIME_VALID | DATE_VALID));
}

TEST(nav_pvt_fix_types)
{
    auto type = [](uint8_t fix_type, uint8_t flags) {
        gps::Receiver r;
        Pvt v;
        v.fix_type = fix_type;
        v.flags = flags;
        feed_pvt(r, v);
        return r.fix();
    };
    CHECK(type(3, 0x01).fix_type == FIX_3D);
    CHECK(type(3, 0x03).fix_type == FIX_3D_DGPS);
    CHECK(type(3, 0x81).fix_type == FIX_RTK);        // carrier phase fixed
    CHECK(type(4, 0x01).fix_type == FIX_3D);         // GNSS + dead reckoning
    CHECK(type(2, 0x01).fix_type == FIX_2D && !type(2, 0x01).climb_valid);
    const gps::Fix none = type(3, 0x00);             // gnssFixOK clear
    CHECK(none.fix_type == FIX_NONE && !none.position_valid && !none.climb_valid);
    CHECK(type(1, 0x01).fix_type == FIX_NONE);       // dead reckoning alone
    CHECK(type(5, 0x01).fix_type == FIX_NONE);       // time only
}

TEST(nav_pvt_takes_over_from_nmea_and_back)
{
    gps::Receiver r;
    auto pair = [&](const char *t) {
        feed(r, std::string("GNRMC,") + t + ",A,5209.94213,N,02058.02612,E,64.150,92.50,111226,,,A,V");
        return feed(r, std::string("GNGGA,") + t + ",5209.94213,N,02058.02612,E,1,12,0.62,300.0,M,33.9,M,,");
    };
    CHECK(pair("093005.00"));          // NMEA alone: its pairs are fixes
    CHECK(!r.from_ubx());
    CHECK(feed_pvt(r, Pvt{}));
    CHECK(!pair("093005.20"));         // NAV-PVT coming: the pairs are not
    CHECK(!pair("093005.40"));
    CHECK(r.fix().climb_valid);        // still NAV-PVT's
    CHECK(pair("093005.60"));          // it stopped: NMEA again
    CHECK(!r.from_ubx() && !r.fix().climb_valid);
}

TEST(gps_link_without_setup_only_searches)
{
    FakePort port;
    gps::Link link(port, false, 5);
    link.start(0);
    link.on_sentence(100);
    CHECK(link.receiving() && link.baud() == 115200 && port.writes.empty());
}

int main()
{
    for(const Test &t : tests())
    {
        const int before = g_failures;
        t.fn();
        std::printf("%s %s\n", g_failures == before ? "ok  " : "FAIL", t.name);
    }
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
