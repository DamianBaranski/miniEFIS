// Host tests for the shared code: the display unit's node updater driving
// the bootloader's real command engine over a simulated bus, the way the
// DU updates the RSU. The node's flash is a simulated STM32F103's.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "miniefis/boot_engine.h"
#include "miniefis/crc32.h"
#include "miniefis/image.h"
#include "miniefis/node_updater.h"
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
using node_update::Phase;

// ---- The node ---------------------------------------------------------------------
constexpr uint32_t FLASH_KB = 64;
constexpr uint32_t APP_BASE = 0x08002000;
constexpr uint32_t APP_REGION = FLASH_KB * 1024 - 8 * 1024;
constexpr uint32_t LISTEN_WINDOW_MS = 150;

// F103 flash: 1 KB pages, halfword programming only onto erased cells.
class FakeFlash final : public boot::FlashOps
{
public:
    std::vector<uint8_t> mem = std::vector<uint8_t>(FLASH_KB * 1024, 0xA5);
    int erases = 0;
    int programs = 0;
    int fail_from_program = -1;   // this program call and later fail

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
        if(fail_from_program >= 0 && programs++ >= fail_from_program)
            return false;
        if(address % 2 || len % 2 || !inside(address, len))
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

// The node and the bus between it and the updater, on a simulated clock
// that moves only while the updater waits for an answer.
class SimBus final : public node_update::Link
{
public:
    enum class Mode {
        Off,           // nothing on the bus
        App,           // the application: answers Enter, restarts into the bootloader
        AppSilent,     // an application that does not answer
        Bootloader,
    };

    uint8_t node = NODE_AIR_DATA;
    uint8_t device_type = image::DEVICE_AIR_DATA;
    uint32_t region = APP_REGION;
    Mode mode = Mode::App;
    bool airborne = false;            // the application answers Busy
    uint32_t power_cycle_at = 0;      // AppSilent/Off: when it is switched off and on
    int drop_data_frame = -1;         // this BOOT_DATA frame (counted from 0) is lost

    FakeFlash flash;
    uint32_t now = 0;
    int data_frames = 0;
    int writes = 0;
    int enters = 0;
    bool started = false;             // the bootloader started the application

    bool send(const node_update::Frame &f, uint32_t) override
    {
        if(mode == Mode::Off)
            return false;   // nobody acknowledges: the queue fills
        if(f.id == boot_data_id(node))
        {
            if(data_frames++ == drop_data_frame)
                return true;
        }
        else if(f.id == boot_cmd_id(node))
        {
            if(f.data[0] == (uint8_t)BootOp::Enter)
                enters++;
            if(f.data[0] == (uint8_t)BootOp::Write)
                writes++;
        }
        else
            return true;

        switch(mode)
        {
        case Mode::App:
            if(f.id == boot_cmd_id(node) && is_enter_command(f.data, f.len))
            {
                answer({(uint8_t)BootOp::Enter,
                        (uint8_t)(airborne ? BootStatus::Busy : BootStatus::Ok), 0, 1,
                        BOOT_FLAG_APP_VALID, device_type, 0, 0});
                if(!airborne)
                    power_up(true);   // the boot request: it stays
            }
            break;
        case Mode::Bootloader:
        {
            boot::Frame in{f.id, f.len, {}};
            std::memcpy(in.data, f.data, f.len);
            boot::Frame rsp{};
            if(m_engine->on_frame(in, now, rsp))
                m_out.push_back(convert(rsp));
            if(m_engine->run_requested() && m_engine->app_valid())
            {
                started = true;
                mode = Mode::App;
            }
            break;
        }
        default:
            break;
        }
        return true;
    }

    bool receive(node_update::Frame &f, uint32_t timeout_ms) override
    {
        const uint32_t end = now + timeout_ms;
        for(;;)
        {
            if(!m_out.empty())
            {
                f = m_out.front();
                m_out.pop_front();
                return true;
            }
            if(now >= end)
                return false;
            tick();
        }
    }

    void discard_received() override { m_out.clear(); }
    void abandon_sends() override {}
    uint32_t now_ms() override { return now; }

    bool app_valid() { return engine().app_valid(); }
    bool holds(const std::vector<uint8_t> &img)
    {
        return std::equal(img.begin(), img.end(), flash.mem.begin() + (APP_BASE - 0x08000000));
    }

private:
    boot::Engine &engine()
    {
        if(!m_engine)
            m_engine = std::make_unique<boot::Engine>(
                boot::Config{node, device_type, 1, 2, APP_BASE, region, 1024}, flash);
        return *m_engine;
    }

    void power_up(bool requested)
    {
        m_engine.reset();
        engine();
        m_stay = requested || !m_engine->app_valid();
        m_boot_ms = now;
        mode = Mode::Bootloader;
    }

    void tick()
    {
        now++;
        if((mode == Mode::AppSilent || mode == Mode::Off) && power_cycle_at && now == power_cycle_at)
            power_up(false);
        if(mode != Mode::Bootloader)
            return;
        boot::Frame rsp{};
        if(m_engine->poll(now, rsp))
            m_out.push_back(convert(rsp));
        // Nobody caught it in its listen window: it starts the old application.
        if(!m_stay && !m_engine->session_active() && now - m_boot_ms >= LISTEN_WINDOW_MS)
            mode = Mode::AppSilent;
    }

    void answer(std::initializer_list<uint8_t> bytes)
    {
        node_update::Frame f{boot_rsp_id(node), 8, {}};
        std::copy(bytes.begin(), bytes.end(), f.data);
        m_out.push_back(f);
    }

    static node_update::Frame convert(const boot::Frame &b)
    {
        node_update::Frame f{b.id, b.len, {}};
        std::memcpy(f.data, b.data, 8);
        return f;
    }

    std::unique_ptr<boot::Engine> m_engine;
    std::deque<node_update::Frame> m_out;
    bool m_stay = false;
    uint32_t m_boot_ms = 0;
};

struct Recorder final : node_update::Progress {
    std::vector<Phase> phases;
    std::vector<std::string> texts;
    uint8_t last_percent = 0;
    void report(Phase phase, uint8_t percent, const char *text) override
    {
        if(phases.empty() || phases.back() != phase)
            phases.push_back(phase);
        texts.push_back(text);
        last_percent = percent;
    }
    bool saw(Phase p) const { return std::find(phases.begin(), phases.end(), p) != phases.end(); }
};

// A plausible application image of `size` bytes (multiple of 8), signed.
static std::vector<uint8_t> make_image(uint32_t size, uint8_t device = image::DEVICE_AIR_DATA,
                                       bool sign = true)
{
    std::vector<uint8_t> img(size);
    for(uint32_t i = 0; i < size; i++)
        img[i] = (uint8_t)(i * 31 + 7);
    const uint32_t sp = 0x20005000, reset = APP_BASE + 0x201;
    std::memcpy(&img[0], &sp, 4);
    std::memcpy(&img[4], &reset, 4);
    image::Header h{};
    h.magic = image::HEADER_MAGIC;
    h.header_version = image::HEADER_VERSION;
    h.device_type = device;
    h.image_size = sign ? size : 0;
    h.version_major = 2;
    h.version_minor = 3;
    h.version_patch = 4;
    std::strncpy(h.build, "test", sizeof h.build);
    std::memcpy(&img[image::HEADER_OFFSET], &h, sizeof h);
    if(sign)
    {
        const uint32_t crc = image::compute_crc(img.data(), size);
        std::memcpy(&img[image::CRC_FIELD_OFFSET], &crc, 4);
    }
    return img;
}

static bool contains(const std::string &text, const char *part)
{
    return text.find(part) != std::string::npos;
}

// ---- Image check --------------------------------------------------------------------
TEST(check_image_accepts_a_signed_image)
{
    const auto img = make_image(6000);
    node_update::ImageInfo info{};
    CHECK(node_update::check_image(img.data(), img.size(), 3, &info) == nullptr);
    CHECK(info.size == 6000 && info.device_type == 3);
    CHECK(info.major == 2 && info.minor == 3 && info.patch == 4);
    CHECK(std::string(info.build) == "test");
}

TEST(check_image_refuses)
{
    CHECK(node_update::check_image(nullptr, 0, 3, nullptr) != nullptr);
    const auto other = make_image(4096, image::DEVICE_AIR_DATA + 1);
    CHECK(contains(node_update::check_image(other.data(), other.size(), 3, nullptr), "another"));
    const auto unsigned_img = make_image(4096, 3, false);
    CHECK(contains(node_update::check_image(unsigned_img.data(), 4096, 3, nullptr), "not signed"));
    auto cut = make_image(4096);
    CHECK(contains(node_update::check_image(cut.data(), 4000, 3, nullptr), "truncated"));
    cut[2000] ^= 0x40;
    CHECK(contains(node_update::check_image(cut.data(), cut.size(), 3, nullptr), "CRC"));
    std::vector<uint8_t> erased(4096, 0xFF);
    CHECK(contains(node_update::check_image(erased.data(), 4096, 3, nullptr), "no image header"));
}

// ---- Updates ------------------------------------------------------------------------
TEST(update_from_a_running_application)
{
    SimBus bus;
    Recorder progress;
    node_update::Updater updater(bus, progress);
    const auto img = make_image(10 * 1024 + 520);

    CHECK(updater.run(NODE_AIR_DATA, image::DEVICE_AIR_DATA, img.data(), img.size()));
    CHECK(bus.holds(img));
    CHECK(bus.app_valid());
    CHECK(bus.started);
    CHECK(bus.writes == 11);
    CHECK(bus.flash.erases == 11);
    CHECK(updater.bootloader_major() == 1 && updater.bootloader_minor() == 2);
    CHECK((progress.phases == std::vector<Phase>{Phase::Waiting, Phase::Erasing, Phase::Writing,
                                                 Phase::Verifying, Phase::Starting, Phase::Done}));
    CHECK(progress.last_percent == 100);
    CHECK(bus.now < 1000);  // nothing waited on a timeout
}

TEST(update_refused_when_airborne)
{
    SimBus bus;
    bus.airborne = true;
    Recorder progress;
    node_update::Updater updater(bus, progress);
    const auto img = make_image(4096);

    CHECK(!updater.run(NODE_AIR_DATA, image::DEVICE_AIR_DATA, img.data(), img.size()));
    CHECK(contains(updater.error(), "refused"));
    CHECK(bus.flash.erases == 0);
    CHECK(bus.mode == SimBus::Mode::App);   // still flying on its application
    CHECK(progress.phases.back() == Phase::Failed);
}

TEST(update_refuses_a_bad_image_before_sending)
{
    SimBus bus;
    Recorder progress;
    node_update::Updater updater(bus, progress);
    const auto img = make_image(4096, image::DEVICE_AIR_DATA, false);

    CHECK(!updater.run(NODE_AIR_DATA, image::DEVICE_AIR_DATA, img.data(), img.size()));
    CHECK(contains(updater.error(), "not signed"));
    CHECK(bus.enters == 0);
    CHECK((progress.phases == std::vector<Phase>{Phase::Failed}));
}

TEST(update_catches_a_silent_application_at_power_up)
{
    SimBus bus;
    bus.mode = SimBus::Mode::AppSilent;
    bus.power_cycle_at = 5000;
    Recorder progress;
    node_update::Updater updater(bus, progress);
    const auto img = make_image(4096);

    CHECK(updater.run(NODE_AIR_DATA, image::DEVICE_AIR_DATA, img.data(), img.size()));
    CHECK(bus.holds(img) && bus.started);
    CHECK(bus.now >= 5000 && bus.now < 6000);
}

TEST(update_gives_up_when_nobody_answers)
{
    SimBus bus;
    bus.mode = SimBus::Mode::AppSilent;
    Recorder progress;
    node_update::Timing timing;
    timing.wait_for_bootloader_ms = 2000;
    node_update::Updater updater(bus, progress, timing);
    const auto img = make_image(4096);

    CHECK(!updater.run(NODE_AIR_DATA, image::DEVICE_AIR_DATA, img.data(), img.size()));
    CHECK(contains(updater.error(), "no answer"));
    CHECK(bus.now >= 2000 && bus.now < 2100);
    CHECK(bus.enters >= 90);   // every 20 ms
}

TEST(update_sends_a_block_again_when_its_data_is_lost)
{
    SimBus bus;
    bus.drop_data_frame = 200;   // in the second block
    Recorder progress;
    node_update::Updater updater(bus, progress);
    const auto img = make_image(3 * 1024);

    CHECK(updater.run(NODE_AIR_DATA, image::DEVICE_AIR_DATA, img.data(), img.size()));
    CHECK(bus.holds(img) && bus.started);
    CHECK(bus.writes == 4);   // three blocks, the second twice
    bool told = false;
    for(const auto &t : progress.texts)
        told |= contains(t, "timeout, sending it again");
    CHECK(told);
}

TEST(update_stops_on_a_flash_error)
{
    SimBus bus;
    bus.flash.fail_from_program = 1;   // the second block
    Recorder progress;
    node_update::Updater updater(bus, progress);
    const auto img = make_image(4 * 1024);

    CHECK(!updater.run(NODE_AIR_DATA, image::DEVICE_AIR_DATA, img.data(), img.size()));
    CHECK(contains(updater.error(), "flash error"));
    CHECK(bus.writes == 2);   // not sent again: it may be half written
    CHECK(!bus.app_valid());  // the node stays in its bootloader, ready for another try
    CHECK(!bus.started);
    CHECK(progress.last_percent == 25);   // how far it got
}

TEST(update_checks_the_node_is_the_right_device)
{
    SimBus bus;
    bus.device_type = DEVICE_TYPE_ENGINE;
    Recorder progress;
    node_update::Updater updater(bus, progress);
    const auto img = make_image(4096);

    CHECK(!updater.run(NODE_AIR_DATA, image::DEVICE_AIR_DATA, img.data(), img.size()));
    CHECK(contains(updater.error(), "device type 4"));
    CHECK(bus.flash.erases == 0);
}

TEST(update_checks_the_image_fits)
{
    SimBus bus;
    bus.region = 8 * 1024;
    Recorder progress;
    node_update::Updater updater(bus, progress);
    const auto img = make_image(10 * 1024);

    CHECK(!updater.run(NODE_AIR_DATA, image::DEVICE_AIR_DATA, img.data(), img.size()));
    CHECK(contains(updater.error(), "room for 8192"));
    CHECK(bus.flash.erases == 0);
}

TEST(update_reaches_another_node)
{
    SimBus bus;
    bus.node = NODE_ENGINE_2;
    bus.device_type = DEVICE_TYPE_ENGINE;
    Recorder progress;
    node_update::Updater updater(bus, progress);
    const auto img = make_image(2048, DEVICE_TYPE_ENGINE);

    CHECK(updater.run(NODE_ENGINE_2, DEVICE_TYPE_ENGINE, img.data(), img.size()));
    CHECK(bus.holds(img) && bus.started);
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
