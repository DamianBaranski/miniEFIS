// Updating a node's application over the CAN bus, through its bootloader
// (../miniEFIS_rsu/docs/BOOTLOADER.md): the host side of boot_engine.h.
//
// Portable: the bus and the clock come in through Link, so the display
// unit runs it on its CAN driver (miniEFIS/main/node_update.cpp) and the
// host tests against a simulated node (shared/test). tools/can_flash.py
// is the same sequence in Python.
//
//   Enter, repeated until the bootloader answers - a running application
//   restarts into it, one that does not answer is caught by switching the
//   node off and on meanwhile; Erase; Write in 1 KB blocks, each checked
//   by its CRC and sent again if its data was lost; Verify; Run.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace node_update {

struct Frame {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
};

// The bus as the updater needs it.
class Link
{
public:
    // Queues a standard data frame, waiting up to wait_ms for room.
    virtual bool send(const Frame &frame, uint32_t wait_ms) = 0;
    // The next bootloader response from any node, within timeout_ms.
    virtual bool receive(Frame &frame, uint32_t timeout_ms) = 0;
    // Forgets the responses waiting.
    virtual void discard_received() = 0;
    // Drops frames still queued for sending (after a failure).
    virtual void abandon_sends() = 0;
    // A millisecond clock.
    virtual uint32_t now_ms() = 0;

protected:
    ~Link() = default;
};

enum class Phase : uint8_t {
    Idle,
    Waiting,     // for the bootloader
    Erasing,
    Writing,
    Verifying,
    Starting,    // Run sent
    Done,        // the bootloader started the new application
    Failed,
};

const char *phase_name(Phase phase);

class Progress
{
public:
    // `percent` is how far through the image, while writing.
    virtual void report(Phase phase, uint8_t percent, const char *text) = 0;

protected:
    ~Progress() = default;
};

struct Timing {
    uint32_t wait_for_bootloader_ms = 30000;   // time to power-cycle by hand
    uint32_t enter_repeat_ms = 20;
    uint32_t erase_ms = 10000;                 // ~2 s for 56 KB on an F103
    uint32_t block_ms = 2000;
    uint32_t command_ms = 1000;
    uint32_t frame_wait_ms = 200;              // for room in the send queue
    int block_attempts = 3;
};

// What an image's header says (image.h).
struct ImageInfo {
    uint32_t size;
    uint32_t crc;
    uint8_t device_type;
    uint8_t major, minor, patch;
    char build[17];
};

// Whether `image` is a signed application for `device_type`: NULL if so,
// else why not. Fills `info` when given and the header could be read.
const char *check_image(const uint8_t *image, size_t length, uint8_t device_type,
                        ImageInfo *info);

class Updater
{
public:
    Updater(Link &link, Progress &progress, const Timing &timing = Timing());

    // Writes `image` to `node`, which must answer as `device_type`, and
    // starts it. True if done; else error() says why.
    bool run(uint8_t node, uint8_t device_type, const uint8_t *image, size_t length);

    const char *error() const { return m_error; }

    // From the bootloader's answer to Enter, once it has come.
    uint8_t bootloader_major() const { return m_bl_major; }
    uint8_t bootloader_minor() const { return m_bl_minor; }

private:
    bool fail(const char *format, ...) __attribute__((format(printf, 2, 3)));
    bool command(uint8_t op, const uint8_t *payload, uint8_t length, uint32_t timeout_ms,
                 Frame &rsp);
    bool response(uint8_t op, uint32_t timeout_ms, Frame &rsp);
    bool enter(uint32_t &room);
    bool write_block(uint32_t offset, const uint8_t *block, uint32_t length, bool &retry);
    bool flash(const uint8_t *image, size_t length, uint32_t image_crc);
    void report(Phase phase, uint8_t percent, const char *format, ...)
        __attribute__((format(printf, 4, 5)));

    Link &m_link;
    Progress &m_progress;
    Timing m_timing;
    uint8_t m_node = 0;
    uint8_t m_device_type = 0;
    uint8_t m_bl_major = 0, m_bl_minor = 0;
    uint8_t m_percent = 0;     // last reported, kept for a failure
    char m_error[128] = "";
};

} // namespace node_update
