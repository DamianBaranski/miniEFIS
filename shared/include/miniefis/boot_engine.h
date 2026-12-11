// The bootloader's command handling, apart from the hardware: frames in,
// frames out, flash through FlashOps. Portable, so the host tests drive it
// against a simulated flash.
#pragma once

#include <stdint.h>

#include "miniefis/protocol.h"

namespace boot {

struct Frame {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
};

class FlashOps
{
public:
    virtual bool erase_page(uint32_t address) = 0;
    // `len` is even and `address` halfword aligned.
    virtual bool program(uint32_t address, const uint8_t *data, uint32_t len) = 0;
    // Readable view of `len` bytes at `address`.
    virtual const uint8_t *read(uint32_t address, uint32_t len) = 0;

protected:
    ~FlashOps() = default;
};

struct Config {
    uint8_t node;
    uint8_t device_type;
    uint8_t version_major;
    uint8_t version_minor;
    uint32_t app_base;    // first byte of the application region
    uint32_t app_size;    // bytes, whole pages
    uint32_t page_size;
};

class Engine
{
public:
    Engine(const Config &config, FlashOps &flash);

    // A frame from the bus. Returns true when `response` is to be sent.
    bool on_frame(const Frame &frame, uint32_t now_ms, Frame &response);

    // Call often: ends a block whose data stopped arriving.
    bool poll(uint32_t now_ms, Frame &response);

    bool session_active() const { return m_session; }
    bool run_requested() const { return m_run; }
    bool app_valid();

private:
    using Status = protocol::BootStatus;
    using Op = protocol::BootOp;

    bool on_command(const uint8_t *d, uint8_t len, uint32_t now_ms, Frame &rsp);
    bool on_data(const uint8_t *d, uint8_t len, uint32_t now_ms, Frame &rsp);
    void reply(Frame &rsp, Op op, Status status) const;
    void finish_block(Frame &rsp);

    Config m_config;
    FlashOps &m_flash;
    bool m_session = false;
    bool m_run = false;
    uint32_t m_erased_to = 0;   // bytes from app_base known erased

    bool m_block_active = false;
    uint32_t m_block_offset = 0;
    uint16_t m_block_len = 0;
    uint16_t m_block_received = 0;
    uint32_t m_block_last_ms = 0;
    uint8_t m_block[protocol::BOOT_BLOCK_MAX];
};

} // namespace boot
