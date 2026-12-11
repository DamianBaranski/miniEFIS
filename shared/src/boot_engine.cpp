#include "miniefis/boot_engine.h"

#include <string.h>

#include "miniefis/crc32.h"
#include "miniefis/image.h"

namespace boot {

using protocol::get_u16;
using protocol::get_u32;
using protocol::put_u16;
using protocol::put_u32;

Engine::Engine(const Config &config, FlashOps &flash) : m_config(config), m_flash(flash) {}

bool Engine::app_valid()
{
    const uint8_t *app = m_flash.read(m_config.app_base, m_config.app_size);
    return image::check(app, m_config.app_size, m_config.app_base, m_config.device_type) ==
           image::Check::Ok;
}

void Engine::reply(Frame &rsp, Op op, Status status) const
{
    rsp.id = protocol::boot_rsp_id(m_config.node);
    rsp.len = 8;
    memset(rsp.data, 0, sizeof rsp.data);
    rsp.data[0] = (uint8_t)op;
    rsp.data[1] = (uint8_t)status;
}

bool Engine::on_frame(const Frame &frame, uint32_t now_ms, Frame &response)
{
    if(frame.id == protocol::boot_cmd_id(m_config.node))
        return on_command(frame.data, frame.len, now_ms, response);
    if(frame.id == protocol::boot_data_id(m_config.node))
        return on_data(frame.data, frame.len, now_ms, response);
    return false;
}

bool Engine::on_command(const uint8_t *d, uint8_t len, uint32_t now_ms, Frame &rsp)
{
    if(len == 0)
        return false;
    const Op op = (Op)d[0];

    // A new command abandons a block still being received.
    m_block_active = false;

    if(op == Op::Enter)
    {
        if(!protocol::is_enter_command(d, len))
        {
            reply(rsp, op, Status::BadArgument);
            return true;
        }
        m_session = true;
        reply(rsp, op, Status::Ok);
        rsp.data[2] = m_config.version_major;
        rsp.data[3] = m_config.version_minor;
        rsp.data[4] = (uint8_t)(protocol::BOOT_FLAG_IN_BOOTLOADER |
                                (app_valid() ? protocol::BOOT_FLAG_APP_VALID : 0));
        rsp.data[5] = m_config.device_type;
        put_u16(&rsp.data[6], (uint16_t)(m_config.app_size / 1024));
        return true;
    }

    if(op != Op::Erase && op != Op::Write && op != Op::Verify && op != Op::Run)
    {
        reply(rsp, op, Status::UnknownCommand);
        return true;
    }
    if(!m_session)
    {
        reply(rsp, op, Status::NoSession);
        return true;
    }

    switch(op)
    {
    case Op::Erase:
    {
        if(len < 8)
        {
            reply(rsp, op, Status::BadArgument);
            return true;
        }
        const uint32_t size = get_u32(&d[4]);
        if(size == 0 || size > m_config.app_size)
        {
            reply(rsp, op, Status::BadArgument);
            return true;
        }
        const uint32_t pages = (size + m_config.page_size - 1) / m_config.page_size;
        m_erased_to = 0;
        // From the first page: the header goes first, so an update cut short
        // leaves no image that looks valid.
        for(uint32_t p = 0; p < pages; p++)
        {
            if(!m_flash.erase_page(m_config.app_base + p * m_config.page_size))
            {
                reply(rsp, op, Status::FlashError);
                return true;
            }
            m_erased_to = (p + 1) * m_config.page_size;
        }
        reply(rsp, op, Status::Ok);
        put_u32(&rsp.data[4], m_erased_to);
        return true;
    }

    case Op::Write:
    {
        if(len < 8)
        {
            reply(rsp, op, Status::BadArgument);
            return true;
        }
        const uint16_t block_len = get_u16(&d[2]);
        const uint32_t offset = get_u32(&d[4]);
        if(block_len == 0 || block_len > protocol::BOOT_BLOCK_MAX || block_len % 2 != 0 ||
           offset % 2 != 0 || offset > m_config.app_size ||
           block_len > m_config.app_size - offset)
        {
            reply(rsp, op, Status::BadArgument);
            return true;
        }
        if(offset + block_len > m_erased_to)
        {
            reply(rsp, op, Status::NotErased);
            return true;
        }
        m_block_active = true;
        m_block_offset = offset;
        m_block_len = block_len;
        m_block_received = 0;
        m_block_last_ms = now_ms;
        return false;  // answered when the data is in
    }

    case Op::Verify:
    {
        uint32_t crc = 0;
        const uint8_t *app = m_flash.read(m_config.app_base, m_config.app_size);
        const image::Check c = image::check(app, m_config.app_size, m_config.app_base,
                                            m_config.device_type, &crc);
        reply(rsp, op, c == image::Check::Ok ? Status::Ok : Status::InvalidImage);
        rsp.data[2] = (uint8_t)c;
        put_u32(&rsp.data[4], crc);
        return true;
    }

    case Op::Run:
        if(!app_valid())
        {
            reply(rsp, op, Status::InvalidImage);
            return true;
        }
        m_run = true;
        reply(rsp, op, Status::Ok);
        return true;

    default:
        break;
    }
    return false;
}

bool Engine::on_data(const uint8_t *d, uint8_t len, uint32_t now_ms, Frame &rsp)
{
    if(!m_block_active)
        return false;  // stray data: ignored
    if(len > m_block_len - m_block_received)
    {
        m_block_active = false;
        reply(rsp, Op::Write, Status::DataOverrun);
        return true;
    }
    memcpy(&m_block[m_block_received], d, len);
    m_block_received = (uint16_t)(m_block_received + len);
    m_block_last_ms = now_ms;
    if(m_block_received < m_block_len)
        return false;
    finish_block(rsp);
    return true;
}

void Engine::finish_block(Frame &rsp)
{
    m_block_active = false;
    const uint32_t address = m_config.app_base + m_block_offset;

    const uint8_t *current = m_flash.read(address, m_block_len);
    for(uint16_t i = 0; i < m_block_len; i++)
    {
        if(current[i] != 0xFF)
        {
            reply(rsp, Op::Write, Status::NotErased);
            return;
        }
    }

    if(!m_flash.program(address, m_block, m_block_len) ||
       memcmp(m_flash.read(address, m_block_len), m_block, m_block_len) != 0)
    {
        reply(rsp, Op::Write, Status::FlashError);
        return;
    }

    reply(rsp, Op::Write, Status::Ok);
    put_u16(&rsp.data[2], m_block_len);
    put_u32(&rsp.data[4], crc32::compute(m_flash.read(address, m_block_len), m_block_len));
}

bool Engine::poll(uint32_t now_ms, Frame &response)
{
    if(m_block_active && now_ms - m_block_last_ms > protocol::BOOT_BLOCK_TIMEOUT_MS)
    {
        m_block_active = false;
        reply(response, Op::Write, Status::Timeout);
        put_u16(&response.data[2], m_block_received);
        return true;
    }
    return false;
}

} // namespace boot
