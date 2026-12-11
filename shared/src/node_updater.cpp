#include "miniefis/node_updater.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "miniefis/crc32.h"
#include "miniefis/image.h"
#include "miniefis/protocol.h"

namespace node_update {

using protocol::BootOp;
using protocol::BootStatus;
using protocol::get_u16;
using protocol::get_u32;
using protocol::put_u16;
using protocol::put_u32;

namespace {

const char *status_name(uint8_t status)
{
    switch((BootStatus)status)
    {
    case BootStatus::Ok: return "ok";
    case BootStatus::UnknownCommand: return "unknown command";
    case BootStatus::BadArgument: return "bad argument";
    case BootStatus::NoSession: return "no session";
    case BootStatus::FlashError: return "flash error";
    case BootStatus::NotErased: return "not erased";
    case BootStatus::Timeout: return "timeout";
    case BootStatus::InvalidImage: return "invalid image";
    case BootStatus::Busy: return "busy - the node reads an airspeed, it only updates on the ground";
    case BootStatus::DataOverrun: return "data overrun";
    }
    return "unknown status";
}

const char *op_name(uint8_t op)
{
    switch((BootOp)op)
    {
    case BootOp::Enter: return "Enter";
    case BootOp::Erase: return "Erase";
    case BootOp::Write: return "Write";
    case BootOp::Verify: return "Verify";
    case BootOp::Run: return "Run";
    }
    return "?";
}

} // namespace

const char *phase_name(Phase phase)
{
    switch(phase)
    {
    case Phase::Idle: return "idle";
    case Phase::Waiting: return "waiting";
    case Phase::Erasing: return "erasing";
    case Phase::Writing: return "writing";
    case Phase::Verifying: return "verifying";
    case Phase::Starting: return "starting";
    case Phase::Done: return "done";
    case Phase::Failed: return "failed";
    }
    return "?";
}

const char *check_image(const uint8_t *data, size_t length, uint8_t device_type, ImageInfo *info)
{
    if(data == nullptr || length < image::HEADER_OFFSET + sizeof(image::Header))
        return "too short to be an application image";

    image::Header h;
    memcpy(&h, data + image::HEADER_OFFSET, sizeof h);

    if(h.magic != image::HEADER_MAGIC || h.header_version != image::HEADER_VERSION)
        return "no image header - not a node's application (use the *_app_signed.bin)";

    if(info != nullptr)
    {
        info->size = h.image_size;
        info->crc = h.image_crc;
        info->device_type = h.device_type;
        info->major = h.version_major;
        info->minor = h.version_minor;
        info->patch = h.version_patch;
        memcpy(info->build, h.build, sizeof h.build);
        info->build[sizeof h.build] = '\0';
        for(char *c = info->build; *c; c++)
            if(*c < ' ' || *c > '~' || *c == '"' || *c == '\\')
                *c = '?';
    }

    if(h.device_type != device_type)
        return "an image for another device";
    if(h.image_size == 0)
        return "image not signed: use the *_app_signed.bin";
    if(h.image_size != length || length % 4 != 0)
        return "image size differs from its header: truncated?";
    if(image::compute_crc(data, (uint32_t)length) != h.image_crc)
        return "image CRC wrong: corrupted file";
    return nullptr;
}

Updater::Updater(Link &link, Progress &progress, const Timing &timing)
    : m_link(link), m_progress(progress), m_timing(timing)
{
}

bool Updater::fail(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    vsnprintf(m_error, sizeof m_error, format, args);
    va_end(args);
    return false;
}

void Updater::report(Phase phase, uint8_t percent, const char *format, ...)
{
    char text[sizeof m_error];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof text, format, args);
    va_end(args);
    if(phase != Phase::Failed)
        m_percent = percent;
    m_progress.report(phase, percent, text);
}

bool Updater::response(uint8_t op, uint32_t timeout_ms, Frame &rsp)
{
    const uint32_t start = m_link.now_ms();
    const uint32_t rsp_id = protocol::boot_rsp_id(m_node);

    for(;;)
    {
        const uint32_t elapsed = m_link.now_ms() - start;
        if(elapsed >= timeout_ms)
            return false;
        if(!m_link.receive(rsp, timeout_ms - elapsed))
            return false;
        if(rsp.id == rsp_id && rsp.len >= 2 && rsp.data[0] == op)
            return true;
    }
}

bool Updater::command(uint8_t op, const uint8_t *payload, uint8_t length, uint32_t timeout_ms,
                      Frame &rsp)
{
    Frame cmd{protocol::boot_cmd_id(m_node), (uint8_t)(1 + length), {op}};
    if(length > 0)
        memcpy(&cmd.data[1], payload, length);

    memset(&rsp, 0, sizeof rsp);
    m_link.discard_received();

    if(!m_link.send(cmd, m_timing.frame_wait_ms))
        return fail("%s: could not send - CAN bus?", op_name(op));
    if(!response(op, timeout_ms, rsp))
        return fail("no answer to %s", op_name(op));
    if(rsp.data[1] != (uint8_t)BootStatus::Ok)
        return fail("%s: %s", op_name(op), status_name(rsp.data[1]));
    return true;
}

bool Updater::enter(uint32_t &room)
{
    report(Phase::Waiting, 0,
           "waiting for node %u's bootloader (up to %u s) - if nothing happens, "
           "switch the unit off and on",
           m_node, (unsigned)(m_timing.wait_for_bootloader_ms / 1000));

    const Frame enter_cmd{protocol::boot_cmd_id(m_node), 5,
                          {(uint8_t)BootOp::Enter, 'B', 'O', 'O', 'T'}};
    const uint32_t start = m_link.now_ms();
    bool told = false;

    m_link.discard_received();

    while(m_link.now_ms() - start < m_timing.wait_for_bootloader_ms)
    {
        // Not waiting for room: with nobody acknowledging, the queue
        // fills, and that is just another Enter not heard.
        (void)m_link.send(enter_cmd, 0);

        Frame rsp;
        if(!response((uint8_t)BootOp::Enter, m_timing.enter_repeat_ms, rsp))
            continue;

        if(rsp.data[1] == (uint8_t)BootStatus::Busy)
            return fail("the unit refused: %s", status_name(rsp.data[1]));
        if(rsp.data[1] != (uint8_t)BootStatus::Ok || rsp.len < 8)
            continue;

        if(rsp.data[4] & protocol::BOOT_FLAG_IN_BOOTLOADER)
        {
            if(rsp.data[5] != m_device_type)
                return fail("node %u is device type %u, not %u", m_node, rsp.data[5],
                            m_device_type);
            m_bl_major = rsp.data[2];
            m_bl_minor = rsp.data[3];
            room = (uint32_t)get_u16(&rsp.data[6]) * 1024;
            return true;
        }

        if(!told)
        {
            report(Phase::Waiting, 0, "application %u.%u answered, restarting into its bootloader",
                   rsp.data[2], rsp.data[3]);
            told = true;
        }
    }

    return fail("no answer from node %u's bootloader in %u s - is it connected? "
                "Switch it off and on while waiting",
                m_node, (unsigned)(m_timing.wait_for_bootloader_ms / 1000));
}

bool Updater::write_block(uint32_t offset, const uint8_t *block, uint32_t length, bool &retry)
{
    Frame cmd{protocol::boot_cmd_id(m_node), 8, {(uint8_t)BootOp::Write, 0}};
    put_u16(&cmd.data[2], (uint16_t)length);
    put_u32(&cmd.data[4], offset);

    retry = true;
    m_link.discard_received();

    if(!m_link.send(cmd, m_timing.frame_wait_ms))
        return fail("block at 0x%lx: could not send", (unsigned long)offset);

    for(uint32_t i = 0; i < length; i += 8)
    {
        Frame data{protocol::boot_data_id(m_node), (uint8_t)(length - i < 8 ? length - i : 8), {}};
        memcpy(data.data, block + i, data.len);
        if(!m_link.send(data, m_timing.frame_wait_ms))
            return fail("block at 0x%lx: could not send", (unsigned long)offset);
    }

    Frame rsp;
    if(!response((uint8_t)BootOp::Write, m_timing.block_ms, rsp))
        return fail("no answer to the block at 0x%lx", (unsigned long)offset);

    const uint8_t status = rsp.data[1];
    if(status != (uint8_t)BootStatus::Ok)
    {
        // Only a block that never reached the flash may be sent again.
        retry = status == (uint8_t)BootStatus::Timeout ||
                status == (uint8_t)BootStatus::DataOverrun;
        return fail("block at 0x%lx: %s", (unsigned long)offset, status_name(status));
    }

    retry = false;
    if(get_u32(&rsp.data[4]) != crc32::compute(block, length))
        return fail("block at 0x%lx: CRC differs after writing", (unsigned long)offset);
    return true;
}

bool Updater::flash(const uint8_t *image, size_t length, uint32_t image_crc)
{
    uint32_t room = 0;
    Frame rsp;

    if(!enter(room))
        return false;
    if(length > room)
        return fail("image is %u bytes, the node has room for %lu", (unsigned)length,
                    (unsigned long)room);

    report(Phase::Erasing, 0, "bootloader %u.%u, erasing", m_bl_major, m_bl_minor);

    uint8_t erase[7] = {0, 0, 0};
    put_u32(&erase[3], (uint32_t)length);
    if(!command((uint8_t)BootOp::Erase, erase, sizeof erase, m_timing.erase_ms, rsp))
        return false;

    for(size_t offset = 0; offset < length; offset += protocol::BOOT_BLOCK_MAX)
    {
        const uint32_t n = (uint32_t)(length - offset < protocol::BOOT_BLOCK_MAX
                                          ? length - offset
                                          : protocol::BOOT_BLOCK_MAX);
        for(int attempt = 1;; attempt++)
        {
            bool retry = false;
            if(write_block((uint32_t)offset, image + offset, n, retry))
                break;
            if(!retry || attempt >= m_timing.block_attempts)
                return false;
            report(Phase::Writing, (uint8_t)(offset * 100 / length), "%s, sending it again",
                   m_error);
        }
        const size_t done = offset + n;
        report(Phase::Writing, (uint8_t)(done * 100 / length), "writing, %u of %u bytes",
               (unsigned)done, (unsigned)length);
    }

    report(Phase::Verifying, 100, "verifying");
    if(!command((uint8_t)BootOp::Verify, nullptr, 0, m_timing.command_ms * 2, rsp))
    {
        if(rsp.data[1] == (uint8_t)BootStatus::InvalidImage)
            fail("verify failed: %s", image::check_name((image::Check)rsp.data[2]));
        return false;
    }
    if(get_u32(&rsp.data[4]) != image_crc)
        return fail("verify: the node's CRC %08lx is not the image's %08lx",
                    (unsigned long)get_u32(&rsp.data[4]), (unsigned long)image_crc);

    report(Phase::Starting, 100, "verified, starting it");
    return command((uint8_t)BootOp::Run, nullptr, 0, m_timing.command_ms, rsp);
}

bool Updater::run(uint8_t node, uint8_t device_type, const uint8_t *image, size_t length)
{
    m_node = node;
    m_device_type = device_type;
    m_bl_major = m_bl_minor = 0;
    m_percent = 0;
    m_error[0] = '\0';

    ImageInfo info;
    const char *problem = check_image(image, length, device_type, &info);
    if(problem != nullptr)
    {
        fail("%s", problem);
        report(Phase::Failed, 0, "%s", m_error);
        return false;
    }

    const uint32_t start = m_link.now_ms();
    if(!flash(image, length, info.crc))
    {
        m_link.abandon_sends();
        report(Phase::Failed, m_percent, "%s", m_error);
        return false;
    }

    report(Phase::Done, 100, "written, verified and started in %u s",
           (unsigned)((m_link.now_ms() - start) / 1000));
    return true;
}

} // namespace node_update
