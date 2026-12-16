#include "arm_link.h"

#include <float.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "arm_link requires binary32 floats");

#define AXIS_MASK 0x3fu
#define CRC_OFFSET (ARM_LINK_FRAME_SIZE - 2u)

static const uint8_t command_header[] = {'A', 'L', 1, 1};
static const uint8_t feedback_header[] = {'A', 'L', 1, 2};

static uint32_t read_u32(const uint8_t *src)
{
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) | ((uint32_t)src[3] << 24);
}

static void write_u32(uint8_t *dst, uint32_t value)
{
    for (unsigned i = 0; i < 4; ++i) {
        dst[i] = (uint8_t)(value >> (8u * i));
    }
}

static bool finite_bits(uint32_t value)
{
    return (value & 0x7f800000u) != 0x7f800000u;
}

static uint16_t crc16(const uint8_t *frame)
{
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < CRC_OFFSET; ++i) {
        crc ^= frame[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (uint16_t)((crc >> 1) ^ ((crc & 1u) ? 0x8408u : 0u));
        }
    }
    return crc;
}

static void stop(arm_link_t *link, arm_link_state_t state)
{
    link->state = state;
    link->history_count = 0;
    link->target.mask = 0;
    memset(link->target.target_rad, 0, sizeof(link->target.target_rad));
}

bool arm_link_init(arm_link_t *link, uint32_t boot_id, uint8_t expected_mask)
{
    memset(link, 0, sizeof(*link));
    if (!boot_id || !expected_mask || (expected_mask & ~AXIS_MASK)) {
        link->state = ARM_FAULT;
        return false;
    }
    link->boot_id = boot_id;
    link->expected_mask = expected_mask;
    return true;
}

static void expire(arm_link_t *link, uint32_t now)
{
    if ((link->state == ARM_TRACKING || link->state == ARM_READY) &&
        now - link->accepted_ms >= ARM_LINK_TIMEOUT_MS) {
        stop(link, ARM_EXPIRED);
    }
    while (link->history_count) {
        uint32_t oldest = link->ticket - link->history_count + 1u;
        if (now - link->issued_ms[oldest % ARM_LINK_HISTORY] < ARM_LINK_TIMEOUT_MS) {
            break;
        }
        --link->history_count;
    }
}

bool arm_link_poll(arm_link_t *link, uint32_t now_ms, arm_link_target_t *out)
{
    expire(link, now_ms);
    if (link->state != ARM_TRACKING) {
        memset(out, 0, sizeof(*out));
        return false;
    }
    *out = link->target;
    return true;
}

static bool newer(uint32_t value, uint32_t previous)
{
    uint32_t delta = value - previous;
    return delta != 0 && delta < 0x80000000u;
}

static void accept_frame(arm_link_t *link, const uint8_t *frame)
{
    const uint8_t *body = frame + 12;
    uint32_t ticket = read_u32(frame + 8);
    if (link->state == ARM_FAULT || read_u32(frame + 4) != link->boot_id ||
        link->ticket - ticket >= link->history_count ||
        memcmp(body, "RM\x01\x01", 4) || body[14] || body[15]) {
        return;
    }
    for (size_t i = 40; i < 60; ++i) {
        if (body[i]) {  /* J6 and V1 padding */
            return;
        }
    }

    arm_link_target_t next = {0};
    next.sequence = read_u32(body + 4);
    next.session_id = read_u32(body + 8);
    next.mask = body[12];
    uint8_t requested = body[13];
    if (!next.session_id || requested > 1 ||
        next.mask != (requested ? link->expected_mask : 0)) {
        return;
    }
    if (next.session_id == link->target.session_id &&
        !newer(next.sequence, link->target.sequence)) {
        return;
    }
    if (requested && ((link->state != ARM_READY && link->state != ARM_TRACKING) ||
                      next.session_id != link->target.session_id)) {
        return;
    }
    if (link->state == ARM_READY || link->state == ARM_TRACKING) {
        if (newer(link->accepted_ticket, ticket) ||
            (link->state == ARM_TRACKING && next.session_id != link->target.session_id)) {
            return;
        }
    }
    for (unsigned i = 0; i < ARM_LINK_AXES; ++i) {
        uint32_t value = read_u32(body + 16 + 4 * i);
        if (!finite_bits(value) || (!(next.mask & (1u << i)) && value != 0)) {
            return;
        }
        memcpy(&next.target_rad[i], &value, sizeof(value));
    }
    link->accepted_ms = link->issued_ms[ticket % ARM_LINK_HISTORY];
    link->accepted_ticket = ticket;
    link->target = next;
    link->state = requested ? ARM_TRACKING : ARM_READY;
    if (!requested) {
        /* A target must answer a challenge issued after the release. */
        link->history_count = 0;
    }
}

void arm_link_feed(arm_link_t *link, const uint8_t *data, size_t length, uint32_t now_ms)
{
    expire(link, now_ms);
    for (size_t i = 0; i < length; ++i) {
        link->pending[link->used++] = data[i];
        while (link->used) {
            size_t prefix = link->used < sizeof(command_header) ? link->used : sizeof(command_header);
            if (!memcmp(link->pending, command_header, prefix)) {
                if (link->used < ARM_LINK_FRAME_SIZE) {
                    break;
                }
                uint16_t expected = (uint16_t)(link->pending[CRC_OFFSET] |
                                               ((uint16_t)link->pending[CRC_OFFSET + 1] << 8));
                if (crc16(link->pending) == expected) {
                    accept_frame(link, link->pending);
                    link->used = 0;
                    break;
                }
            }
            --link->used;
            memmove(link->pending, link->pending + 1, link->used);
        }
    }
}

void arm_link_feedback(arm_link_t *link, uint32_t now_ms, const float actual_rad[ARM_LINK_AXES],
                       uint8_t valid_mask, uint8_t fault_code, uint8_t out[ARM_LINK_FRAME_SIZE])
{
    expire(link, now_ms);
    memset(out, 0, ARM_LINK_FRAME_SIZE);
    valid_mask &= AXIS_MASK;
    for (unsigned i = 0; i < ARM_LINK_AXES; ++i) {
        if (valid_mask & (1u << i)) {
            uint32_t value;
            memcpy(&value, &actual_rad[i], sizeof(value));
            if (finite_bits(value)) {
                write_u32(out + 24 + 4 * i, value);
            } else {
                valid_mask &= (uint8_t)~(1u << i);
            }
        }
    }
    if (!link->boot_id || fault_code || (valid_mask & link->expected_mask) != link->expected_mask) {
        stop(link, ARM_FAULT);
    } else if (link->state == ARM_FAULT) {
        stop(link, ARM_WAIT_RELEASE);
    }

    ++link->ticket;
    link->issued_ms[link->ticket % ARM_LINK_HISTORY] = now_ms;
    if (link->state != ARM_FAULT && link->history_count < ARM_LINK_HISTORY) {
        ++link->history_count;
    }
    memcpy(out, feedback_header, sizeof(feedback_header));
    write_u32(out + 4, link->boot_id);
    write_u32(out + 8, link->ticket);
    write_u32(out + 12, link->target.session_id);
    write_u32(out + 16, link->target.sequence);
    out[20] = (uint8_t)link->state;
    out[21] = fault_code;
    out[22] = link->target.mask;
    out[23] = valid_mask;
    for (unsigned i = 0; i < ARM_LINK_AXES; ++i) {
        uint32_t value;
        memcpy(&value, &link->target.target_rad[i], sizeof(value));
        write_u32(out + 48 + 4 * i, value);
    }
    uint16_t crc = crc16(out);
    out[CRC_OFFSET] = (uint8_t)crc;
    out[CRC_OFFSET + 1] = (uint8_t)(crc >> 8);
}
