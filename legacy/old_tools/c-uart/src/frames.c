#include "frames.h"

#include <string.h>

/* ---------------------------------------------------------------- CRC -- */

uint8_t crc8_update(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (int i = 0; i < 8; ++i) {
        unsigned lsb = crc & 0x01u;
        crc = (uint8_t)(crc >> 1);
        if (lsb) {
            crc = (uint8_t)(crc ^ 0x8Cu);
        }
    }
    return crc;
}

uint16_t crc16_update(uint16_t crc, uint8_t byte)
{
    crc ^= (uint16_t)byte;
    for (int i = 0; i < 8; ++i) {
        unsigned lsb = crc & 0x0001u;
        crc = (uint16_t)(crc >> 1);
        if (lsb) {
            crc = (uint16_t)(crc ^ 0x8408u);
        }
    }
    return crc;
}

uint8_t crc8_calc(const uint8_t *data, size_t len)
{
    uint8_t crc = 0xFFu;
    for (size_t i = 0; i < len; ++i) {
        crc = crc8_update(crc, data[i]);
    }
    return crc;
}

uint16_t crc16_calc(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc = crc16_update(crc, data[i]);
    }
    return crc;
}

/* ----------------------------------------------------------- helpers -- */

static uint16_t read_u16le(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t read_u32le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static float read_f32le(const uint8_t *p)
{
    float value;
    memcpy(&value, p, sizeof(value));
    return value;
}

/* ------------------------------------------------------------ parse -- */

static int parse_angle_0302(const uint8_t *d, size_t avail, frame_t *out)
{
    /* A5 | len u16 | seq u8 | CRC8 | cmd u16 | payload 30 | CRC16 */
    if (avail < 5) {
        return 0;
    }
    if (read_u16le(d + 1) != 30u) {
        return -1;
    }
    if (avail < 7) {
        return 0;
    }
    if (read_u16le(d + 5) != 0x0302u) {
        return -1;
    }
    if (crc8_calc(d, 4) != d[4]) {
        return -1;
    }
    if (avail < 39) {
        return 0;
    }
    if (crc16_calc(d, 37) != read_u16le(d + 37)) {
        return -1;
    }

    memset(out, 0, sizeof(*out));
    out->kind = FRAME_ANGLE_0302;
    out->size = 39;
    out->seq = d[3];
    for (int i = 0; i < 6; ++i) {
        out->value[i] = read_f32le(d + 7 + 4 * i);
    }
    return 1;
}

static int parse_capture_58(const uint8_t *d, size_t avail, frame_t *out)
{
    /* A5 5A | seq u16 | tick u32 | q[6] | tau[6] | CRC16 */
    if (avail < 58) {
        return 0;
    }
    if (crc16_calc(d, 56) != read_u16le(d + 56)) {
        return -1;
    }

    memset(out, 0, sizeof(*out));
    out->kind = FRAME_GRAVITY_CAPTURE;
    out->size = 58;
    out->seq = read_u16le(d + 2);
    out->tick_ms = read_u32le(d + 4);
    for (int i = 0; i < 6; ++i) {
        out->value[i] = read_f32le(d + 8 + 4 * i);
        out->aux[i] = read_f32le(d + 32 + 4 * i);
    }
    return 1;
}

static int parse_j0_8(const uint8_t *d, size_t avail, frame_t *out)
{
    /* A5 5A | torque f32 | CRC16 */
    if (avail < 8) {
        return 0;
    }
    if (crc16_calc(d, 6) != read_u16le(d + 6)) {
        return -1;
    }

    memset(out, 0, sizeof(*out));
    out->kind = FRAME_J0_TORQUE;
    out->size = 8;
    out->value[0] = read_f32le(d + 2);
    return 1;
}

int frame_try_parse(const uint8_t *data, size_t avail, frame_t *out)
{
    if (avail < 1) {
        return 0;
    }
    if (data[0] != 0xA5u) {
        return -1;
    }
    if (avail < 2) {
        return 0;
    }

    if (data[1] == 0x5Au) {
        /* A5 5A is shared by the 8-byte J0 frame and the 58-byte capture
         * frame. Try the short one first so a stream of J0 frames does not
         * stall while waiting for 58 bytes. A false positive needs a 1-in-65536
         * CRC hit, and both frames never share one port in practice.
         */
        int r = parse_j0_8(data, avail, out);
        if (r == 1) {
            return 1;
        }
        return parse_capture_58(data, avail, out);
    }

    return parse_angle_0302(data, avail, out);
}

const char *frame_kind_name(frame_kind_t kind)
{
    switch (kind) {
    case FRAME_ANGLE_0302:
        return "0x0302";
    case FRAME_GRAVITY_CAPTURE:
        return "CAPTURE";
    case FRAME_J0_TORQUE:
        return "J0";
    default:
        return "NONE";
    }
}
