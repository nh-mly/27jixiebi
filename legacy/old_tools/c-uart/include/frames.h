/*
 * Frame parsing for the CtrBoard telemetry streams.
 *
 * Three frame types can appear on the board's UART:
 *
 *   1) 58-byte gravity capture  (A5 5A | seq u16 | tick u32 | q[6] f32 |
 *                                tau[6] f32 | CRC16)
 *      Emitted while main.c defines UsartGravityCalibration.
 *      Carries model-space joint angles q and the measured motor torque.
 *
 *   2) 39-byte 0x0302 angle frame (A5 | len u16 | seq u8 | CRC8 |
 *                                  cmd u16 | 30-byte payload | CRC16)
 *      Emitted in the normal UsartToCDC mode.
 *      Payload starts with six little-endian floats of encoder angle in rad.
 *
 *   3) 8-byte J0 torque frame (A5 5A | f32 N.m | CRC16)
 *      Comes back from the big arm, not from the small arm.
 *
 * All angles and torques are IEEE-754 float32, little-endian.
 */
#ifndef FRAMES_H
#define FRAMES_H

#include <stddef.h>
#include <stdint.h>

#define FRAME_MAX_SIZE 58

typedef enum {
    FRAME_NONE = 0,
    FRAME_ANGLE_0302,      /* 39 bytes: encoder angles of motor[0..5] */
    FRAME_GRAVITY_CAPTURE, /* 58 bytes: model q[0..5] + measured tau[0..5] */
    FRAME_J0_TORQUE        /* 8 bytes: one torque value in N.m */
} frame_kind_t;

typedef struct {
    frame_kind_t kind;
    size_t size;        /* bytes consumed */
    uint16_t seq;
    uint32_t tick_ms;   /* capture frames only, 0 otherwise */
    float value[6];     /* angle frame: encoder angles; capture: model q */
    float aux[6];       /* capture: measured torque; other frames: 0 */
} frame_t;

/* CRC helpers, bit-exact with the firmware's CRC8_CRC16.c:
 * CRC8  = reflected, poly 0x8C, init 0xFF
 * CRC16 = reflected, poly 0x8408, init 0xFFFF
 */
uint8_t crc8_update(uint8_t crc, uint8_t byte);
uint16_t crc16_update(uint16_t crc, uint8_t byte);
uint8_t crc8_calc(const uint8_t *data, size_t len);
uint16_t crc16_calc(const uint8_t *data, size_t len);

/*
 * Try to parse one frame that starts at data[0].
 *
 * Returns:
 *    1  a frame was parsed, *out is filled, consume out->size bytes
 *    0  more bytes are needed, keep buffering
 *   -1  no valid frame here, drop one byte and resync
 */
int frame_try_parse(const uint8_t *data, size_t avail, frame_t *out);

const char *frame_kind_name(frame_kind_t kind);

#endif /* FRAMES_H */
