#ifndef ARM_LINK_H
#define ARM_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Board-independent, single-owner byte stream. All times are local uint32 ms. */
#define ARM_LINK_AXES 6u
#define ARM_LINK_FRAME_SIZE 74u
#define ARM_LINK_TIMEOUT_MS 250u
#define ARM_LINK_HISTORY 8u

typedef enum {
    ARM_WAIT_RELEASE = 0,
    ARM_READY = 1,
    ARM_TRACKING = 2,
    ARM_EXPIRED = 3,
    ARM_FAULT = 4
} arm_link_state_t;

typedef struct {
    uint32_t session_id;
    uint32_t sequence;
    uint8_t mask;
    float target_rad[ARM_LINK_AXES];
} arm_link_target_t;

typedef struct {
    uint32_t boot_id;
    uint32_t ticket;
    uint32_t issued_ms[ARM_LINK_HISTORY];
    uint8_t history_count;
    uint32_t accepted_ms;
    uint32_t accepted_ticket;
    uint8_t expected_mask;
    arm_link_state_t state;
    arm_link_target_t target;
    uint8_t pending[ARM_LINK_FRAME_SIZE];
    size_t used;
} arm_link_t;

/* Supply a different, nonzero boot_id on every reboot or link reset. */
bool arm_link_init(arm_link_t *link, uint32_t boot_id, uint8_t expected_mask);

/* Feed chunks in stream order. A call may contain partial or multiple frames. */
void arm_link_feed(arm_link_t *link, const uint8_t *data, size_t length, uint32_t now_ms);

/* Call every control tick, including during radio silence. False clears out. */
bool arm_link_poll(arm_link_t *link, uint32_t now_ms, arm_link_target_t *out);

/* Provide current telemetry and emit a challenge. Only fresh axes belong in valid_mask. */
void arm_link_feedback(arm_link_t *link, uint32_t now_ms, const float actual_rad[ARM_LINK_AXES],
                       uint8_t valid_mask, uint8_t fault_code, uint8_t out[ARM_LINK_FRAME_SIZE]);

#endif
