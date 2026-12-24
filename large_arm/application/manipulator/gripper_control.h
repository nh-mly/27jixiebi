#ifndef GRIPPER_CONTROL_H
#define GRIPPER_CONTROL_H

#include <stdint.h>

enum { GRIPPER_HOLD = 0U, GRIPPER_OPEN = 1U, GRIPPER_CLOSE = 2U, GRIPPER_RELEASE = 3U };

typedef struct
{
    uint8_t uart7_owned; /* Once UART7 takes control, never fall back to old USART1 buttons. */
    uint8_t action;
    uint8_t active;
    uint8_t ready;
    uint8_t capture_hold;
    uint8_t contact_stopped; /* Latch the reached position until the requested action changes. */
    uint32_t last_rx_ms;
    float reference_rad;
    float target_rad;
} GripperControl_t;

void GripperControl_Stop(GripperControl_t *control);
/* Caller supplies a CRC-checked 0x0302 button array. Returns 0 for legacy/unmarked frames. */
uint8_t GripperControl_Accept(GripperControl_t *control, const uint8_t buttons[6], uint32_t now_ms);
/* Native MIT position loop; OPEN/CLOSE stop at their feedback torque thresholds.
 * Space/timeout captures feedback once; faults release. Torque is driver feedback, not commanded torque. */
void GripperControl_Output(GripperControl_t *control, uint32_t now_ms, uint8_t healthy,
                           float actual_rad, float actual_torque_nm, float dt,
                           float *position, float *kp, float *kd);

#endif
