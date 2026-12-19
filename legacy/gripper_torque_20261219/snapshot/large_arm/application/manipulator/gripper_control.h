#ifndef GRIPPER_CONTROL_H
#define GRIPPER_CONTROL_H

#include <stdint.h>

enum { GRIPPER_ZERO = 0U, GRIPPER_OPEN = 1U, GRIPPER_CLOSE = 2U };

typedef struct
{
    uint8_t uart7_owned; /* Once UART7 takes control, never fall back to old USART1 buttons. */
    uint8_t action;
    uint8_t active;
    uint32_t last_rx_ms;
} GripperControl_t;

void GripperControl_Stop(GripperControl_t *control);
/* Caller supplies a CRC-checked 0x0302 button array. Returns 0 for legacy/unmarked frames. */
uint8_t GripperControl_Accept(GripperControl_t *control, const uint8_t buttons[6], uint32_t now_ms);
/* Timeout uses the existing manipulator timeout; faults cancel the stored action. */
void GripperControl_Output(GripperControl_t *control, uint32_t now_ms, uint8_t healthy,
                           float *torque, float *kd);

#endif
