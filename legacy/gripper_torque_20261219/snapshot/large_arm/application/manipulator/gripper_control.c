#include "gripper_control.h"
#include "manipulator_config.h"

void GripperControl_Stop(GripperControl_t *control)
{
    control->action = GRIPPER_ZERO;
    control->active = 0U;
}

uint8_t GripperControl_Accept(GripperControl_t *control, const uint8_t buttons[6], uint32_t now_ms)
{
    if (buttons[MANIP_U7_MAGIC_BUTTON_INDEX] != MANIP_U7_MAGIC_BUTTON_VALUE ||
        buttons[MANIP_U7_GRIPPER_MAGIC_INDEX] != MANIP_U7_GRIPPER_MAGIC_VALUE ||
        (buttons[MANIP_U7_MASK_BUTTON_INDEX] & ~MANIP_U7_ALLOWED_AXIS_MASK) != 0U)
        return 0U;

    control->uart7_owned = 1U;
    control->last_rx_ms = now_ms;
    const uint8_t action = buttons[MANIP_U7_GRIPPER_ACTION_INDEX];
    control->action = (action <= GRIPPER_CLOSE) ? action : GRIPPER_ZERO;
    control->active = 1U;
    return 1U;
}

void GripperControl_Output(GripperControl_t *control, uint32_t now_ms, uint8_t healthy,
                           float *torque, float *kd)
{
    *torque = 0.0f;
    *kd = 0.0f;
    if (healthy == 0U || control->active == 0U ||
        (uint32_t)(now_ms - control->last_rx_ms) > MANIP_CMD_TIMEOUT_MS)
    {
        GripperControl_Stop(control);
        return;
    }
    if (control->action == GRIPPER_OPEN)
        *torque = MANIP_GRIPPER_OPEN_SIGN * MANIP_GRIPPER_OPEN_TORQUE;
    else if (control->action == GRIPPER_CLOSE)
        *torque = -MANIP_GRIPPER_OPEN_SIGN * MANIP_GRIPPER_CLOSE_TORQUE;
    else
        return; /* Space requests Kp=Kd=tau=0, not a damped hold. */
    *kd = MANIP_GRIPPER_KD;
}
