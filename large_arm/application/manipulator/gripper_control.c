#include "gripper_control.h"
#include "manipulator_config.h"
#include <math.h>

static float bounded(float position)
{
    return fminf(MANIP_GRIPPER_MAX_RAD, fmaxf(MANIP_GRIPPER_MIN_RAD, position));
}

void GripperControl_Stop(GripperControl_t *control)
{
    control->action = GRIPPER_HOLD;
    control->active = 0U;
    control->ready = 0U;
    control->capture_hold = 1U;
}

uint8_t GripperControl_Accept(GripperControl_t *control, const uint8_t buttons[6], uint32_t now_ms)
{
    if (buttons[MANIP_U7_MAGIC_BUTTON_INDEX] != MANIP_U7_MAGIC_BUTTON_VALUE ||
        buttons[MANIP_U7_GRIPPER_MAGIC_INDEX] != MANIP_U7_GRIPPER_MAGIC_VALUE ||
        (buttons[MANIP_U7_MASK_BUTTON_INDEX] & ~MANIP_U7_ALLOWED_AXIS_MASK) != 0U)
        return 0U;

    const uint8_t requested = buttons[MANIP_U7_GRIPPER_ACTION_INDEX];
    const uint8_t action = (requested <= GRIPPER_RELEASE) ? requested : GRIPPER_HOLD;
    if (action == GRIPPER_HOLD && (control->active == 0U || control->action != GRIPPER_HOLD))
        control->capture_hold = 1U;
    control->uart7_owned = 1U;
    control->last_rx_ms = now_ms;
    control->action = action;
    control->active = 1U;
    return 1U;
}

void GripperControl_Output(GripperControl_t *control, uint32_t now_ms, uint8_t healthy,
                           float actual_rad, float dt, float *position, float *kp, float *kd)
{
    *position = *kp = *kd = 0.0f;
    if (healthy == 0U || !isfinite(actual_rad) || !isfinite(dt) || dt <= 0.0f)
    {
        GripperControl_Stop(control);
        return;
    }
    /* Capture actual pose at startup, without homing to either endpoint. */
    if (control->ready == 0U)
    {
        control->reference_rad = actual_rad;
        control->target_rad = bounded(actual_rad);
        control->ready = 1U;
    }
    if (control->active != 0U &&
        (uint32_t)(now_ms - control->last_rx_ms) > MANIP_CMD_TIMEOUT_MS)
    {
        /* A deliberate release stays released after the final packet expires. */
        if (control->action != GRIPPER_RELEASE)
        {
            control->action = GRIPPER_HOLD;
            control->capture_hold = 1U;
        }
        control->active = 0U;
    }
    if (control->action == GRIPPER_RELEASE)
    {
        control->ready = 0U;
        return;
    }
    if (control->action == GRIPPER_OPEN)
        control->target_rad = bounded(MANIP_GRIPPER_OPEN_RAD);
    else if (control->action == GRIPPER_CLOSE)
        control->target_rad = bounded(MANIP_GRIPPER_CLOSE_RAD);
    else if (control->capture_hold != 0U)
    {
        control->target_rad = bounded(actual_rad);
        control->reference_rad = actual_rad;
        control->capture_hold = 0U;
    }

    const float error = control->target_rad - control->reference_rad;
    const float step = MANIP_GRIPPER_SPEED_RAD_S * dt;
    if (fabsf(error) <= step)
        control->reference_rad = control->target_rad;
    else
        control->reference_rad += (error > 0.0f) ? step : -step;
    *position = control->reference_rad;
    *kp = MANIP_GRIPPER_KP;
    *kd = MANIP_GRIPPER_KD;
}
