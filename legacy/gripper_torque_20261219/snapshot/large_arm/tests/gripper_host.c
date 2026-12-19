#include "gripper_control.h"
#include "manipulator_config.h"
#include <assert.h>
#include <stdio.h>

static void expect(GripperControl_t *control, uint32_t time_ms, uint8_t healthy,
                   float expected_torque, float expected_kd)
{
    float torque = 999.0f, kd = 999.0f;
    GripperControl_Output(control, time_ms, healthy, &torque, &kd);
    assert(torque == expected_torque && kd == expected_kd);
}

int main(void)
{
    GripperControl_t control = {0};
    uint8_t buttons[6] = {GRIPPER_OPEN, 0xA6U, 0, 0, 0, 0xA5U};
    uint8_t legacy[6] = {0, 0, 0, 0, 0x3FU, 0xA5U};
    uint8_t cmdtest[6] = {0};
    expect(&control, 0, 1, 0, 0);
    assert(GripperControl_Accept(&control, legacy, 0) == 0);
    assert(GripperControl_Accept(&control, cmdtest, 0) == 0);
    assert(control.uart7_owned == 0);
    /* mask=0 is accepted for gripper-only operation. */
    assert(GripperControl_Accept(&control, buttons, 100) == 1);
    expect(&control, 100, 1, MANIP_GRIPPER_OPEN_SIGN * MANIP_GRIPPER_OPEN_TORQUE, MANIP_GRIPPER_KD);
    expect(&control, 250, 1, MANIP_GRIPPER_OPEN_SIGN * MANIP_GRIPPER_OPEN_TORQUE, MANIP_GRIPPER_KD);
    assert(GripperControl_Accept(&control, legacy, 250) == 0);
    expect(&control, 251, 1, 0, 0); /* unmarked frames cannot keep the torque alive */
    assert(control.action == GRIPPER_ZERO && control.uart7_owned == 1);
    buttons[0] = GRIPPER_CLOSE;
    buttons[4] = 0x3FU;
    assert(GripperControl_Accept(&control, buttons, 300) == 1);
    expect(&control, 301, 1, -MANIP_GRIPPER_OPEN_SIGN * MANIP_GRIPPER_CLOSE_TORQUE, MANIP_GRIPPER_KD);
    buttons[0] = GRIPPER_ZERO;
    assert(GripperControl_Accept(&control, buttons, 302) == 1);
    expect(&control, 302, 1, 0, 0); /* Space clears damping as well */
    buttons[0] = GRIPPER_OPEN;
    assert(GripperControl_Accept(&control, buttons, 400) == 1);
    expect(&control, 400, 0, 0, 0);
    expect(&control, 401, 1, 0, 0); /* recovered feedback does not revive the stored action */
    buttons[0] = 0xFFU;
    assert(GripperControl_Accept(&control, buttons, 500) == 1);
    expect(&control, 500, 1, 0, 0);
    buttons[0] = GRIPPER_OPEN;
    buttons[4] = 0x40U;
    assert(GripperControl_Accept(&control, buttons, 600) == 0);
    buttons[4] = 0;
    assert(GripperControl_Accept(&control, buttons, UINT32_MAX - 50U) == 1);
    expect(&control, 30, 1, MANIP_GRIPPER_OPEN_SIGN * MANIP_GRIPPER_OPEN_TORQUE, MANIP_GRIPPER_KD);
    expect(&control, 100, 1, 0, 0); /* uint32 timer wrap */
    assert(control.uart7_owned == 1);
    puts("PASS gripper open/close/zero, frame compatibility, timeout, faults and timer wrap");
    return 0;
}
