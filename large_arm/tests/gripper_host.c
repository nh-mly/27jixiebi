#include "gripper_control.h"
#include "manipulator_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static uint32_t now_ms;
static float position, kp, kd;
static void tick(GripperControl_t *control, float actual, uint8_t healthy)
{
    GripperControl_Output(control, now_ms, healthy, actual, .01f, &position, &kp, &kd);
}
static void send(GripperControl_t *control, uint8_t action)
{
    uint8_t buttons[6] = {action, 0xA7U, 0, 0, 0, 0xA5U};
    assert(GripperControl_Accept(control, buttons, now_ms) == 1);
}
static void near(float value, float expected)
{
    assert(fabsf(value - expected) < .00001f);
}
static void move_to(GripperControl_t *control, uint8_t action, float goal, float actual)
{
    for (unsigned i = 0; i < 1000; ++i)
    {
        now_ms += 10;
        if (i % 4 == 0) send(control, action);
        tick(control, actual, 1);
        assert(fabsf(position - actual) <= MANIP_GRIPPER_SPEED_RAD_S * .01f + .000001f);
        assert(position >= 0 && position <= 2);
        near(kp, MANIP_GRIPPER_KP);
        actual = position;
        if (position == goal) return;
    }
    assert(!"position endpoint not reached");
}
int main(void)
{
    GripperControl_t control = {0};
    uint8_t old_torque[6] = {1, 0xA6U, 0, 0, 0, 0xA5U};
    uint8_t old_follow[6] = {0, 0, 0, 0, 0x3FU, 0xA5U};
    assert(!GripperControl_Accept(&control, old_torque, 0));
    assert(!GripperControl_Accept(&control, old_follow, 0));
    tick(&control, .8f, 1);
    near(position, .8f); /* no startup move to either endpoint */
    near(kp, MANIP_GRIPPER_KP);
    move_to(&control, GRIPPER_OPEN, 0, .8f);
    move_to(&control, GRIPPER_CLOSE, 2, 0);

    now_ms += 10; send(&control, GRIPPER_HOLD);
    tick(&control, 1.2f, 1);
    near(position, 1.2f);
    for (unsigned i=0; i<10; ++i)
    {
        now_ms += 40; send(&control, GRIPPER_HOLD);
        tick(&control, 1.0f, 1);
        near(position, 1.2f); /* repeated HOLD must not chase disturbed feedback */
    }
    send(&control, GRIPPER_CLOSE);
    tick(&control, 1.2f, 1);
    now_ms += 151;
    tick(&control, 1.15f, 1);
    near(position, 1.15f); /* timeout cancels old closing target */
    assert(control.action == GRIPPER_HOLD && !control.active);
    now_ms += 10; tick(&control, 1.0f, 1);
    near(position, 1.15f);

    send(&control, GRIPPER_RELEASE); tick(&control, 1.0f, 1);
    near(kp, 0); near(kd, 0);
    now_ms += 200; tick(&control, 1.0f, 1);
    near(kp, 0); /* expired release does not re-enable the position loop */
    send(&control, GRIPPER_HOLD); tick(&control, .9f, 1);
    near(position, .9f); near(kp, MANIP_GRIPPER_KP);
    tick(&control, .9f, 0); near(kp, 0); near(kd, 0);
    now_ms += 10; tick(&control, .7f, 1);
    near(position, .7f); /* recover from current position, not an old endpoint */

    now_ms = UINT32_MAX - 50U;
    send(&control, GRIPPER_OPEN); tick(&control, .7f, 1);
    now_ms = 30; tick(&control, .69f, 1);
    assert(control.active); /* unsigned timer wrap remains valid */
    now_ms = 100; tick(&control, .68f, 1);
    assert(!control.active); near(position, .68f);
    tick(&control, NAN, 1); near(kp, 0); near(kd, 0);

    puts("PASS position gripper: 0/2 endpoints, rate, startup, hold capture, timeout, release and faults");
    return 0;
}
