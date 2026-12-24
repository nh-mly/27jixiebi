#include "gripper_control.h"
#include "manipulator_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static uint32_t now_ms;
static float position, kp, kd, feedback_torque;
static void tick(GripperControl_t *control, float actual, uint8_t healthy)
{
    GripperControl_Output(control, now_ms, healthy, actual, feedback_torque, .01f, &position, &kp, &kd);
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

static void contact_case(uint8_t action, float torque_sign)
{
    GripperControl_t c = {0};
    const float threshold = action == GRIPPER_OPEN ? MANIP_GRIPPER_OPEN_STOP_NM : MANIP_GRIPPER_CLOSE_STOP_NM;
    const float direction = action == GRIPPER_OPEN ? -1.0f : 1.0f;
    const float step = MANIP_GRIPPER_SPEED_RAD_S * .01f;
    feedback_torque=torque_sign*threshold*.99f;
    send(&c, action);tick(&c, 2.0f, 1);
    near(position, 2.0f+direction*step);assert(!c.contact_stopped);
    feedback_torque=torque_sign*threshold; /* equality must stop on this very update */
    now_ms+=10;tick(&c, 2.01f, 1);
    near(position, 2.01f);near(c.target_rad, 2.01f);assert(c.contact_stopped);
    near(kp,MANIP_GRIPPER_KP);near(kd,MANIP_GRIPPER_KD);
    feedback_torque=0;
    for(unsigned i=0;i<10;++i) {
        now_ms+=40;send(&c,action);tick(&c,2.2f,1);
        near(position,2.01f);assert(c.contact_stopped); /* no recapture or restart */
    }
    now_ms+=10;send(&c,action==GRIPPER_OPEN ? GRIPPER_CLOSE : GRIPPER_OPEN);
    tick(&c,2.2f,1);near(position,2.2f-direction*step);assert(!c.contact_stopped);
    feedback_torque=1;
    now_ms+=10;tick(&c,2.3f,1);near(position,2.3f);assert(c.contact_stopped);
    now_ms+=10;send(&c,GRIPPER_HOLD);tick(&c,2.4f,1);near(position,2.4f);
    feedback_torque=0;
    now_ms+=10;send(&c,action);tick(&c,2.4f,1);near(position,2.4f+direction*step);
}

int main(void)
{
    GripperControl_t c = {0};
    uint8_t old_torque[6]={1,0xA6,0,0,0,0xA5};
    uint8_t old_follow[6]={0,0,0,0,0x3F,0xA5};
    assert(!GripperControl_Accept(&c,old_torque,0));
    assert(!GripperControl_Accept(&c,old_follow,0));
    feedback_torque=0;
    tick(&c,-2.5f,1);near(position,-2.5f);near(kp,MANIP_GRIPPER_KP);
    tick(&c,-2.0f,1);near(position,-2.5f); /* startup holds arbitrary encoder position */

    for(unsigned action=GRIPPER_OPEN;action<=GRIPPER_CLOSE;++action) {
        contact_case((uint8_t)action,1);
        contact_case((uint8_t)action,-1);
    }
    /* Different compiled open/close thresholds must select independently. */
    if(MANIP_GRIPPER_OPEN_STOP_NM != MANIP_GRIPPER_CLOSE_STOP_NM) {
        const float between=(MANIP_GRIPPER_OPEN_STOP_NM+MANIP_GRIPPER_CLOSE_STOP_NM)/2;
        for(unsigned action=GRIPPER_OPEN;action<=GRIPPER_CLOSE;++action) {
            GripperControl_t distinct={0};feedback_torque=between;
            send(&distinct,(uint8_t)action);tick(&distinct,0,1);
            assert(distinct.contact_stopped==(between >= (action==GRIPPER_OPEN ?
                MANIP_GRIPPER_OPEN_STOP_NM : MANIP_GRIPPER_CLOSE_STOP_NM)));
        }
    }

    /* Without contact, travel continues through the old 0/11 endpoints. */
    GripperControl_t moving={0};feedback_torque=0;
    send(&moving,GRIPPER_OPEN);tick(&moving,0,1);assert(position<0);
    send(&moving,GRIPPER_CLOSE);tick(&moving,11,1);assert(position>11);
    for(unsigned i=0;i<1000;++i) {
        now_ms+=10;if(i%4==0)send(&moving,GRIPPER_CLOSE);
        tick(&moving,position,1);assert(position<=12.5f);
    }
    near(position,12.5f); /* driver protocol range, not the closing endpoint */
    send(&moving,GRIPPER_OPEN);tick(&moving,-12.5f,1);near(position,-12.5f);

    send(&c,GRIPPER_HOLD);tick(&c,1.2f,1);near(position,1.2f);
    for(unsigned i=0;i<10;++i) {
        now_ms+=40;send(&c,GRIPPER_HOLD);tick(&c,1,1);near(position,1.2f);
    }
    send(&c,GRIPPER_CLOSE);tick(&c,1.2f,1);
    now_ms+=151;tick(&c,1.15f,1);
    near(position,1.15f);assert(c.action==GRIPPER_HOLD && !c.active);
    now_ms+=10;tick(&c,1,1);near(position,1.15f);

    send(&c,GRIPPER_RELEASE);tick(&c,1,1);near(kp,0);near(kd,0);
    now_ms+=200;tick(&c,1,1);near(kp,0);
    send(&c,GRIPPER_HOLD);tick(&c,.9f,1);near(position,.9f);
    tick(&c,.9f,0);near(kp,0);near(kd,0);
    now_ms+=10;tick(&c,.7f,1);near(position,.7f);
    feedback_torque=NAN;tick(&c,.7f,1);near(kp,0);near(kd,0);
    feedback_torque=0;tick(&c,NAN,1);near(kp,0);near(kd,0);

    now_ms=UINT32_MAX-50U;
    send(&c,GRIPPER_OPEN);tick(&c,.7f,1);
    now_ms=30;tick(&c,.69f,1);assert(c.active);
    now_ms=100;tick(&c,.68f,1);assert(!c.active);near(position,.68f);
    puts("PASS position gripper: independent torque stops, immediate capture, contact latch, direction changes, hold, timeout, release and faults");
    return 0;
}
