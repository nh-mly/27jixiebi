"""Exercise the production manipulator payload handlers with isolated desktop state."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--compiler", default="gcc")
    args = p.parse_args()
    compiler = shutil.which(args.compiler)
    if compiler is None:
        p.error("compiler not found")
    env = os.environ.copy()
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    source = (ROOT / "application/manipulator/manipulator.c").read_text(encoding="utf-8")
    handlers = source[source.index("static void payload_debug_stop(void)"):
                      source.index("static void safety_check(uint8_t online)")]
    stub = r'''
#include "gravity_payload_urdf.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define MANIP_ARM_JOINT_NUM 6
#define MANIP_CMD_TIMEOUT_MS 150
#define pdMS_TO_TICKS(x) (x)
typedef struct {float target_pos, target_vel;} Filter;
typedef struct {struct {float position, velocity;} measure;} Motor;
static Filter s_filters[6];
static Motor motors[6], *s_motors[6];
static float s_target[6];
static uint8_t s_filters_ready=1, g_safety_latched, s_safety_grace, s_command_active;
static uint8_t s_auto_zero_active, s_payload_switch_hold;
static uint8_t s_u7_active, s_teach_owns;
static uint32_t s_u7_axis_mask, s_payload_resume_mask, s_last_cmd_tick;
static uint32_t s_payload_debug_rx_ms, s_payload_switch_rx_ms, now;
static uint8_t pending, operation, profile, axis, sign=1, magic=0xB2;
static float incoming[6], outgoing[6];
static uint8_t reply[6];
uint32_t HAL_GetTick(void) {return now;}
uint32_t xTaskGetTickCount(void) {return now;}
void JointFilter_ResetToPosition(Filter *f, float q) {f->target_pos=q;f->target_vel=0;}
void reset_filters_to_feedback(void) {
 for(unsigned i=0;i<6;++i){JointFilter_ResetToPosition(&s_filters[i],s_motors[i]->measure.position);s_target[i]=s_motors[i]->measure.position;}
}
uint8_t Uart7PayloadTake(uint8_t *seq, float v[6], uint8_t b[6]) {
 if(!pending)return 0;
 pending=0;*seq=17;memcpy(v,incoming,sizeof(incoming));
 b[0]=operation;b[1]=profile;b[2]=axis;b[3]=sign;b[4]=0;b[5]=magic;return 1;
}
void Uart7PayloadReply(uint8_t seq,const float v[6],const uint8_t b[6]) {
 assert(seq==17);memcpy(outgoing,v,sizeof(outgoing));memcpy(reply,b,6);
}
'''
    tests = r'''
static void request(uint8_t op,uint8_t prof,uint8_t joint) {
 operation=op;profile=prof;axis=joint;pending=1;process_payload_command(1);
}
int main(void) {
 for(unsigned i=0;i<6;++i){s_motors[i]=&motors[i];motors[i].measure.position=-(float)i;}
 g_gravity_mode=3;
 assert(g_payload_profile==GRAVITY_PAYLOAD_DEFAULT_PROFILE);
 request(1,0,0);assert(reply[0]==0 && g_payload_profile==0);
 request(3,0,1);assert(reply[0]==2 && g_payload_debug_axis==255);
 request(1,1,0);assert(reply[0]==0 && g_payload_profile==1);
 s_command_active=1;request(1,0,0);assert(reply[0]==2 && g_payload_profile==1);s_command_active=0;
 incoming[0]=.9f;incoming[1]=20;incoming[2]=.2f;incoming[3]=.1f;incoming[4]=0;incoming[5]=.05f;
 float empty=g_gravity_scale[1], other=g_payload_scale[2];
 request(2,1,1);assert(reply[0]==0 && g_payload_scale[1]==.9f && g_gravity_scale[1]==empty && g_payload_scale[2]==other);
 request(3,1,1);assert(reply[0]==0 && g_payload_debug_axis==1);
 motors[1].measure.position=-1.25f;now=151;process_payload_command(1);
 assert(g_payload_debug_axis==255 && s_filters[1].target_pos==-1.25f && g_payload_profile==1);
 now=200;request(3,1,1);assert(g_payload_debug_axis==1);
 now=320;request(5,1,1);assert(reply[5]==0xB3 && reply[4]==1 && outgoing[0]==-1.25f);
 now=450;process_payload_command(1);assert(g_payload_debug_axis==1);
 now=471;process_payload_command(1);assert(g_payload_debug_axis==255);
 request(3,1,1);assert(g_payload_debug_axis==1);
 request(4,1,1);assert(reply[0]==0 && g_payload_debug_axis==255);
 g_safety_latched=1;request(3,1,1);assert(reply[0]==2 && g_payload_debug_axis==255);g_safety_latched=0;
 s_safety_grace=1;request(3,1,1);assert(reply[0]==2);s_safety_grace=0;
 request(3,1,1);g_gravity_abort=1;process_payload_command(1);assert(g_payload_debug_axis==255);g_gravity_abort=0;
 request(3,1,1);process_payload_command(0);assert(g_payload_debug_axis==255);
 request(1,0,0);assert(reply[0]==0 && g_payload_profile==0 && GravityPayload_ExtraMass()==0);
 request(0,1,1);assert(reply[0]==3);
 magic=0;request(1,1,0);assert(reply[0]==1 && g_payload_profile==0);
 magic=0xB2;request(1,1,6);assert(reply[0]==1);
 /* Runtime SWITCH may pause following; SELECT keeps its original busy rejection. */
 axis=1;g_safety_latched=1;request(6,1,1);assert(reply[0]==2 && g_payload_profile==0);g_safety_latched=0;
 s_command_active=1;request(6,1,1);
 assert(reply[0]==4 && g_payload_profile==1 && s_payload_switch_hold && !s_command_active);
 assert(s_filters[1].target_pos==motors[1].measure.position);
 now+=50;request(6,1,1);assert(reply[0]==4);
 request(6,0,1);assert(reply[0]==2 && g_payload_profile==1);
 request(2,1,1);assert(reply[0]==2); /* tuning cannot change halfway */
 float e[6]={0},v[6]={0},t[6]={25,25,25,25,25,25};
 float st[6]={.001f,.001f,.001f,.001f,.001f,.001f},vm[6]={30,30,30,30,30,30},out[6],kd[6];
 for(unsigned i=0;i<60;++i)GravityControl_Update(e,v,t,t,st,vm,.01f,out,kd);
 assert(!g_payload_switching && !g_gravity_abort);
 request(6,1,1);assert(reply[0]==0 && s_payload_switch_hold);
 now+=151;process_payload_command(1);assert(!s_payload_switch_hold);
 request(6,0,1);assert(reply[0]==4 && g_payload_profile==0);
 now+=151;process_payload_command(1);assert(!s_payload_switch_hold);
 puts("PASS payload selection, per-axis settings, query, free/hold, timeout, fault/offline and unchanged empty profile");
 return 0;
}
'''
    with tempfile.TemporaryDirectory(prefix="payload_session_") as folder:
        temp = Path(folder)
        harness = temp / "session.c"
        harness.write_text(stub + handlers + tests, encoding="utf-8")
        exe = temp / "session.exe"
        subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-Imodules/gravity",
                        str(harness), "modules/gravity/gravity_payload_urdf.c", "modules/gravity/gravity_urdf.c",
                        "-lm", "-o", str(exe)], cwd=ROOT, env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True)


if __name__ == "__main__":
    main()
