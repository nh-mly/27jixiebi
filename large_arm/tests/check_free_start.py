"""Run the actual manipulator task and output logic with an in-memory board."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]

RUNTIME = r'''
#pragma once
#include <stdint.h>
#include "dm_motor_def.h"
#define CC_JOINT_NUM 6U
#define CC_BUTTON_NUM 6U
typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(x) (x)
typedef struct {
    struct {float position, velocity, torque, T_Mos, T_Rotor; uint8_t state;} measure;
    DMMotorRange_t range;
    uint32_t rx_count;
    uint8_t can_id;
} DMMotorInstance;
typedef struct {DMMotorModel_e model; uint8_t can_id; void *can_handle;} DMMotor_Init_Config_s;
typedef struct {float joint[6]; uint8_t button[6];} CC_Cmd_s;
extern int hfdcan1, huart1;
extern volatile uint32_t g_u7_cmd_valid_count;
extern volatile float g_u7_cmd_last_joint[6];
extern volatile uint8_t g_u7_cmd_last_button[6];
DMMotorInstance *DMMotorInit(DMMotor_Init_Config_s *config);
void DMMotorEnable(DMMotorInstance *motor);
void DMMotorClearError(DMMotorInstance *motor);
uint8_t DMMotorIsOnline(DMMotorInstance *motor);
uint8_t DMMotorIsEnabled(DMMotorInstance *motor);
void DMMotorSetMIT(DMMotorInstance*, float, float, float, float, float);
void CC_Init(void *uart);
uint32_t CC_GetSeq(void);
uint8_t CC_GetLatest(CC_Cmd_s *command);
void Uart7CmdRxInit(void);
void Uart7CmdRxService(void);
uint8_t Uart7PayloadTake(uint8_t*, float[6], uint8_t[6]);
void Uart7PayloadReply(uint8_t, const float[6], const uint8_t[6]);
void ArmTelemetryInit(void);
void ArmTelemetryPoll(uint32_t, const float[6], uint8_t, uint8_t);
void arm_tool_init(void);
uint32_t HAL_GetTick(void);
TickType_t xTaskGetTickCount(void);
void osDelay(uint32_t);
void vTaskDelayUntil(TickType_t*, uint32_t);
#define LOGINFO(...) ((void)0)
'''

HARNESS = r'''
#include "runtime.h"
#include "manipulator.c"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>

int hfdcan1, huart1;
volatile uint32_t g_u7_cmd_valid_count;
volatile float g_u7_cmd_last_joint[6];
volatile uint8_t g_u7_cmd_last_button[6];
static DMMotorInstance motors[7];
static float output_kp[7], output_tau[7], output_position[7];
static uint32_t tick, command_seq;
static CC_Cmd_s cc_command;
static unsigned step, scenario;
static uint8_t online = 1;
static uint8_t payload_pending, payload_profile, payload_status;
static jmp_buf finished;

DMMotorInstance *DMMotorInit(DMMotor_Init_Config_s *config) {
    DMMotorInstance *m = &motors[config->can_id];
    m->can_id=config->can_id; m->rx_count=1; m->measure.state=1;
    m->measure.position=(config->can_id < 6) ?
        (kManipJointParams[config->can_id].q_min+kManipJointParams[config->can_id].q_max)/2 : 1;
    m->measure.T_Mos=m->measure.T_Rotor=25;
    m->range=(DMMotorRange_t){-12.5f,12.5f,-30,30,-28,28};
    return m;
}
void DMMotorEnable(DMMotorInstance *m) {m->measure.state=1;}
void DMMotorClearError(DMMotorInstance *m) {m->measure.state=0;}
uint8_t DMMotorIsOnline(DMMotorInstance *m) {(void)m;return online;}
uint8_t DMMotorIsEnabled(DMMotorInstance *m) {return m->measure.state==1;}
void DMMotorSetMIT(DMMotorInstance *m,float p,float v,float kp,float kd,float tau) {
    (void)v;(void)kd;output_position[m->can_id]=p;
    output_kp[m->can_id]=kp;output_tau[m->can_id]=tau;
}
void CC_Init(void *uart) {(void)uart;}
uint32_t CC_GetSeq(void) {return command_seq;}
uint8_t CC_GetLatest(CC_Cmd_s *c) {*c=cc_command;return command_seq!=0;}
void Uart7CmdRxInit(void) {}
void Uart7CmdRxService(void) {}
uint8_t Uart7PayloadTake(uint8_t *seq,float v[6],uint8_t b[6]) {
    if(!payload_pending)return 0;
    payload_pending=0;*seq=17;
    for(unsigned i=0;i<6;++i){v[i]=0;b[i]=0;}
    b[0]=6;b[1]=payload_profile;b[3]=1;b[5]=0xB2;return 1;
}
void Uart7PayloadReply(uint8_t seq,const float v[6],const uint8_t b[6]) {(void)seq;(void)v;payload_status=b[0];}
void ArmTelemetryInit(void) {}
void ArmTelemetryPoll(uint32_t now,const float a[6],uint8_t valid,uint8_t fault) {
    (void)now;(void)a;(void)valid;(void)fault;
}
void arm_tool_init(void) {}
uint32_t HAL_GetTick(void) {return tick;}
TickType_t xTaskGetTickCount(void) {return tick;}
void osDelay(uint32_t ms) {tick+=ms;}

static void uart_command(uint8_t mask,uint8_t profile,uint8_t magic) {
    for(unsigned i=0;i<6;++i) {g_u7_cmd_last_joint[i]=motors[i].measure.position+.1f;g_u7_cmd_last_button[i]=0;}
    g_u7_cmd_last_button[2]=0xB2;g_u7_cmd_last_button[3]=profile;
    g_u7_cmd_last_button[4]=mask;g_u7_cmd_last_button[5]=magic;
    ++g_u7_cmd_valid_count;
}
static void assert_free(void) {
    assert(g_gravity_mode==1 && g_payload_profile==1);
    for(unsigned i=0;i<6;++i) assert(output_kp[i]==0);
    assert(fabsf(output_tau[1])>0);
}
static void assert_zero(void) {
    for(unsigned i=0;i<6;++i) assert(output_kp[i]==0 && output_tau[i]==0);
}

void vTaskDelayUntil(TickType_t *wake,uint32_t period) {
    *wake+=period;tick+=period;
    if(scenario>=16 && scenario<=21) {
        const uint8_t start_profile=(scenario==17)?1:0;
        const uint8_t next_profile=1-start_profile;
        const uint8_t start_mask=(scenario==20)?(1U<<4):63;
        if(step==0) {
            if(scenario!=19)uart_command(start_mask,start_profile,0xA5);
        } else if(step==1) {
            assert((scenario==19)?!s_command_active:(s_command_active && g_gravity_mode==3));
            /* Recorded case: an already-following motor is just past its limit. */
            motors[0].measure.position=-.9974f;
            if(scenario==21)tick+=151; /* SWITCH cannot preserve an already-expired session */
            payload_profile=next_profile;payload_pending=1;
        } else if(step<=64) {
            assert(s_payload_switch_hold && g_gravity_mode==3 && !s_command_active);
            assert(s_payload_resume_mask==((scenario==19 || scenario==21)?0:start_mask));
            assert(fabsf(output_position[0]-(-.9974f))<1e-6f);
            for(unsigned i=0;i<6;++i)assert(output_kp[i]>0);
            if(step==2) {
                assert(payload_status==4);
                motors[0].measure.position=-.9947f; /* drift must not become a new reference */
                cc_command.joint[0]=NAN;++command_seq; /* discard cached USART1 goal */
            }
            if(step%4==0)payload_pending=1;
            if(step==64) {
                assert(!g_payload_switching && payload_status==0);
                payload_pending=0;
                uart_command(start_mask,start_profile,0xA5); /* late old-profile goal */
            }
        } else if(step==65) {
            assert(s_payload_switch_hold && !s_command_active && g_gravity_mode==3);
            assert(fabsf(output_position[0]-(-.9974f))<1e-6f);
            if(scenario==18)tick+=151; /* lost heartbeat invalidates continuation */
            uart_command(63,next_profile,0xA5);
        } else if(step==66) {
            if(scenario==16 || scenario==17) {
                assert(s_command_active && !s_payload_switch_hold && !s_payload_resume_mask);
                assert(g_gravity_mode==3 && !g_safety_latched);
                assert(output_position[0]<-.9974f && output_position[0]>=-.9974f-.00801f);
                assert(s_target[0]==kManipJointParams[0].q_max); /* target cap still enforced */
                for(unsigned i=0;i<6;++i)assert(output_kp[i]>0);
                /* Same-profile SWITCH must not capture feedback or pause again. */
                payload_pending=1;
            } else {
                assert(!s_command_active && !s_payload_switch_hold && !s_payload_resume_mask);
                assert(g_gravity_mode==1);
                for(unsigned i=0;i<6;++i)assert(output_kp[i]==0);
                longjmp(finished,1);
            }
        } else {
            assert(payload_status==0 && s_command_active && g_gravity_mode==3);
            assert(!s_payload_switch_hold && !s_payload_resume_mask);
            assert(output_position[0]<-.9974f && s_target[0]==kManipJointParams[0].q_max);
            longjmp(finished,1);
        }
        ++step;return;
    }
    if(scenario==15) {
        if(step==0){motors[5].measure.position=-3;uart_command(63,1,0xA5);++step;return;}
        assert_free();assert(!s_command_active);assert(output_kp[5]==0);
        longjmp(finished,1); /* outside-limit startup never pulls toward the boundary */
    }
    if(scenario==13 || scenario==14) {
        if(step==0) {assert_free();uart_command(1U<<4,1,0xA5);}
        else if(step==1) {
            assert(g_gravity_mode==3);
            payload_profile=0;payload_pending=1;
            s_gripper.contact_stopped=1; /* completed contact must survive profile change */
        } else if(step==2) {
            assert(payload_status==4 && g_payload_switching && g_payload_profile==0);
            assert(s_payload_switch_hold && g_gravity_mode==3 && !s_command_active);
            assert(output_position[4]==motors[4].measure.position);
            assert(s_gripper.contact_stopped && output_kp[6]>0);
            uart_command(1U<<4,1,0xA5); /* stale old-profile motion must not break the hold */
            if(scenario==14)tick+=151;
        } else if(scenario==14) {
            assert(!s_payload_switch_hold && g_gravity_mode==1);
            for(unsigned i=0;i<6;++i)assert(output_kp[i]==0);
            longjmp(finished,1);
        } else if(step<64) {
            assert(s_payload_switch_hold && g_gravity_mode==3 && !s_command_active);
            assert(output_position[4]==motors[4].measure.position);
            if(step%4==0){payload_pending=1;uart_command(0,0,0xA5);}
            assert(s_gripper.contact_stopped);
        } else if(step==64) {
            assert(!g_payload_switching && payload_status==0);
            uart_command(1U<<4,0,0xA5);
        } else {
            assert(g_gravity_mode==3 && s_command_active && !s_payload_switch_hold);
            assert(output_position[4]>motors[4].measure.position);
            longjmp(finished,1);
        }
        ++step;return;
    }
    if(scenario==12) {
        if(step==0) {
            assert_free();uart_command(0,1,0xA5);
            g_u7_cmd_last_button[0]=GRIPPER_OPEN;g_u7_cmd_last_button[1]=0xA7;
            motors[1].measure.torque=5; /* Another joint must not stop the gripper. */
        } else if(step==1) {
            assert_free();assert(!s_gripper.contact_stopped);
            assert(fabsf(output_position[6]-.95f)<1e-6f);
            motors[6].measure.position=.98f;motors[6].measure.torque=-MANIP_GRIPPER_OPEN_STOP_NM;
        } else if(step==2) {
            assert_free();assert(s_gripper.contact_stopped);
            assert(fabsf(output_position[6]-.98f)<1e-6f);
            assert(output_kp[6]==MANIP_GRIPPER_KP);
            ++g_u7_cmd_valid_count;motors[6].measure.position=.9f;motors[6].measure.torque=0;
        } else {
            assert_free();assert(s_gripper.contact_stopped);
            assert(fabsf(output_position[6]-.98f)<1e-6f);
            longjmp(finished,1);
        }
        ++step;return;
    }
    if(step==0) {
        assert_free();
        assert(fabsf(g_gravity_ramp-.01f)<1e-6f);
        if(scenario==0) longjmp(finished,1); /* no position command at boot */
        if(scenario==1) uart_command(1U<<4,1,0xA5); /* valid loaded J4 target */
        if(scenario==2) uart_command(0,1,0xA5); /* gripper-only */
        if(scenario==3) uart_command(1U<<4,0,0xA5); /* wrong payload */
        if(scenario==4) {uart_command(1U<<4,1,0xA5);g_u7_cmd_last_joint[4]=NAN;}
        if(scenario==5) uart_command(1U<<4,1,0); /* unmarked test frame */
        if(scenario==6) {
            for(unsigned i=0;i<6;++i) cc_command.joint[i]=motors[i].measure.position+.1f;
            ++command_seq;
        }
        if(scenario>=7) uart_command(1U<<4,1,0xA5);
    } else if(step==1) {
        if(scenario>=2 && scenario<=5) {assert_free();longjmp(finished,1);}
        assert(g_gravity_mode==3 && s_auto_follow_active);
        assert(output_kp[4]==kManipJointParams[4].kp);
        assert(output_position[4]>motors[4].measure.position);
        assert(output_position[4]-motors[4].measure.position<=.00801f);
        assert(fabsf(g_gravity_ramp-.02f)<1e-6f); /* ramp preserved */
        if(scenario==1 || scenario==6) tick+=MANIP_CMD_TIMEOUT_MS;
        if(scenario==7) online=0;
        if(scenario==8) motors[4].measure.state=8;
        if(scenario==9) {uart_command(1U<<4,1,0xA5);g_u7_cmd_last_joint[4]=NAN;}
        if(scenario==10) motors[4].measure.velocity=4;
        if(scenario==11) motors[4].measure.T_Mos=90;
    } else if(step==2) {
        if(scenario==7) {
            assert(g_gravity_mode==1);assert_zero();online=1;
            uart_command(1U<<4,1,0xA5); /* command cached while offline is discarded on reconnect */
        } else if(scenario==8 || scenario==10 || scenario==11) {
            assert(g_safety_latched && g_gravity_mode==3);assert_zero();
            motors[4].measure.state=1;motors[4].measure.velocity=0;motors[4].measure.T_Mos=25;
            tick+=MANIP_CMD_TIMEOUT_MS;
        } else {
            assert_free();assert(!s_command_active);
            assert(fabsf(g_gravity_ramp-.03f)<1e-6f);
            longjmp(finished,1);
        }
    } else if(step==3) {
        if(scenario==7) {assert_free();assert(!s_command_active);longjmp(finished,1);}
        assert(g_safety_latched);assert_zero(); /* fault never auto-clears */
        g_safety_reset=1;
    } else if(step==4) {
        assert(!g_safety_latched && !s_auto_follow_active && g_gravity_mode==1);
        for(unsigned i=0;i<6;++i) assert(output_kp[i]==0);
        longjmp(finished,1);
    }
    ++step;assert(step<6);
}

int main(int argc,char **argv) {
    assert(argc==2);scenario=(unsigned)atoi(argv[1]);
    assert(g_gravity_mode==1 && g_payload_profile==GRAVITY_PAYLOAD_DEFAULT_PROFILE);
    ManipulatorInit();assert(g_gravity_mode==1 && g_payload_profile==GRAVITY_PAYLOAD_DEFAULT_PROFILE);
    g_payload_profile=(scenario>=16 && scenario!=17)?0:1;
    if(setjmp(finished)==0) ManipulatorTask(NULL);
    printf("PASS board task scenario %u\n",scenario);
    return 0;
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default="gcc")
    args = parser.parse_args()
    compiler = shutil.which(args.compiler)
    if compiler is None:
        parser.error("compiler not found")
    env = os.environ.copy()
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="free_start_") as folder:
        temp = Path(folder)
        (temp / "runtime.h").write_text(RUNTIME, encoding="utf-8")
        for name in ("dmmotor.h", "custom_controller.h", "arm_telemetry.h", "uart7_cmd_rx.h",
                     "arm_tool.h", "daemon.h", "cmsis_os.h", "main.h", "usart.h",
                     "bsp_dwt.h", "bsp_log.h"):
            (temp / name).write_text('#include "runtime.h"\n', encoding="utf-8")
        (temp / "host.c").write_text(HARNESS, encoding="utf-8")
        exe = temp / "host.exe"
        subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-I" + folder,
                        "-Iapplication/manipulator", "-Imodules/motor/DMmotor",
                        "-Imodules/gravity", "-Imodules/algorithm/joint_filter",
                        str(temp / "host.c"), "application/manipulator/gripper_control.c",
                        "application/manipulator/teach_replay.c", "application/manipulator/teach_trajectory.c",
                        "modules/algorithm/joint_filter/joint_filter.c",
                        "modules/gravity/gravity_urdf.c", "modules/gravity/gravity_payload_urdf.c",
                        "-o", str(exe), "-lm"], cwd=ROOT, env=env, check=True)
        for scenario in range(22):
            subprocess.run([str(exe), str(scenario)], cwd=ROOT, env=env, check=True, timeout=5)
    print("PASS configured startup profile and explicit 2kg, real UART7/USART1 follow, ramp continuity, timeout/offline, "
          "invalid/gripper-only isolation, motor/speed/temperature faults, explicit recovery and CAN6 feedback torque stop")


if __name__ == "__main__":
    main()
