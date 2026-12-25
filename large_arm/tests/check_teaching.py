"""Compile production teaching engine and actual manipulator task with a fake board."""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from check_free_start import RUNTIME, HARNESS

ROOT = Path(__file__).resolve().parents[1]

FIXTURE = r'''
static TeachPoint test_points[] = {
 {0,{-2.5f,-.5f,-.3f,0,0,0}},
 {500,{-2.48f,-.48f,-.28f,.02f,.02f,.02f}},
 {1000,{-2.46f,-.46f,-.26f,.04f,.04f,.04f}}
};
const TeachTrajectory kTeachTrajectory={test_points,3,0,63};
static uint8_t done_seen;

void vTaskDelayUntil(TickType_t *wake,uint32_t period) {
 *wake+=period;tick+=period;
 if(step==0) {
  assert_free();
  g_payload_profile=0;
  if(scenario==1)g_payload_profile=1;
  if(scenario==2)test_points[1].encoder_rad[0]=NAN;
  if(scenario==3)motors[1].measure.position=-1.7f;
  if(scenario==11)g_teach_speed=1; /* valid; fixture peak .04rad/s */
  if(scenario==12)g_teach_speed=NAN;
  g_teach_request=TEACH_REQUEST_START;
 } else if(step==1) {
  if(scenario==1 || scenario==2 || scenario==3 || scenario==12) {
   assert(!s_teach_owns && g_teach_state==TEACH_ERROR && g_gravity_mode==1);
   assert(!g_safety_latched);longjmp(finished,1);
  }
  assert(s_teach_owns && s_command_active && g_gravity_mode==3);
  assert(g_teach_state==TEACH_ENTRY);
  for(unsigned i=0;i<6;++i)assert(output_position[i]==motors[i].measure.position);
  if(scenario==4)g_teach_request=TEACH_REQUEST_STOP;
  if(scenario==5)online=0;
  if(scenario==6)motors[4].measure.position+=.7f;
  if(scenario==7)tick+=121;
  if(scenario==8)motors[4].measure.state=8;
  if(scenario==9)g_safety_reset=1;
  if(scenario==10) {payload_profile=1;payload_pending=1;}
 } else if(step==2) {
  if(scenario==4) {
   assert(!s_teach_owns && g_teach_state==TEACH_STOPPED && g_gravity_mode==1);
   for(unsigned i=0;i<6;++i)assert(output_kp[i]==0);
   longjmp(finished,1);
  }
  if(scenario==5) {
   assert(!s_teach_owns && g_teach_error==TEACH_ERR_HEALTH);assert_zero();
   online=1;
  }
  if(scenario==6 || scenario==7) {
   assert(!s_teach_owns && g_teach_state==TEACH_ERROR);
   assert(g_safety_fault & SAFETY_FAULT_TEACH);assert_zero();longjmp(finished,1);
  }
  if(scenario==8) {
   assert(!s_teach_owns && g_safety_latched);assert_zero();longjmp(finished,1);
  }
  if(scenario==9) {
   assert(!s_teach_owns && g_teach_error==TEACH_ERR_HEALTH);
   longjmp(finished,1);
  }
  if(scenario==10)assert(payload_status==2 && g_payload_profile==0 && s_teach_owns);
 } else if(scenario==5 && step==3) {
  assert(!s_teach_owns && g_gravity_mode==1);longjmp(finished,1);
 }
 if(s_teach_owns) {
  if(scenario==11 && step==10)g_teach_request=TEACH_REQUEST_START;
  if(scenario==11 && step==11)assert(g_teach_time_s>0 && g_teach_state==TEACH_PLAY);
  /* External streams cannot take ownership or change payload while replaying. */
  uart_command(63,0,0xA5);++command_seq;
  for(unsigned i=0;i<6;++i) {
   cc_command.joint[i]=NAN;
   if(!(scenario==6 && step==1))motors[i].measure.position=output_position[i];
  }
  if(step>2)assert(g_teach_error==0 && !g_safety_latched);
 } else if(step>3) {
  assert(g_teach_state==TEACH_DONE && g_gravity_mode==1 && !s_command_active);
  for(unsigned i=0;i<6;++i)assert(output_kp[i]==0);
  if(done_seen)longjmp(finished,1);
  done_seen=1;
  ++step;return;
 }
 ++step;assert(step<2000);
}

int main(int argc,char **argv) {
 assert(argc==2);scenario=(unsigned)atoi(argv[1]);
 ManipulatorInit();assert(!s_teach_owns && g_teach_request==0);
 g_payload_profile=1;
 for(unsigned i=0;i<6;++i)motors[i].measure.position=test_points[0].encoder_rad[i];
 g_teach_end_hold_ms=30;
 if(setjmp(finished)==0)ManipulatorTask(NULL);
 printf("PASS teaching board scenario %u\n",scenario);return 0;
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default="gcc")
    args = parser.parse_args()
    compiler = shutil.which(args.compiler)
    if not compiler:
        parser.error("compiler not found")
    env = os.environ.copy()
    env["PATH"] = str(Path(compiler).parent)+os.pathsep+env.get("PATH", "")
    common = [compiler,"-std=c11","-Wall","-Wextra","-Werror",
              "-Iapplication/manipulator","-Imodules/algorithm/joint_filter","-Imodules/motor/DMmotor"]
    engine = ["application/manipulator/teach_replay.c","modules/algorithm/joint_filter/joint_filter.c"]
    def run(command):
        subprocess.run(command,cwd=ROOT,env=env,check=True,timeout=30)
    with tempfile.TemporaryDirectory(prefix="board_teaching_") as folder:
        temp = Path(folder)
        exe = temp/"engine.exe"
        run(common+["tests/teach_replay_host.c",*engine,"-o",str(exe),"-lm"])
        run([str(exe)])
        (temp/"runtime.h").write_text(RUNTIME,encoding="utf-8")
        for name in ("dmmotor.h","custom_controller.h","arm_telemetry.h","uart7_cmd_rx.h",
                     "arm_tool.h","daemon.h","cmsis_os.h","main.h","usart.h","bsp_dwt.h","bsp_log.h"):
            (temp/name).write_text('#include "runtime.h"\n',encoding="utf-8")
        host = temp/"task.c"
        host.write_text(HARNESS[:HARNESS.index("void vTaskDelayUntil(")]+FIXTURE,encoding="utf-8")
        exe = temp/"task.exe"
        run([*common[:1],"-I"+folder,*common[1:],"-Imodules/gravity",str(host),*engine,
                    "application/manipulator/gripper_control.c","modules/gravity/gravity_urdf.c",
                    "modules/gravity/gravity_payload_urdf.c","-o",str(exe),"-lm"])
        for scenario in range(13):
            run([str(exe),str(scenario)])
        # Exporter -> actual generated C -> board validator, using the user's
        # available recording when present. No production trajectory overwrite.
        spec=importlib.util.spec_from_file_location("export_teach",ROOT/"tools/export_teach.py")
        exporter=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(exporter)
        pc=ROOT.parent/"large_arm_pc_debug"
        source=pc/"trajectories/demo_empty1.json"
        if source.exists():
            ident,times,qs=exporter.load(source,.4,3,pc)
            generated=temp/"generated.c"
            generated.write_text(exporter.render(ident,times,qs,speed=.4,smooth=3),encoding="utf-8")
            a=exporter.board_axes()
            config=",\n".join("{%sf,%sf,6.0f,%sf,.35f}"%(r["q_min"],r["q_max"],r["max_vel"]) for r in a)
            validation=temp/"validate.c"
            validation.write_text('#include "teach_trajectory.h"\n#include <assert.h>\n'
                                  'int main(void) {TeachAxisConfig a[6]={'+config+'};'
                                  'TeachOptions o={.4f,.2f,1000,120};'
                                  'assert(TeachReplay_Validate(&kTeachTrajectory,a,&o,0)==TEACH_OK);'
                                  'o.speed=.5f;assert(TeachReplay_Validate(&kTeachTrajectory,a,&o,0)==TEACH_ERR_SPEED);return 0;}\n',encoding="utf-8")
            exported_exe=temp/"validate.exe"
            run(common+[str(validation),str(generated),*engine,"-o",str(exported_exe),"-lm"])
            run([str(exported_exe)])
            data=json.loads(source.read_text(encoding="utf-8-sig"))
            original=json.loads(json.dumps(data))
            invalid=temp/"invalid.json"
            for mutation in (lambda d:d.update(complete=False),
                             lambda d:d.update(format="xiaobi-teach-v1"),
                             lambda d:d["samples"][0].__setitem__(1,0),
                             lambda d:d["samples"][1].__setitem__(0,d["samples"][0][0])):
                copy=json.loads(json.dumps(original));mutation(copy)
                invalid.write_text(json.dumps(copy),encoding="utf-8")
                try:
                    exporter.load(invalid,.4,3,pc)
                except ValueError:
                    pass
                else:
                    raise AssertionError("exporter accepted invalid trajectory")
            print("PASS real PC JSON export, generated C board validation and invalid input rejection")
    print("PASS board teaching integration; no adapter opened or firmware flashed")


if __name__ == "__main__":
    main()
