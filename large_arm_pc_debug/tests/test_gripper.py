"""Board-state-machine parity and fake-bus keyboard control, no adapter access."""
import contextlib
import io
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
import unittest
from unittest.mock import patch

import app
from control.gripper import GripperControl, GripperKeyboard, HOLD, OPEN, CLOSE, RELEASE, load_settings
from tests.test_teaching import TeachController, TeachMotor
from tests.test_pc_debug import Clock, ROOT

SETTINGS = load_settings(ROOT/"config/gripper.json")


class GripMotor(TeachMotor):
    def get_register_u32(self,rid,timeout):
        return 2 if self.mid == 6 and self.ctrl.bad_grip_mode else super().get_register_u32(rid,timeout)

    def get_state_snapshot(self):
        s = super().get_state_snapshot()
        if self.mid == 6 and s is not None:
            if self.ctrl.grip_contact and self.ctrl.grip_moves >= 4:
                s.state.torq = -.6
            if self.ctrl.grip_stale and self.ctrl.grip_moves >= 4:
                s.feedback_age_s = .5
        return s

    def enable(self):
        super().enable()
        if self.mid == 6 and self.ctrl.grip_no_ack:
            self.ctrl.enabled.discard(6)

    def send_mit(self,p,v,kp,kd,tau):
        super().send_mit(p,v,kp,kd,tau)
        if self.mid == 6 and kp > 0:
            self.ctrl.grip_moves += 1
            if self.ctrl.grip_send_error:
                raise RuntimeError("J6 send failed")


class GripController(TeachController):
    def __init__(self,clock,**options):
        for key in ("grip_contact","grip_stale","bad_grip_mode","grip_no_ack","grip_send_error"):
            setattr(self,key,options.pop(key,False))
        super().__init__(clock,**options)
        self.zero.append(1.0)
        self.grip_moves = 0

    def add_damiao_motor(self,mid,fid,model):
        self.events.append(("add",mid,fid,model))
        return GripMotor(self,mid,fid,model)


class Keyboard:
    def __init__(self,action=CLOSE):
        self.action = action
    def poll(self):
        return self.action


class GripperTests(unittest.TestCase):
    def invoke(self,argv,keyboard=None,**options):
        clock = Clock()
        ctrl = GripController(clock,**options)
        output = io.StringIO()
        with patch.object(time,"monotonic",clock.monotonic),patch.object(time,"sleep",clock.sleep), \
                contextlib.redirect_stdout(output),contextlib.redirect_stderr(output):
            code = app.main(argv,controller_factory=ctrl.open,keyboard_factory=lambda:keyboard or Keyboard())
        return code,ctrl,output.getvalue()

    def test_board_contact_direction_threshold_latch_timeout_release(self):
        for action,threshold,direction in ((OPEN,.3,-1),(CLOSE,.6,1)):
            for sign in (-1,1):
                c = GripperControl(SETTINGS)
                c.accept(action,0)
                p,kp,kd = c.output(0,True,2,sign*(threshold-.001),.01)
                self.assertAlmostEqual(p,2+direction*.05)
                self.assertEqual((kp,kd),(5,.2))
                p,_,_ = c.output(10,True,2.01,sign*threshold,.01)
                self.assertEqual(p,2.01)
                self.assertTrue(c.contact_stopped)
                for t in range(20,140,10):
                    c.accept(action,t)
                    self.assertEqual(c.output(t,True,2.2,0,.01)[0],2.01)
                c.accept(CLOSE if action == OPEN else OPEN,140)
                self.assertAlmostEqual(c.output(140,True,2.2,0,.01)[0],2.2-direction*.05)
                p,_,_ = c.output(291,True,1.7,0,.01)
                self.assertEqual(p,1.7)
                self.assertEqual(c.action,HOLD)
                self.assertFalse(c.active)
                c.accept(RELEASE,300)
                self.assertEqual(c.output(1000,True,1.1,0,.01),(0,0,0))
                c.accept(HOLD,1010)
                self.assertEqual(c.output(1010,True,.9,0,.01)[0],.9)
                self.assertEqual(c.output(1020,False,.9,0,.01),(0,0,0))
                self.assertEqual(c.output(1030,True,float("nan"),0,.01),(0,0,0))
        c = GripperControl(SETTINGS)
        c.accept(OPEN,0xFFFFFFCD)
        c.output(30,True,1,0,.01)
        self.assertTrue(c.active)
        c.output(100,True,.8,0,.01)
        self.assertFalse(c.active)

    def test_keyboard_ignores_extended_keys_and_sticky_actions(self):
        class Console:
            keys = []
            def kbhit(self): return bool(self.keys)
            def getwch(self): return self.keys.pop(0)
        console = Console()
        keyboard = GripperKeyboard(console)
        for keys,expected in ((["O"],OPEN),([],OPEN),(["\xe0","c"],OPEN),(["C"],CLOSE),([" "],HOLD),(["r"],RELEASE)):
            console.keys = keys
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(keyboard.poll(),expected)
        console.keys = ["\x03"]
        with self.assertRaises(KeyboardInterrupt): keyboard.poll()

    def test_gripper_only_enables_and_controls_only_j6(self):
        code,ctrl,output = self.invoke(["--enable","--gripper-only","--gripper-keyboard","--duration",".3","--ramp",".1"])
        self.assertEqual(code,0,output)
        self.assertEqual(ctrl.ever_enabled,{6})
        self.assertFalse(ctrl.enabled)
        commands = [e for e in ctrl.events if e[0] == "mit"]
        self.assertTrue(all(e[1] == 6 for e in commands))
        self.assertTrue(any(e[4:]==(5,.2,0) for e in commands))
        self.assertIn("J6 disabled confirmed",output)

    def test_j6_close_contact_holds_without_changing_six_axis_output(self):
        code,ctrl,output = self.invoke(["--enable","--gripper-keyboard","--duration",".4","--ramp",".1","j1"],grip_contact=True)
        self.assertEqual(code,0,output)
        self.assertEqual(ctrl.ever_enabled,{1,6})
        self.assertFalse(ctrl.enabled)
        commands = [e for e in ctrl.events if e[0]=="mit" and e[1]==6 and e[4]==5]
        self.assertGreater(len(commands),5)
        self.assertEqual(commands[4][2],commands[-1][2])
        self.assertIn("力矩阈值到达",output)
        self.assertTrue(all(e[4] == 0 for e in ctrl.events if e[0]=="mit" and e[1]==1))

    def test_no_flag_never_touches_j6_and_invalid_cli_never_controls(self):
        code,ctrl,output = self.invoke(["--enable","--duration",".2","--ramp",".1","j1"])
        self.assertEqual(code,0,output)
        self.assertFalse(any(len(e)>1 and e[1]==6 for e in ctrl.events))
        for argv in (["--gripper-keyboard"],["--enable","--gripper-only"],
                     ["--enable","--gripper-only","--gripper-keyboard","j1"],
                     ["--gripper-keyboard","--status"],
                     ["--enable","--gripper-keyboard","--zero","j1"]):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                app.parse_args(argv)

    def test_bad_j6_feedback_mode_or_mapping_refuses_before_any_enable(self):
        argv = ["--enable","--gripper-keyboard","--duration",".3","--ramp",".1","j1"]
        for options in (dict(bad_grip_mode=True),dict(bad_limits={6}),dict(stale={6}),
                        dict(enabled={6}),dict(fault={6}),dict(hot={6}),dict(missing={6})):
            code,ctrl,output = self.invoke(argv,**options)
            self.assertEqual(code,2,output)
            self.assertFalse(ctrl.ever_enabled,output)
        code,ctrl,output = self.invoke(argv,grip_stale=True)
        self.assertEqual(code,2,output)
        self.assertFalse(ctrl.enabled)
        code,ctrl,output = self.invoke(argv,grip_send_error=True)
        self.assertEqual(code,2,output)
        self.assertFalse(ctrl.enabled)

    def test_release_stays_zero_and_failed_enable_or_disable_is_not_success(self):
        argv = ["--enable","--gripper-only","--gripper-keyboard","--duration",".3","--ramp",".1"]
        code,ctrl,output = self.invoke(argv,keyboard=Keyboard(RELEASE))
        self.assertEqual(code,0,output)
        self.assertTrue(all(e[4:]==(0,0,0) for e in ctrl.events if e[0]=="mit" and e[1]==6))
        for options in (dict(grip_no_ack=True),dict(disable_no_ack=True),dict(enable_error=True)):
            code,ctrl,output = self.invoke(argv,**options)
            self.assertEqual(code,2,output)
            self.assertIn(("disable",6),ctrl.events)

    def test_teaching_record_replay_work_with_manual_gripper(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"teach.json"
            code,ctrl,output = self.invoke(["--record",str(path),"--enable","--gripper-keyboard",
                                           "--duration",".3","--ramp",".1","all"],keyboard=Keyboard(HOLD))
            self.assertEqual(code,0,output)
            self.assertEqual(ctrl.ever_enabled,set(range(7)))
            data=json.loads(path.read_text(encoding="utf-8"))
            self.assertTrue(all(len(row)==7 for row in data["samples"]))
            code,ctrl,output = self.invoke(["--replay",str(path),"--enable","--gripper-keyboard",
                                           "--ramp",".1","--end-hold",".1","all"],keyboard=Keyboard(OPEN))
            self.assertEqual(code,0,output)
            self.assertEqual(ctrl.ever_enabled,set(range(7)))
            self.assertFalse(ctrl.enabled)

    def test_native_lock_and_gripper_share_owner_and_both_disable(self):
        code,ctrl,output=self.invoke(["--enable","--mode","lock","--hold-kp","100","--hold-kd","2",
                                     "--gripper-keyboard","--duration",".3","--ramp",".1","j1"])
        self.assertEqual(code,0,output)
        self.assertFalse(ctrl.enabled)
        self.assertEqual(ctrl.ever_enabled,{1,6})
        for axis,kp,kd in ((1,100,2),(6,5,.2)):
            self.assertTrue(any(e[0]=="mit" and e[1]==axis and e[4:6]==(kp,kd) for e in ctrl.events))

    def test_ctrl_c_disables_both_and_arm_stop_ack_does_not_delay_j6_disable(self):
        class InterruptKeyboard(Keyboard):
            calls = 0
            def poll(self):
                self.calls += 1
                if self.calls == 5:
                    raise KeyboardInterrupt()
                return CLOSE
        argv=["--enable","--gripper-keyboard","--duration",".4","--ramp",".1","j1"]
        code,ctrl,output=self.invoke(argv,keyboard=InterruptKeyboard())
        self.assertEqual(code,130,output)
        self.assertFalse(ctrl.enabled)
        code,ctrl,output=self.invoke(argv,grip_stale=True,disable_no_ack=True)
        self.assertEqual(code,2,output)
        disabled=[n for n,e in enumerate(ctrl.events) if e[0]=="disable"]
        self.assertEqual([ctrl.events[n][1] for n in disabled[:2]],[6,1])
        self.assertFalse(any(e[0]=="poll" for e in ctrl.events[disabled[0]+1:disabled[1]]))

    def test_python_matches_compiled_board_state_machine(self):
        compiler=shutil.which("gcc") or "C:/msys64/ucrt64/bin/gcc.exe"
        board=ROOT.parent/"large_arm"
        if not Path(compiler).exists() or not (board/"application/manipulator/gripper_control.c").exists():
            self.skipTest("C compiler or board source not available")
        source=r'''
#include "gripper_control.h"
#include <stdio.h>
int main(void) {
 GripperControl_t c={0};unsigned now,healthy;int action;float q,t,dt,p,kp,kd;
 while(scanf("%u %d %u %f %f %f",&now,&action,&healthy,&q,&t,&dt)==6) {
  if(action>=0){uint8_t b[6]={(uint8_t)action,0xA7,0,0,0,0xA5};GripperControl_Accept(&c,b,now);}
  GripperControl_Output(&c,now,(uint8_t)healthy,q,t,dt,&p,&kp,&kd);
  printf("%.8f %.8f %.8f %u %u %u %u\n",p,kp,kd,c.action,c.active,c.ready,c.contact_stopped);
 }return 0;
}
'''
        events=[(0,-1,1,2,0,.01),(10,OPEN,1,2,.29,.01),(20,OPEN,1,1.9,-.3,.01),
                (30,OPEN,1,1.8,0,.01),(40,CLOSE,1,1.8,.59,.02),(60,CLOSE,1,1.9,.6,.01),
                (70,CLOSE,1,2.2,0,.01),(80,HOLD,1,2.1,0,.01),(90,HOLD,1,2,0,.01),
                (100,OPEN,1,2,0,.01),(251,-1,1,1.9,0,.01),(260,RELEASE,1,1.8,0,.01),
                (500,-1,1,1,0,.01),(510,HOLD,1,.9,0,.01),(520,-1,0,.9,0,.01),
                (530,-1,1,.7,0,.01),(540,CLOSE,1,11.0,0,.01),
                (550,CLOSE,1,12.49,0,.01),(560,OPEN,1,-12.49,0,.01)]
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)
            (path/"host.c").write_text(source,encoding="utf-8")
            env=__import__('os').environ.copy()
            env['PATH']=str(Path(compiler).parent)+__import__('os').pathsep+env.get('PATH','')
            subprocess.run([compiler,"-std=c11","-Wall","-Wextra","-Werror",
                            "-I"+str(board/"application/manipulator"),str(path/"host.c"),
                            str(board/"application/manipulator/gripper_control.c"),"-lm","-o",str(path/"host.exe")],
                           env=env,check=True,capture_output=True)
            result=subprocess.run([str(path/"host.exe")],input="\n".join(" ".join(map(str,e)) for e in events),
                                  env=env,text=True,capture_output=True,check=True)
        control=GripperControl(SETTINGS)
        for event,line in zip(events,result.stdout.splitlines()):
            now,action,healthy,q,t,dt=event
            if action>=0:control.accept(action,now)
            expected=(*control.output(now,healthy,q,t,dt),control.action,int(control.active),
                      int(control.ready),int(control.contact_stopped))
            for a,b in zip(map(float,line.split()),expected):
                self.assertAlmostEqual(a,b,places=5,msg=str(event))
        self.assertEqual(len(result.stdout.splitlines()),len(events))


if __name__ == "__main__":
    unittest.main()
