"""Verify native LOCK wire fields, feedforward isolation and protected shutdown."""
import contextlib
import csv
import io
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import app
from control.gravity_controller import calculate, StopTrial, torque_step
from tests.test_pc_debug import Clock
from tests.test_teaching import TeachController, POSE


class NativeLockTests(unittest.TestCase):
    def invoke(self, argv, **options):
        clock = Clock()
        ctrl = TeachController(clock, **options)
        output = io.StringIO()
        with patch.object(time, "monotonic", clock.monotonic), patch.object(time, "sleep", clock.sleep), \
                contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
            code = app.main(argv, controller_factory=ctrl.open)
        return code, ctrl, output.getvalue()

    def setup_lock(self, *options):
        a = app.parse_args(["--mode", "lock", "--hold-kp", "120", "--hold-kd", "3", *options, "j1"])
        with contextlib.redirect_stdout(io.StringIO()):
            model,cal,_,_,configs,policy,signs = app.setup(a)
        return a, model, cal, configs, policy, signs

    def test_software_pd_not_duplicated_in_feedforward_even_when_pd_exceeds_cap(self):
        a,model,cal,configs,policy,signs = self.setup_lock("--torque-limit", "1", "--hold-ki", "0", "--hold-i-limit", "0")
        target = POSE.copy()
        target[1] += .2
        velocity = [0, .4, 0, 0, 0, 0]
        _,rows = calculate(model,cal,configs,policy,a,signs,POSE,.5,velocity,target)
        r = rows[0]
        self.assertEqual(r["mit_pos"], target[1])
        self.assertEqual(r["mit_kp"], 60)
        self.assertEqual(r["kd"], 1.5)
        self.assertAlmostEqual(r["position_nm"], 12)
        self.assertAlmostEqual(r["damping_nm"], -.6)
        self.assertEqual(r["friction_nm"], 0)
        self.assertEqual(r["candidate_nm"], r["gravity_nm"])
        self.assertAlmostEqual(abs(r["command_nm"]), 1-torque_step(configs[1]))
        self.assertAlmostEqual(r["total_est_nm"], r["command_nm"]+12-.6)
        self.assertTrue(r["limited"])
        # The motor damping estimate does not reserve or consume FF budget.
        _,same = calculate(model,cal,configs,policy,a,signs,POSE,.5,[0]*6,target)
        self.assertEqual(same[0]["command_nm"],r["command_nm"])

    def test_nonzero_start_fixed_target_and_ramp_on_native_gains(self):
        code,ctrl,output = self.invoke(["--enable","--mode","lock","--hold-kp","120","--hold-kd","3",
                                        "--duration",".4","--ramp",".1","j1"])
        self.assertEqual(code,0,output)
        self.assertEqual(ctrl.ever_enabled,{1})
        self.assertFalse(ctrl.enabled)
        commands=[e for e in ctrl.events if e[0]=="mit"]
        native=[e for e in commands if e[4]>0]
        self.assertTrue(native)
        self.assertTrue(all(e[2]==POSE[1] and e[3]==0 for e in native))
        self.assertEqual(max(e[4] for e in native),120)
        self.assertEqual(max(e[5] for e in native),3)
        self.assertTrue(any(0<e[4]<120 for e in native))
        self.assertEqual(commands[-1][4:],(0,0,0))
        self.assertIn("motor_kp=",output)
        self.assertIn("position_est=",output)
        self.assertIn("tau_ff=",output)

    def test_native_gain_overrides_rejected_before_backend_and_input_preserved(self):
        for kp,kd in ((501,3),(100,5.01),(0,3),(100,0)):
            code,ctrl,output=self.invoke(["--enable","--mode","lock","--hold-kp",str(kp),"--hold-kd",str(kd),"j1"])
            self.assertEqual(code,2,output)
            self.assertFalse(ctrl.events)
        # An oversized value on an unused LOCK axis should not break FREE.
        a,model,cal,configs,policy,signs=self.setup_lock()
        policy["joint_tuning"][1]["hold_kd"]=6
        with self.assertRaises(StopTrial):
            calculate(model,cal,configs,policy,a,signs,POSE,target_encoder=POSE)

    def test_tracking_error_stale_and_overspeed_stop_native_position_output(self):
        argv=["--enable","--mode","lock","--hold-kp","120","--hold-kd","3",
              "--duration",".4","--ramp",".1","j1"]
        for options in (dict(stale_at=.7), dict(moving={1},jump=.7,late_fault=True),
                        dict(run_speed=3.2,run_axis=1)):
            code,ctrl,output=self.invoke(argv,**options)
            self.assertEqual(code,2,output)
            self.assertFalse(ctrl.enabled)
            self.assertIn(("disable",1),ctrl.events)
            if "BRAKE LATCHED" in output:
                # Once a zero-Kp braking frame appears after native output,
                # there is no later resumption of the native position loop.
                events=[e for e in ctrl.events if e[0]=="mit"]
                saw_native=False
                saw_brake=False
                for e in events:
                    if e[4]>0:
                        self.assertFalse(saw_brake)
                        saw_native=True
                    elif saw_native and e[5]>0:
                        saw_brake=True
                        self.assertEqual(e[-1],0)

    def test_csv_matches_native_fields_and_estimate_labels(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"native.csv"
            code,_,output=self.invoke(["--enable","--mode","lock","--hold-kp","100","--hold-kd","2",
                                       "--csv",str(path),"--show-torque","--duration",".3","--ramp",".1","j1"])
            self.assertEqual(code,0,output)
            with path.open(encoding="utf-8",newline="") as f:
                rows=list(csv.DictReader(f))
            self.assertTrue(rows)
            self.assertTrue(all(None not in r and None not in r.values() for r in rows))
            steady=next(r for r in rows if float(r["j1_mit_kp"])==100)
            self.assertEqual(float(steady["j1_mit_pos_rad"]),POSE[1])
            self.assertEqual(float(steady["j1_mit_kd"]),2)
            self.assertEqual(steady["j1_native_pd"],"1")
            self.assertIn("j1_feedback_torque_nm",steady)

    def test_j5_lock_with_explicit_native_gains_does_not_require_gravity_resolution(self):
        code,ctrl,output=self.invoke(["--enable","--mode","lock","--hold-kp","10","--hold-kd",".5",
                                      "--duration",".3","--ramp",".1","j5"])
        self.assertEqual(code,0,output)
        self.assertEqual(ctrl.ever_enabled,{5})
        self.assertTrue(any(e[0]=="mit" and e[4]==10 for e in ctrl.events))


if __name__=="__main__":
    unittest.main()
