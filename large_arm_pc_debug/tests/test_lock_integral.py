"""Bounded integral trim: numerical anti-windup and real trial wire/CSV checks."""
import contextlib
import csv
import io
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

import app
from control.gravity_controller import StopTrial, load_tuning
from control.lock_integral import LockIntegral
from tests.test_pc_debug import Clock, ROOT
from tests.test_teaching import TeachController, TeachMotor


def record(**overrides):
    return dict(hold_ki=.5,hold_i_limit_nm=.5,hold_i_zone_rad=.1,
                hold_i_deadband_rad=.001,**overrides)


class DriftMotor(TeachMotor):
    def enable(self):
        super().enable()
        if self.mid==1:
            self.ctrl.zero[1]-=.02  # Fixed small load deflection after target capture.


class DriftController(TeachController):
    def __init__(self,clock,**kwargs):
        super().__init__(clock,follow=False,**kwargs)
    def add_damiao_motor(self,mid,fid,model):
        self.events.append(("add",mid,fid,model))
        return DriftMotor(self,mid,fid,model)


class LockIntegralTests(unittest.TestCase):
    def unit_run(self,hz,seconds,error=.02):
        integral=LockIntegral()
        r=record()
        for n in range(int(hz*seconds)+1):
            integral.begin_cycle(n/hz,[n]*6,.12,True)
            integral.step(1,error,r,2,30,1)
        return integral

    def invoke(self,argv,**options):
        clock=Clock()
        ctrl=DriftController(clock,**options)
        output=io.StringIO()
        with patch.object(time,"monotonic",clock.monotonic),patch.object(time,"sleep",clock.sleep), \
                contextlib.redirect_stdout(output),contextlib.redirect_stderr(output):
            code=app.main(argv,controller_factory=ctrl.open)
        return code,ctrl,output.getvalue()

    def test_rate_independent_small_integral_and_limit(self):
        a,b=self.unit_run(50,10),self.unit_run(100,10)
        self.assertAlmostEqual(a.torque[1],.1)
        self.assertAlmostEqual(a.torque[1],b.torque[1])
        self.assertAlmostEqual(self.unit_run(50,100).torque[1],.5)
        self.assertAlmostEqual(self.unit_run(50,100,error=-.02).torque[1],-.5)

    def test_ramp_deadband_zone_cached_feedback_and_preview_freeze(self):
        integral=self.unit_run(50,1)
        r=record()
        previous=integral.torque[1]
        # Each of these calls must preserve learned I without accumulating.
        for n,(error,factor,active,seq) in enumerate(((.02,.5,True,51),(.0001,1,True,52),
                  (.3,1,True,53),(.02,1,True,53),(.02,1,False,54)),start=51):
            integral.begin_cycle(n/50,[seq]*6,.12,active)
            torque,frozen=integral.step(1,error,r,2,30,factor)
            self.assertEqual(integral.torque[1],previous)
            self.assertAlmostEqual(torque,previous*factor)
            self.assertTrue(frozen)
        integral.reset()
        self.assertEqual(integral.torque,[0]*6)
        self.assertIsNone(integral.last_time)

    def test_feedforward_saturation_freezes_and_opposite_error_unwinds(self):
        integral=LockIntegral()
        r=record()
        integral.torque[1]=.2
        integral.begin_cycle(0,[0]*6,.12,True)
        integral.begin_cycle(.02,[1]*6,.12,True)
        torque,frozen=integral.step(1,.02,r,31,30,1)
        self.assertEqual(torque,.2)
        self.assertTrue(frozen)
        integral.begin_cycle(.04,[2]*6,.12,True)
        torque,frozen=integral.step(1,-.02,r,31,30,1)
        self.assertLess(torque,.2)
        self.assertFalse(frozen)
        integral.torque[1]=-.2
        integral.begin_cycle(.06,[3]*6,.12,True)
        self.assertEqual(integral.step(1,-.02,r,-31,30,1)[0],-.2)
        # Large opposite error may remove stored trim but cannot charge reverse I outside zone.
        integral.torque[1]=.001
        integral.begin_cycle(.08,[4]*6,.12,True)
        self.assertEqual(integral.step(1,-.5,r,0,30,1)[0],0)

    def test_timing_guard_and_zero_ki(self):
        integral=self.unit_run(50,1)
        r=record();r["hold_ki"]=0
        self.assertEqual(integral.step(1,.02,r,0,30,1)[0],0)
        self.assertEqual(integral.torque[1],0)
        with self.assertRaises(StopTrial):
            integral.begin_cycle(2,[101]*6,.12,True)

    def test_actual_lock_adds_i_only_to_tau_and_ramps_out_without_accumulating(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"lock.csv"
            code,ctrl,output=self.invoke(["--enable","--mode","lock","--duration","3","--ramp",".1",
                "--hold-kp","100","--hold-kd","2","--hold-ki",".5","--hold-i-limit",".5",
                "--csv",str(path),"j1"])
            self.assertEqual(code,0,output)
            self.assertFalse(ctrl.enabled)
            with path.open(encoding="utf-8",newline="") as f:
                rows=list(csv.DictReader(f))
            enabled=[r for r in rows if r['phase']=='enabled']
            ramp=[r for r in rows if r['phase']=='ramp_down']
            values=[float(r['j1_integral_nm']) for r in enabled]
            self.assertGreater(values[-1],.02)
            self.assertLess(values[-1],.04)
            self.assertTrue(all(a<=b for a,b in zip(values,values[1:])))
            for row in enabled:
                self.assertAlmostEqual(float(row['j1_candidate_nm']),
                    float(row['j1_gravity_nm'])+float(row['j1_integral_nm']))
                self.assertLessEqual(float(row['j1_integral_nm']),.5)
            self.assertTrue(all(float(r['j1_integral_nm'])<=values[-1]+1e-9 for r in ramp))
            self.assertEqual(float(ramp[-1]['j1_integral_nm']),0)
            commands=[e for e in ctrl.events if e[0]=='mit']
            self.assertEqual(commands[-1][4:],(0,0,0))
            self.assertIn('integral=',output)

    def test_free_and_disabled_ki_do_not_add_integral(self):
        for args in (["--mode","free"],["--mode","lock","--hold-ki","0"]):
            with tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/"trial.csv"
                code,_,output=self.invoke(["--enable",*args,"--duration",".3","--ramp",".1",
                                          "--csv",str(path),"j1"])
                self.assertEqual(code,0,output)
                with path.open(encoding="utf-8",newline="") as f:
                    self.assertTrue(all(float(r['j1_integral_nm'])==0 for r in csv.DictReader(f)))

    def test_rejects_invalid_config_and_wrong_cli_mode_before_bus_access(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"tuning.json"
            original=json.loads((ROOT/'config/gravity_tuning_empty.json').read_text(encoding='utf-8'))
            for key,value in (("hold_ki",-1),("hold_ki",float('nan')),("hold_i_limit_nm",0),
                              ("hold_i_deadband_rad",.2),("hold_i_zone_rad",1)):
                data=json.loads(json.dumps(original));data['joints']['j1']['hold_ki']=.5
                data['joints']['j1'][key]=value
                path.write_text(json.dumps(data),encoding='utf-8')
                with self.assertRaises(ValueError):load_tuning(path)
        for flags in (["--hold-ki",".1"],["--hold-i-limit",".1"]):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                app.parse_args(flags)
        code,ctrl,output=self.invoke(["--enable","--mode","lock","--hold-i-limit","100","j1"])
        self.assertEqual(code,2,output)
        self.assertFalse(ctrl.events)

    def test_exit_always_resets_integral_state(self):
        # Run the real stop path with learned I; inspect the same state object after cleanup.
        from control.control_loop import Trial
        stop=Trial.stop
        after=[]
        def capture(owner,normal):
            result=stop(owner,normal)
            after.append(owner.lock_integral.torque.copy())
            return result
        with patch.object(Trial,'stop',capture):
            for options in ({},dict(stale_at=.7)):
                code,ctrl,output=self.invoke(["--enable","--mode","lock","--hold-ki",".5","--duration","1","--ramp",".1","j1"],**options)
                self.assertEqual(code,2 if options else 0,output)
                self.assertFalse(ctrl.enabled)
        self.assertEqual(after,[[0]*6,[0]*6])

    def test_load_test_ki_only_on_j1_j2_and_old_tuning_keeps_integral_off(self):
        for payload in ('empty','2kg'):
            data=load_tuning(ROOT/f'config/gravity_tuning_{payload}.json')
            self.assertEqual([r['hold_ki'] for r in data], [0,.5,.5,0,0,0])
            self.assertEqual([r['hold_i_limit_nm'] for r in data[1:3]], [10,10])
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'legacy.json'
            data=json.loads((ROOT/'config/gravity_tuning_empty.json').read_text(encoding='utf-8'))
            for r in data['joints'].values():
                for k in ('hold_ki','hold_i_limit_nm','hold_i_zone_rad','hold_i_deadband_rad'):
                    r.pop(k)
            path.write_text(json.dumps(data),encoding='utf-8')
            self.assertTrue(all(r['hold_ki']==0 for r in load_tuning(path)))


if __name__=='__main__':
    unittest.main()
