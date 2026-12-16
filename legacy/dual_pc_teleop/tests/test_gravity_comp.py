"""Commissioning controller tests: explicit event trace, never live hardware."""
from __future__ import annotations

import contextlib
import csv
import io
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "can"))
import gravity_comp as comp
from motor_config import MODEL_LIMITS
from urdf_gravity import ArmModel, load_calibration
from test_read_angle import Clock


def isolated_trial_config(directory):
    """Tests must not depend on or overwrite the operator's current tuning."""
    policy = json.loads(comp.DEFAULT_POLICY.read_text(encoding="utf-8"))
    policy.update(max_speed_rad_s=.35, brake_abort_speed_rad_s=1.0, brake_stop_speed_rad_s=.05)
    tuning = json.loads(comp.DEFAULT_TUNING.read_text(encoding="utf-8"))
    for i, limit in enumerate((.2, .5, .5, .15, .1, .02)):
        tuning["joints"][f"j{i}"].update(gravity_gain=1.0, torque_limit_nm=limit, damping_kd=0,
            torque_direction=1, friction_coulomb_nm=0.0, friction_viscous=0.0, friction_deadband_rad_s=.05,
            hold_kp=0.0, hold_kd=0.0, hold_error_limit_rad=.35)
    policy_path, tuning_path = Path(directory)/"policy.json", Path(directory)/"tuning.json"
    policy_path.write_text(json.dumps(policy), encoding="utf-8")
    tuning_path.write_text(json.dumps(tuning), encoding="utf-8")
    return policy_path, tuning_path


class Motor:
    def __init__(self, ctrl, mid, fid, model):
        self.ctrl, self.mid, self.fid, self.model = ctrl, mid, fid, model

    def get_register_f32(self, rid, timeout):
        self.ctrl.events.append(("read_f32", self.mid, rid))
        remaining = self.ctrl.register_timeouts.get(self.mid, 0)
        if remaining:
            self.ctrl.register_timeouts[self.mid] = remaining-1
            raise RuntimeError(f"get_register_f32 failed: register {rid} not received within {timeout}ms")
        return MODEL_LIMITS[self.model][rid-21] if self.mid not in self.ctrl.bad_limits else 999.0

    def get_register_u32(self, rid, timeout):
        self.ctrl.events.append(("read_u32", self.mid, rid))
        return self.ctrl.mode

    def request_feedback(self):
        self.ctrl.events.append(("query", self.mid))

    def get_state_snapshot(self):
        c = self.ctrl
        if self.mid in c.missing:
            return None
        after_enable = bool(c.ever_enabled)
        fault = self.mid in c.fault and (not c.late_fault or after_enable)
        age = .5 if self.mid in c.stale and (not c.late_fault or after_enable) else 0.001
        moving = self.mid in c.moving and (not c.late_fault or after_enable)
        pos = c.zero[self.mid]+(c.jump if moving else 0)
        state = SimpleNamespace(pos=pos, vel=1.0 if moving and not c.jump else 0,
            torq=0, t_mos=70 if self.mid in c.hot else 25, t_rotor=25,
            status_code=8 if fault else 1 if self.mid in c.enabled else 0,
            fault_code=8 if fault else 0, arbitration_id=self.fid)
        if c.comp_started and self.mid == c.run_axis and c.run_speed is not None:
            state.vel = c.run_speed
            if c.brake_steps and c.brake_decay:
                state.vel *= max(0, 1-.4*c.brake_steps)
            if c.brake_steps and c.brake_fault:
                state.status_code, state.fault_code = 8, 8
            if c.brake_steps and c.brake_stale:
                age = .5
        return SimpleNamespace(state=state, feedback_age_s=age, feedback_sequence=c.tick)

    def send_mit(self, p, v, kp, kd, tau):
        self.ctrl.events.append(("mit", self.mid, p, v, kp, kd, tau))
        if tau != 0:
            self.ctrl.comp_started = True
        if kd > 0:
            self.ctrl.brake_steps += 1
        if self.ctrl.send_error and self.mid in self.ctrl.enabled:
            raise RuntimeError("send failed")

    def enable(self):
        self.ctrl.events.append(("enable", self.mid))
        self.ctrl.ever_enabled.add(self.mid)
        if not self.ctrl.no_ack:
            self.ctrl.enabled.add(self.mid)
        if self.ctrl.enable_error:
            raise RuntimeError("partial enable failure")

    def disable(self):
        self.ctrl.events.append(("disable", self.mid))
        if self.mid in self.ctrl.disable_error:
            raise RuntimeError("disable failed")
        if not self.ctrl.disable_no_ack:
            self.ctrl.enabled.discard(self.mid)

    def close(self):
        self.ctrl.events.append(("motor_close", self.mid))


class Controller:
    def __init__(self, clock, **options):
        self.clock, self.events, self.tick = clock, [], 0
        self.zero = load_calibration()["encoder_zero_rad"]
        self.enabled = set(options.get("enabled", ()))
        self.ever_enabled = set()
        for key in ("missing", "bad_limits", "fault", "stale", "moving", "hot", "disable_error"):
            setattr(self, key, set(options.get(key, ())))
        for key in ("late_fault", "send_error", "enable_error", "no_ack", "disable_no_ack", "poll_error", "close_error", "interrupt"):
            setattr(self, key, options.get(key, False))
        self.mode, self.jump = options.get("mode", 1), options.get("jump", 0)
        self.delay = options.get("delay", 0)
        self.register_timeouts = dict(options.get("register_timeouts", {}))
        self.comp_started, self.brake_steps = False, 0
        self.run_speed, self.run_axis = options.get("run_speed"), options.get("run_axis", 4)
        self.brake_decay = options.get("brake_decay", True)
        self.brake_fault, self.brake_stale = options.get("brake_fault", False), options.get("brake_stale", False)

    def open(self, device, channel):
        self.events.append(("open", device, channel))
        return self

    def add_damiao_motor(self, mid, fid, model):
        self.events.append(("add", mid, fid, model))
        return Motor(self, mid, fid, model)

    def poll_feedback_once(self):
        self.tick += 1
        self.events.append(("poll",))
        if self.ever_enabled:
            if self.interrupt:
                self.interrupt = False
                raise KeyboardInterrupt()
            if self.poll_error:
                raise RuntimeError("poll failed")
            if self.delay:
                self.clock.now += self.delay

    def close_bus(self):
        self.events.append(("close_bus",))
        if self.close_error:
            raise RuntimeError("close bus failed")

    def close(self):
        self.events.append(("controller_close",))


class CompensationTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.policy_path, self.tuning_path = isolated_trial_config(directory.name)

    def run_comp(self, extra=(), **options):
        clock = Clock()
        ctrl = Controller(clock, **options)
        out, err = io.StringIO(), io.StringIO()
        with patch.object(comp.time, "monotonic", clock.monotonic), patch.object(comp.time, "sleep", clock.sleep), \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            result = comp.main(["--policy", str(self.policy_path), "--tuning", str(self.tuning_path),
                                "--duration", "0.3", "--ramp", "0.1", *extra], controller_factory=ctrl.open)
        return result, ctrl, out.getvalue(), err.getvalue()

    def control_events(self, ctrl):
        return [e for e in ctrl.events if e[0] in ("enable", "disable", "mit")]

    def test_default_live_preview_reads_six_never_writes_even_if_enabled(self):
        code, ctrl, out, _ = self.run_comp(["j5", "j4"], enabled=[0, 4])
        self.assertEqual(code, 0)
        self.assertEqual(self.control_events(ctrl), [])
        self.assertEqual([e[1] for e in ctrl.events if e[0] == "add"], list(range(6)))
        self.assertIn("would_send=", out)
        self.assertIn("BELOW_HALF_STEP", out)
        self.assertFalse(any(e[0] == "read_u32" for e in ctrl.events))

    def test_enable_only_selected_and_bounded_no_position_stiffness(self):
        code, ctrl, _, err = self.run_comp(["--enable", "j4"])
        self.assertEqual(code, 0, err)
        self.assertEqual([e[1] for e in ctrl.events if e[0] == "enable"], [4])
        self.assertEqual([e[1] for e in ctrl.events if e[0] == "disable"], [4])
        frames = [e for e in ctrl.events if e[0] == "mit"]
        self.assertTrue(frames)
        self.assertTrue(all(e[1] == 4 and e[2:6] == (0, 0, 0, 0) for e in frames))
        self.assertTrue(all(abs(e[-1]) <= .1 for e in frames))
        # The default large-arm J4 torque is about -0.266 N.m at zero.
        self.assertTrue(any(e[-1] < -.01 for e in frames))
        self.assertEqual(frames[-1][-1], 0)
        self.assertEqual(ctrl.enabled, set())
        self.assertLess(ctrl.events.index(("disable", 4)), ctrl.events.index(("close_bus",)))
        self.assertLess(ctrl.events.index(("close_bus",)), ctrl.events.index(("motor_close", 4)))

    def test_free_j1_uses_verified_mit_profile(self):
        args = ["--enable", "--mode", "free", "--transport", "dm-device",
                "--scale", ".3", "--speed-limit", "1", "--show-torque", "j1", "j2"]
        code, ctrl, out, err = self.run_comp(args)
        self.assertEqual(code, 0, err)
        self.assertIn("VERIFIED J1 model=10010 id=0x01 feedback=0x11 mit_profile=10010L", out)
        self.assertIn(("add", 1, 17, "10010L"), ctrl.events)
        self.assertIn(("add", 2, 18, "10010"), ctrl.events)
        self.assertEqual([e[1] for e in ctrl.events if e[0] == "enable"], [1, 2])
        self.assertTrue(all(e[1] in (1, 2) for e in self.control_events(ctrl)))

        code, ctrl, _, err = self.run_comp(args, bad_limits=[1])
        self.assertEqual(code, 2)
        self.assertIn("expected=(12.5, 25.0, 200.0)", err)
        self.assertEqual(self.control_events(ctrl), [])

    def test_multi_axis_order_and_cleanup(self):
        code, ctrl, _, err = self.run_comp(["--enable", "j4", "j3"])
        self.assertEqual(code, 0, err)
        self.assertEqual([e[1] for e in ctrl.events if e[0] == "enable"], [4, 3])
        self.assertEqual([e[1] for e in ctrl.events if e[0] == "disable"], [3, 4])
        self.assertTrue(all(e[1] in (3, 4) for e in self.control_events(ctrl)))

    def test_preflight_failures_never_control(self):
        for options in ({"enabled": [1]}, {"enabled": [4]}, {"fault": [0]}, {"stale": [3]},
                        {"missing": [2]}, {"bad_limits": [5]}, {"mode": 2}, {"moving": [0]}, {"hot": [5]}):
            with self.subTest(options=options):
                code, ctrl, _, _ = self.run_comp(["--enable", "j4"], **options)
                self.assertNotEqual(code, 0)
                self.assertEqual(self.control_events(ctrl), [])

    def test_first_register_timeout_retries_reads_before_arming(self):
        code, ctrl, out, err = self.run_comp(["--enable", "j4"], register_timeouts={0: 1})
        self.assertEqual(code, 0, err)
        self.assertIn("READ RETRY J0", err)
        self.assertIn("register_timeout=1000ms", out)
        self.assertEqual(len([e for e in ctrl.events if e[0] == "read_f32" and e[1] == 0]), 4)
        first_enable = next(i for i, e in enumerate(ctrl.events) if e[0] == "enable")
        last_limits = max(i for i, e in enumerate(ctrl.events) if e[0] == "read_f32")
        self.assertGreater(first_enable, last_limits)

    def test_persistent_register_timeout_identifies_axis_without_control(self):
        code, ctrl, out, err = self.run_comp(["--enable", "j4"], register_timeouts={0: 3})
        self.assertEqual(code, 2)
        self.assertIn("J0 model=8009 id=0x00 feedback=0x10", err)
        self.assertIn("no motors have been enabled", err)
        self.assertEqual(self.control_events(ctrl), [])
        self.assertEqual(len([e for e in ctrl.events if e[0] == "read_f32"]), 2)
        code, ctrl, out, err = self.run_comp(["--enable", "j4"], bad_limits=[0])
        self.assertEqual(code, 2)
        self.assertNotIn("READ RETRY", err)
        self.assertEqual(self.control_events(ctrl), [])

    def test_active_j5_below_resolution_blocks_before_adapter(self):
        code, ctrl, _, err = self.run_comp(["--enable", "j5"])
        self.assertNotEqual(code, 0)
        self.assertIn("below MIT resolution", err)
        self.assertEqual(ctrl.events, [])

    def test_armed_failures_disable_selected_no_other_axis(self):
        for options in ({"fault": [0], "late_fault": True}, {"stale": [2], "late_fault": True},
                        {"moving": [4], "late_fault": True}, {"send_error": True},
                        {"poll_error": True}, {"delay": .2}, {"enable_error": True}, {"no_ack": True}):
            with self.subTest(options=options):
                code, ctrl, _, _ = self.run_comp(["--enable", "j4"], **options)
                self.assertNotEqual(code, 0)
                self.assertIn(("disable", 4), ctrl.events)
                self.assertTrue(all(e[1] == 4 for e in self.control_events(ctrl)))
                self.assertEqual(ctrl.enabled, set())

    def test_interrupt_ramps_and_disables_selected(self):
        code, ctrl, _, _ = self.run_comp(["--enable", "j4"], interrupt=True)
        self.assertEqual(code, 130)
        self.assertIn(("disable", 4), ctrl.events)

    def test_selected_and_unselected_displacement_do_not_stop_trial(self):
        for axis in range(6):
            with self.subTest(axis=axis):
                code, ctrl, out, err = self.run_comp(["--enable", "j4"],
                    moving=[axis], jump=.8, late_fault=True)
                self.assertEqual(code, 0, err)
                self.assertIn("Relative travel-from-start guard: OFF", out)
                self.assertIn(("disable", 4), ctrl.events)
                self.assertTrue(all(e[1] == 4 for e in self.control_events(ctrl)))

    def test_disable_failures_report_error_and_attempt_all_axes(self):
        for options in ({"disable_error": [4]}, {"disable_no_ack": True}):
            code, ctrl, _, err = self.run_comp(["--enable", "j3", "j4"], **options)
            self.assertEqual(code, 2)
            self.assertIn(("disable", 3), ctrl.events)
            self.assertIn(("disable", 4), ctrl.events)
            self.assertIn("external power stop", err)

    def test_close_bus_failure_does_not_release_handles(self):
        code, ctrl, _, _ = self.run_comp(["--enable", "j4"], close_error=True)
        self.assertEqual(code, 2)
        self.assertIn(("disable", 4), ctrl.events)
        self.assertFalse(any(e[0] == "motor_close" for e in ctrl.events))

    def test_candidate_sign_limit_quantization_margin_and_all_six_calculated(self):
        model, calibration = ArmModel(), load_calibration()
        _, _, configs = comp.load_config()
        args = comp.parse_args(["--scale", "0.3", "j1", "j4"])
        policy = comp.load_policy(self.policy_path, self.tuning_path)
        signs = calibration["position_sign"]
        q = [0, 1, .5, 0, .2, 0]
        encoder = [z+s*a for z, s, a in zip(calibration["encoder_zero_rad"], signs, q)]
        with patch.object(model, "evaluate", wraps=model.evaluate) as calculate:
            _, rows = comp.calculate(model, calibration, configs, policy, args, signs, encoder)
        self.assertEqual(calculate.call_count, 1)
        expected = model.evaluate(q)["hold_torque"]
        for row in rows:
            i = row["axis"]
            self.assertAlmostEqual(row["candidate_nm"], expected[i]*signs[i]*.3)
            self.assertLessEqual(abs(row["command_nm"])+comp.torque_step(configs[i]), policy["torque_cap_nm"][i]+1e-12)
        self.assertTrue(rows[0]["limited"])

    def test_inversion_changes_torque_only_not_position_calibration(self):
        code, ctrl, out, _ = self.run_comp(["--invert", "j4", "j4"])
        self.assertEqual(code, 0)
        self.assertIn("candidate_sign=-1", out)
        self.assertEqual(self.control_events(ctrl), [])

    def test_j3_correction_propagates_to_pose_and_motor_candidate_by_virtual_work(self):
        model, calibration = ArmModel(), load_calibration()
        _, _, configs = comp.load_config()
        policy = comp.load_policy(self.policy_path, self.tuning_path)
        args = comp.parse_args(["--scale", "0.1", "j3", "j4"])
        with contextlib.redirect_stdout(io.StringIO()):
            signs = comp.prepare(args, model, calibration, configs, policy)
        self.assertEqual(signs[3], -1)
        enc = calibration["encoder_zero_rad"].copy()
        enc[1] += .2
        enc[2] -= .5
        enc[3] += .3
        enc[4] += .4
        q, rows = comp.calculate(model, calibration, configs, policy, args, signs, enc)
        self.assertAlmostEqual(q[3], -.3)
        for row in rows:
            i = row["axis"]
            plus, minus = enc.copy(), enc.copy()
            plus[i] += 1e-6
            minus[i] -= 1e-6
            motor_coordinate_gradient = (model.potential(comp.encoder_to_q(plus, calibration))-
                                         model.potential(comp.encoder_to_q(minus, calibration)))/2e-6
            self.assertAlmostEqual(row["candidate_nm"], .1*motor_coordinate_gradient, delta=1e-8)
        self.assertIsNone(calibration["torque_sign"])

    def test_bad_arguments_no_hardware(self):
        for extra in (["--enable", "--zero", "j4"], ["j6"], ["j4", "J4"],
                      ["--invert", "j3", "j4"], ["--hz", "1", "j4"], ["--enable", "--scale", "0", "j4"]):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                comp.main(extra, controller_factory=lambda *a: self.fail("adapter opened"))

    def test_scale_and_duration_no_longer_have_old_ceilings(self):
        for extra in (["--scale", "1", "j4"], ["--scale", "3", "j4"], ["--duration", "11", "j4"]):
            code, _, _, err = self.run_comp(extra)
            self.assertEqual(code, 0, err)
        code, ctrl, _, err = self.run_comp(["--enable", "--scale", "2", "j4"])
        self.assertEqual(code, 0, err)
        self.assertTrue(all(abs(e[-1]) <= .1 for e in ctrl.events if e[0] == "mit"))

    def test_zero_duration_runs_until_interrupt_and_cleans_up(self):
        code, ctrl, _, _ = self.run_comp(["--enable", "--duration", "0", "j4"], interrupt=True)
        self.assertEqual(code, 130)
        self.assertIn(("disable", 4), ctrl.events)

    def test_overspeed_latches_d_only_pvt_zero_and_no_gravity_resume(self):
        for velocity, axis in ((.5, 4), (-.5, 4), (.5, 3)):
            with self.subTest(velocity=velocity, axis=axis), tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp) / "brake.csv"
                code, ctrl, out, err = self.run_comp(["--enable", "--csv", str(path), f"j{axis}"],
                                                     run_speed=velocity, run_axis=axis)
                self.assertEqual(code, 2, err)
                self.assertIn("BRAKE LATCHED", out)
                self.assertIn("low speed confirmed", out)
                frames = [e for e in ctrl.events if e[0] == "mit"]
                first_brake = next(i for i, e in enumerate(frames) if e[5] > 0)
                self.assertTrue(all(e[1] == axis for e in frames))
                for frame in frames[first_brake:]:
                    self.assertEqual(frame[2:5], (0, 0, 0))
                    self.assertEqual(frame[-1], 0)
                    self.assertGreater(frame[5], 0)
                    # D force opposes raw motor velocity regardless of mapped sign.
                    self.assertLessEqual((-frame[5]*velocity)*velocity, 0)
                self.assertIn(("disable", axis), ctrl.events)
                self.assertFalse(ctrl.enabled)
                with path.open(newline="") as handle:
                    rows = list(csv.DictReader(handle))
                times = [float(row["time_s"]) for row in rows]
                self.assertEqual(times, sorted(times))
                braking = [row for row in rows if row["phase"] == "brake"]
                self.assertTrue(braking)
                self.assertTrue(all(float(row[f"j{axis}_command_arg_nm"]) == 0 and
                                    float(row[f"j{axis}_candidate_nm"]) == 0 and
                                    float(row[f"j{axis}_kd_arg"]) > 0 for row in braking))

    def test_braking_timeout_fault_stale_and_hard_speed_never_resume_gravity(self):
        for options in ({"brake_decay": False}, {"brake_fault": True}, {"brake_stale": True}, {"run_speed": 1.1}):
            settings = dict(run_speed=.5)
            settings.update(options)
            code, ctrl, out, err = self.run_comp(["--enable", "j4"], **settings)
            self.assertEqual(code, 2)
            self.assertIn(("disable", 4), ctrl.events)
            self.assertTrue(all(e[1] == 4 for e in self.control_events(ctrl)))
            if settings["run_speed"] >= 1:
                self.assertNotIn("BRAKE LATCHED", out)
                self.assertFalse(any(e[0] == "mit" and e[5] > 0 for e in ctrl.events))
            elif options.get("brake_decay") is False:
                self.assertIn("braking timeout", err)

    def test_preview_overspeed_never_activates_d(self):
        code, ctrl, out, _ = self.run_comp(["j4"], moving=[4])
        self.assertNotEqual(code, 0)
        self.assertEqual(self.control_events(ctrl), [])
        self.assertNotIn("BRAKE LATCHED", out)

    def test_applied_d_gain_bounds_d_term_in_monitored_envelope(self):
        configs = comp.load_config()[2][:6]
        policy = comp.load_policy(self.policy_path, self.tuning_path)
        for config in configs:
            gain = comp.brake_gain(config, policy, 5)
            velocity_bound = policy["brake_abort_speed_rad_s"] + config.mapping_limits[1]/4095
            self.assertGreaterEqual(gain, 0)
            self.assertLessEqual(gain, 5)
            quantization_bound = (gain+comp.MIT_KD_STEP)*velocity_bound+comp.torque_step(config)
            self.assertLessEqual(quantization_bound, policy["torque_cap_nm"][config.axis]+1e-12)

    def test_multiaxis_braking_never_controls_unselected_motors(self):
        code, ctrl, out, err = self.run_comp(["--enable", "j4", "j3"], run_speed=.5)
        self.assertEqual(code, 2, err)
        self.assertIn("BRAKE LATCHED", out)
        frames = [e for e in ctrl.events if e[0] == "mit" and e[5] > 0]
        self.assertEqual({e[1] for e in frames}, {3, 4})
        self.assertTrue(all(e[2:5] == (0, 0, 0) and e[-1] == 0 for e in frames))
        self.assertTrue(all(e[1] in (3, 4) for e in self.control_events(ctrl)))

    def test_overspeed_during_ramp_down_also_brakes_without_restarting(self):
        original = comp.Trial.stop

        def overspeed_on_shutdown(trial, normal):
            trial.ctrl.run_speed, trial.ctrl.run_axis = .5, 4
            return original(trial, normal)

        with patch.object(comp.Trial, "stop", overspeed_on_shutdown):
            code, ctrl, out, err = self.run_comp(["--enable", "j4"])
        self.assertEqual(code, 2)
        self.assertIn("BRAKE LATCHED", out)
        self.assertIn("Ramp down overspeed", err)
        frames = [e for e in ctrl.events if e[0] == "mit"]
        index = next(i for i, e in enumerate(frames) if e[5] > 0)
        self.assertTrue(all(e[-1] == 0 for e in frames[index:]))
        self.assertIn(("disable", 4), ctrl.events)

    def test_speed_limit_and_d_gain_validation(self):
        for extra in (["--brake-kd", "6", "j4"], ["--brake-kd", "nan", "j4"]):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                comp.main(extra, controller_factory=lambda *a: self.fail("hardware opened"))
        code, ctrl, _, err = self.run_comp(["--speed-limit", "3.1", "j4"])
        self.assertEqual(code, 2)
        self.assertIn("--speed-limit", err)
        self.assertEqual(ctrl.events, [])
        code, ctrl, out, err = self.run_comp(["--enable", "--speed-limit", ".6", "j4"], run_speed=.5)
        self.assertEqual(code, 0, err)
        self.assertNotIn("BRAKE LATCHED", out)

    def test_one_rad_speed_limit_brakes_above_one_and_exits_at_two(self):
        code, ctrl, out, err = self.run_comp(["--enable", "--speed-limit", "1", "j4"], run_speed=.8)
        self.assertEqual(code, 0, err)
        self.assertNotIn("BRAKE LATCHED", out)
        code, ctrl, out, err = self.run_comp(["--enable", "--speed-limit", "1", "j4"], run_speed=1.1)
        self.assertEqual(code, 2)
        self.assertIn("BRAKE LATCHED", out)
        self.assertIn("low speed confirmed", out)
        policy = comp.load_policy(self.policy_path, self.tuning_path)
        policy["brake_abort_speed_rad_s"] = 2.0
        config = comp.load_config()[2][4]
        for frame in [e for e in ctrl.events if e[0] == "mit" and e[5] > 0]:
            self.assertEqual(frame[2:5], (0, 0, 0))
            self.assertEqual(frame[-1], 0)
            bound = (frame[5]+comp.MIT_KD_STEP)*(2+config.mapping_limits[1]/4095)+comp.torque_step(config)
            self.assertLessEqual(bound, policy["torque_cap_nm"][4])
        code, ctrl, out, err = self.run_comp(["--enable", "--speed-limit", "1", "j4"], run_speed=2.0)
        self.assertEqual(code, 2)
        self.assertNotIn("BRAKE LATCHED", out)
        self.assertIn(("disable", 4), ctrl.events)

    def test_three_rad_speed_limit_brakes_above_three_and_exits_at_six(self):
        code, ctrl, out, err = self.run_comp(["--enable", "--speed-limit", "3", "j4"], run_speed=2.8)
        self.assertEqual(code, 0, err)
        self.assertNotIn("BRAKE LATCHED", out)
        code, ctrl, out, err = self.run_comp(["--enable", "--speed-limit", "3", "j4"], run_speed=3.1)
        self.assertEqual(code, 2)
        self.assertIn("BRAKE LATCHED", out)
        self.assertIn("low speed confirmed", out)
        config = comp.load_config()[2][4]
        policy = comp.load_policy(self.policy_path, self.tuning_path)
        frames = [e for e in ctrl.events if e[0] == "mit" and e[5] > 0]
        self.assertTrue(frames)
        for frame in frames:
            self.assertEqual(frame[2:5], (0, 0, 0))
            self.assertEqual(frame[-1], 0)
            bound = (frame[5]+comp.MIT_KD_STEP)*(6+config.mapping_limits[1]/4095)+comp.torque_step(config)
            self.assertLessEqual(bound, policy["torque_cap_nm"][4])
        code, ctrl, out, err = self.run_comp(["--enable", "--speed-limit", "3", "j4"], run_speed=6.0)
        self.assertEqual(code, 2)
        self.assertNotIn("BRAKE LATCHED", out)
        self.assertIn(("disable", 4), ctrl.events)

    def test_offline_no_backend_and_no_control(self):
        with contextlib.redirect_stdout(io.StringIO()), patch.object(comp, "backend_factory", side_effect=AssertionError("native import")):
            self.assertEqual(comp.main(["--zero", "j4", "j5"]), 0)

    def test_expired_computation_never_sends_nonzero_command(self):
        original = comp.calculate

        def delayed(*args, **kwargs):
            result = original(*args, **kwargs)
            comp.time.sleep(.3)
            return result

        with patch.object(comp, "calculate", side_effect=delayed):
            code, ctrl, _, err = self.run_comp(["--enable", "j4"])
        self.assertEqual(code, 2)
        self.assertIn("deadline expired", err)
        self.assertIn(("disable", 4), ctrl.events)
        self.assertTrue(all(e[-1] == 0 for e in ctrl.events if e[0] == "mit"))

    def test_old_disabled_snapshot_not_accepted_as_disable_ack(self):
        class FrozenSequenceMotor(Motor):
            def get_state_snapshot(self):
                sample = super().get_state_snapshot()
                if self.mid in self.ctrl.ever_enabled and self.mid not in self.ctrl.enabled:
                    sample.feedback_sequence = 0
                return sample

        clock = Clock()
        ctrl = Controller(clock)
        ctrl.add_damiao_motor = lambda mid, fid, model: FrozenSequenceMotor(ctrl, mid, fid, model)
        with patch.object(comp.time, "monotonic", clock.monotonic), patch.object(comp.time, "sleep", clock.sleep), \
                contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
            result = comp.main(["--enable", "--duration", "0.3", "--ramp", "0.1", "j4"], controller_factory=ctrl.open)
        self.assertEqual(result, 2)
        self.assertIn("disabled state not confirmed", err.getvalue())

    def test_csv_selected_candidates_and_sent_flag(self):
        with tempfile.TemporaryDirectory() as tmp:
            for enabled in (False, True):
                path = Path(tmp) / f"trial-{enabled}.csv"
                code, ctrl, _, err = self.run_comp(["--csv", str(path), *(["--enable"] if enabled else []), "j4"])
                self.assertEqual(code, 0, err)
                with path.open(newline="") as handle:
                    reader = csv.DictReader(handle)
                    rows = list(reader)
                    self.assertNotIn("j5_model_nm", reader.fieldnames)
                self.assertTrue(rows)
                self.assertTrue(all(row["j4_sent"] == str(int(enabled)) for row in rows))
                self.assertTrue(all(abs(float(row["j4_command_arg_nm"])) <= .1 for row in rows))
                if enabled:
                    commands = [abs(float(row["j4_command_arg_nm"])) for row in rows]
                    self.assertLess(commands[0], max(commands))
                else:
                    self.assertEqual(self.control_events(ctrl), [])


if __name__ == "__main__":
    unittest.main()
