"""Per-axis tuning integration: combined output caps and motor-coordinate damping."""
import contextlib
import csv
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "can"))
import gravity_comp as comp
from test_gravity_comp import Controller, isolated_trial_config
from test_read_angle import Clock
from urdf_gravity import ArmModel, load_calibration


class TuningTests(unittest.TestCase):
    def setUp(self):
        self.model = ArmModel()
        self.calibration = load_calibration()
        self.configs = comp.load_config()[2][:6]
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.policy_path, self.tuning_path = isolated_trial_config(directory.name)
        self.data = json.loads(self.tuning_path.read_text(encoding="utf-8"))

    def policy(self, data=None):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "tuning.json"
            path.write_text(json.dumps(self.data if data is None else data), encoding="utf-8")
            return comp.load_policy(self.policy_path, path)

    def prepare(self, args, policy):
        with contextlib.redirect_stdout(io.StringIO()):
            return comp.prepare(args, self.model, self.calibration, self.configs, policy)

    def run_live(self, path, extra=(), **options):
        clock = Clock()
        ctrl = Controller(clock, **options)
        out, err = io.StringIO(), io.StringIO()
        with patch.object(comp.time, "monotonic", clock.monotonic), patch.object(comp.time, "sleep", clock.sleep), \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = comp.main(["--policy", str(self.policy_path), "--duration", "0.3", "--ramp", "0.1", "--tuning", str(path), *extra],
                             controller_factory=ctrl.open)
        return code, ctrl, out.getvalue(), err.getvalue()

    def test_defaults_preserve_previous_output_and_caps(self):
        policy = self.policy()
        self.assertEqual(policy["torque_cap_nm"], [.2, .5, .5, .15, .1, .02])
        args = comp.parse_args(["--scale", "1", "j1", "j2", "j3", "j4"])
        signs = self.prepare(args, policy)
        enc = [-.5632, .7662, 1.5928, -2.2569, .7326, 4.5862]
        q, rows = comp.calculate(self.model, self.calibration, self.configs, policy, args, signs, enc)
        model = self.model.evaluate(q)["hold_torque"]
        for row in rows:
            axis = row["axis"]
            old_candidate = model[axis]*self.calibration["position_sign"][axis]
            usable = policy["torque_cap_nm"][axis]-comp.torque_step(self.configs[axis])
            self.assertEqual(row["candidate_nm"], old_candidate)
            self.assertEqual(row["command_nm"], max(-usable, min(usable, old_candidate)))
            self.assertEqual(row["damping_nm"], 0)

    def test_per_joint_gain_cap_and_direction_change_only_intended_outputs(self):
        baseline = self.policy()
        args = comp.parse_args(["--scale", "0.5", "j1", "j2", "j4"])
        self.data["joints"]["j1"].update(gravity_gain=.8, torque_limit_nm=2.0, torque_direction=-1)
        policy = self.policy()
        signs = self.prepare(args, policy)
        enc = self.calibration["encoder_zero_rad"]
        q, rows = comp.calculate(self.model, self.calibration, self.configs, policy, args, signs, enc)
        old_q, old_rows = comp.calculate(self.model, self.calibration, self.configs, baseline, args,
                                        self.prepare(args, baseline), enc)
        self.assertEqual(q, old_q)
        self.assertEqual(rows[0]["effective_gain"], .4)
        self.assertEqual(rows[0]["candidate_sign"], 1)  # calibration -1 times correction -1
        self.assertAlmostEqual(rows[0]["gravity_nm"], -.8*old_rows[0]["gravity_nm"])
        self.assertFalse(rows[0]["limited"])
        self.assertEqual(rows[1:], old_rows[1:])
        self.assertIsNone(self.calibration["torque_sign"])

    def test_command_line_scales_override_global_per_joint_and_are_logged(self):
        args = comp.parse_args(["--scale", "1", "--scale-j1", ".6", "--scale-j4", ".8",
                                "j1", "j2", "j4"])
        self.assertEqual(args.axis_scales, [1, .6, 1, 1, .8, 1])
        policy = self.policy()
        signs = self.prepare(args, policy)
        enc = self.calibration["encoder_zero_rad"]
        _, rows = comp.calculate(self.model, self.calibration, self.configs, policy, args, signs, enc)
        self.assertEqual([row["axis"] for row in rows], [1, 2, 4])
        self.assertEqual([row["scale"] for row in rows], [.6, 1, .8])
        for row in rows:
            expected_gain = row["scale"]*policy["joint_tuning"][row["axis"]]["gravity_gain"]
            self.assertEqual(row["effective_gain"], expected_gain)
            self.assertAlmostEqual(row["gravity_nm"], row["model_nm"]*row["candidate_sign"]*expected_gain)

    def test_free_enable_rejects_zero_scale_only_when_all_selected_scales_are_zero(self):
        for arguments, should_fail in ((["--enable", "--scale", "0", "--scale-j4", ".1", "j4"], False),
                                       (["--enable", "--scale", "0", "j4"], True)):
            if should_fail:
                with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    comp.parse_args(arguments)
            else:
                self.assertEqual(comp.parse_args(arguments).axis_scales[4], .1)

    def test_software_damping_opposes_raw_velocity_and_total_is_capped(self):
        self.data["joints"]["j3"].update(gravity_gain=0, damping_kd=.4)
        self.data["joints"]["j4"].update(damping_kd=10)
        policy = self.policy()
        args = comp.parse_args(["--scale", "2", "--invert", "j3", "j3", "j4"])
        signs = self.prepare(args, policy)
        for velocity in (-.2, .2):
            vel = [0, 0, 0, velocity, velocity, 0]
            _, rows = comp.calculate(self.model, self.calibration, self.configs, policy, args, signs,
                                    self.calibration["encoder_zero_rad"], .5, vel)
            self.assertEqual(rows[0]["gravity_nm"], 0)
            self.assertAlmostEqual(rows[0]["damping_nm"], -.4*velocity*.5)
            self.assertLess(rows[0]["command_nm"]*velocity, 0)
            for row in rows:
                axis = row["axis"]
                self.assertAlmostEqual(row["candidate_nm"], row["gravity_nm"]+row["damping_nm"])
                self.assertLessEqual(abs(row["command_nm"])+comp.torque_step(self.configs[axis]),
                                     policy["torque_cap_nm"][axis]+1e-12)
            self.assertTrue(rows[1]["limited"])
        zero_args = comp.parse_args(["--scale", "0", "j3"])
        _, rows = comp.calculate(self.model, self.calibration, self.configs, policy, zero_args,
                                self.prepare(zero_args, policy), self.calibration["encoder_zero_rad"],
                                velocities=[0, 0, 0, .2, 0, 0])
        self.assertAlmostEqual(rows[0]["damping_nm"], -.08)  # global scale changes gravity only

    def test_live_damping_is_a_capped_tau_field_not_native_kd_and_logs_terms(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, csv_path = Path(tmp)/"tuning.json", Path(tmp)/"new.csv"
            self.data["joints"]["j4"]["damping_kd"] = 3
            path.write_text(json.dumps(self.data), encoding="utf-8")
            code, ctrl, out, err = self.run_live(path, ["--enable", "--scale", "1", "--scale-j4", ".7",
                                                       "--csv", str(csv_path), "j4"], run_speed=.2)
            self.assertEqual(code, 0, err)
            self.assertIn("scale=0.7 gravity_gain=1 effective_gain=0.7 damping_kd=3", out)
            frames = [e for e in ctrl.events if e[0] == "mit"]
            self.assertTrue(all(e[1] == 4 and e[2:6] == (0, 0, 0, 0) for e in frames))
            self.assertTrue(all(abs(e[-1]) <= .1 for e in frames))
            self.assertEqual(frames[-1][-1], 0)
            with csv_path.open(newline="") as handle:
                rows = list(csv.DictReader(handle))
            active = [r for r in rows if r["phase"] == "enabled" and float(r["j4_velocity_rad_s"]) > 0]
            self.assertTrue(active)
            for row in active:
                self.assertEqual(float(row["j4_scale"]), .7)
                self.assertEqual(float(row["j4_effective_gain"]), .7)
                self.assertLess(float(row["j4_damping_nm"]), 0)
                self.assertEqual(float(row["j4_kd_arg"]), 0)
                self.assertAlmostEqual(float(row["j4_candidate_nm"]),
                    float(row["j4_gravity_nm"])+float(row["j4_damping_nm"]))
                self.assertLessEqual(abs(float(row["j4_command_arg_nm"])), .1)
            self.assertTrue(any(r["phase"] == "ramp_down" for r in rows))

    def test_tuning_snapshot_only_changes_after_restart(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"tuning.json"
            path.write_text(json.dumps(self.data), encoding="utf-8")
            old = comp.load_policy(self.policy_path, path)
            self.data["joints"]["j4"]["gravity_gain"] = .7
            path.write_text(json.dumps(self.data), encoding="utf-8")
            self.assertEqual(old["joint_tuning"][4]["gravity_gain"], 1)
            self.assertEqual(comp.load_policy(self.policy_path, path)["joint_tuning"][4]["gravity_gain"], .7)

    def test_invalid_tuning_and_out_of_range_cap_refused_before_adapter(self):
        cases = [dict(gravity_gain=-1), dict(damping_kd=-.1), dict(torque_direction=0),
                 dict(gravity_gain=True), dict(damping_kd=".2"), dict(torque_limit_nm=0),
                 dict(gravity_gain=float("nan")), dict(damping_kd=float("inf")),
                 dict(torque_limit_nm=30), dict(torque_limit_nm=.001), dict(gravity_gian=1)]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"bad.json"
            for update in cases:
                data = json.loads(self.tuning_path.read_text(encoding="utf-8"))
                data["joints"]["j4"].update(update)
                path.write_text(json.dumps(data), encoding="utf-8")
                code, ctrl, _, _ = self.run_live(path, ["--enable", "j4"])
                self.assertNotEqual(code, 0, update)
                self.assertEqual(ctrl.events, [], update)
            del data["joints"]["j0"]
            path.write_text(json.dumps(data), encoding="utf-8")
            code, ctrl, _, _ = self.run_live(path, ["j4"])
            self.assertNotEqual(code, 0)
            self.assertEqual(ctrl.events, [])

    def test_j5_resolution_check_uses_per_axis_gain(self):
        self.data["joints"]["j5"]["gravity_gain"] = .01
        policy = self.policy()
        args = comp.parse_args(["--enable", "--scale", "1", "j5"])
        with self.assertRaisesRegex(ValueError, "below MIT resolution"):
            self.prepare(args, policy)
        self.data["joints"]["j5"]["gravity_gain"] = 20
        self.prepare(args, self.policy())

    def test_damping_limits_follow_tuned_cap_and_brake_ignores_normal_gain(self):
        self.data["joints"]["j4"].update(torque_limit_nm=.3, damping_kd=5, gravity_gain=.2,
                                         torque_direction=-1)
        policy = self.policy()
        config = self.configs[4]
        gain = comp.brake_gain(config, policy, 5)
        velocity_bound = policy["brake_abort_speed_rad_s"]+config.mapping_limits[1]/4095
        self.assertLessEqual((gain+comp.MIT_KD_STEP)*velocity_bound+comp.torque_step(config), .3)
        with tempfile.TemporaryDirectory() as tmp:
            path, csv_path = Path(tmp)/"tuning.json", Path(tmp)/"brake.csv"
            path.write_text(json.dumps(self.data), encoding="utf-8")
            code, ctrl, out, err = self.run_live(path, ["--enable", "--csv", str(csv_path), "j4"], run_speed=.5)
            self.assertEqual(code, 2, err)
            self.assertIn("BRAKE LATCHED", out)
            with csv_path.open(newline="") as handle:
                rows = [r for r in csv.DictReader(handle) if r["phase"] == "brake"]
            self.assertTrue(rows)
            self.assertTrue(all(float(r["j4_gravity_nm"]) == 0 and float(r["j4_command_arg_nm"]) == 0
                                and float(r["j4_kd_arg"]) > 0 for r in rows))
            self.assertTrue(all(e[1] == 4 for e in ctrl.events if e[0] in ("enable", "mit", "disable")))

    def test_friction_deadband_smooth_onset_and_reversal(self):
        record = dict(friction_coulomb_nm=.04, friction_viscous=.1, friction_deadband_rad_s=.05)
        for velocity in (0, .001, -.001, .05, -.05):
            self.assertEqual(comp.friction_torque(velocity, record), 0)
        for velocity, expected in ((.075, .0225), (.1, .045), (.2, .055)):
            self.assertAlmostEqual(comp.friction_torque(velocity, record), expected)
            self.assertAlmostEqual(comp.friction_torque(-velocity, record), -expected)
        self.assertLess(comp.friction_torque(.05000001, record), 1e-7)

    def test_friction_is_independent_of_gravity_scale_and_direction_but_ramped_and_capped(self):
        self.data["joints"]["j4"].update(gravity_gain=0, torque_direction=-1, damping_kd=.2,
            friction_coulomb_nm=.3, friction_viscous=.1, friction_deadband_rad_s=.05)
        policy = self.policy()
        args = comp.parse_args(["--scale", "0", "--invert", "j4", "j4"])
        signs = self.prepare(args, policy)
        for velocity in (-.2, .2):
            _, rows = comp.calculate(self.model, self.calibration, self.configs, policy, args, signs,
                self.calibration["encoder_zero_rad"], .5, [0, 0, 0, 0, velocity, 0])
            row = rows[0]
            self.assertEqual(row["gravity_nm"], 0)
            self.assertAlmostEqual(row["friction_nm"], math.copysign(.315*.5, velocity))
            self.assertAlmostEqual(row["candidate_nm"], row["gravity_nm"]+row["damping_nm"]+row["friction_nm"])
            self.assertTrue(row["limited"])
            self.assertLessEqual(abs(row["command_nm"])+comp.torque_step(self.configs[4]), .1)
        _, rows = comp.calculate(self.model, self.calibration, self.configs, policy, args, signs,
                self.calibration["encoder_zero_rad"], 0, [0, 0, 0, 0, .2, 0])
        self.assertEqual(rows[0]["friction_nm"], 0)
        self.assertEqual(rows[0]["command_nm"], 0)

    def test_saved_old_tuning_files_default_friction_off(self):
        for record in self.data["joints"].values():
            for key in comp.FRICTION_DEFAULTS:
                del record[key]
        policy = self.policy()
        for record in policy["joint_tuning"]:
            for key, expected in comp.FRICTION_DEFAULTS.items():
                self.assertEqual(record[key], expected)
        self.assertEqual(comp.friction_torque(.2, policy["joint_tuning"][4]), 0)

    def test_invalid_friction_settings_rejected_before_motor_open(self):
        for values in (dict(friction_coulomb_nm=-.01), dict(friction_viscous=-.1),
                       dict(friction_deadband_rad_s=0), dict(friction_deadband_rad_s=True),
                       dict(friction_coulomb_nm=float("nan")), dict(friction_viscous=".2"),
                       dict(friction_coulomb_nm=.01, friction_deadband_rad_s=.00001)):
            with self.subTest(values=values), tempfile.TemporaryDirectory() as tmp:
                data = json.loads(self.tuning_path.read_text(encoding="utf-8"))
                data["joints"]["j4"].update(values)
                path = Path(tmp)/"bad.json"
                path.write_text(json.dumps(data), encoding="utf-8")
                code, ctrl, _, _ = self.run_live(path, ["--enable", "j4"])
                self.assertNotEqual(code, 0)
                self.assertEqual(ctrl.events, [])

    def test_live_friction_terms_logged_and_braking_cancels_assist(self):
        for braking in (False, True):
            with self.subTest(braking=braking), tempfile.TemporaryDirectory() as tmp:
                data = json.loads(self.tuning_path.read_text(encoding="utf-8"))
                data["joints"]["j4"].update(friction_coulomb_nm=.03, friction_viscous=.02)
                path, log_path = Path(tmp)/"tuning.json", Path(tmp)/"friction.csv"
                path.write_text(json.dumps(data), encoding="utf-8")
                code, ctrl, out, err = self.run_live(path, ["--enable", "--csv", str(log_path), "j4"],
                                                    run_speed=.5 if braking else .2)
                self.assertEqual(code, 2 if braking else 0, err)
                self.assertIn("friction=", out)
                with log_path.open(newline="") as handle:
                    rows = list(csv.DictReader(handle))
                if braking:
                    brake_rows = [r for r in rows if r["phase"] == "brake"]
                    self.assertTrue(brake_rows)
                    self.assertTrue(all(float(r["j4_friction_nm"]) == 0 and
                                        float(r["j4_gravity_nm"]) == 0 and
                                        float(r["j4_command_arg_nm"]) == 0 for r in brake_rows))
                else:
                    active = [r for r in rows if r["phase"] == "enabled" and float(r["j4_velocity_rad_s"]) > .05]
                    self.assertTrue(active)
                    self.assertTrue(all(float(r["j4_friction_nm"]) > 0 for r in active))
                    last = next(r for r in reversed(rows) if r["phase"] == "ramp_down")
                    self.assertEqual(float(last["j4_friction_nm"]), 0)
                self.assertTrue(all(abs(e[-1]) <= .1 for e in ctrl.events if e[0] == "mit"))
                self.assertTrue(all(e[1] == 4 for e in ctrl.events if e[0] in ("enable", "disable", "mit")))


if __name__ == "__main__":
    unittest.main()
