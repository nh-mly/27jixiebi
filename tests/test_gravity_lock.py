"""Current-pose PD hold tests; synthetic motor backend, no hardware."""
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
from test_gravity_comp import Controller, Motor, isolated_trial_config
from test_read_angle import Clock
from urdf_gravity import ArmModel, load_calibration


class LockTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)
        self.policy_path, self.tuning_path = isolated_trial_config(temp.name)
        self.data = json.loads(self.tuning_path.read_text(encoding="utf-8"))
        self.model, self.calibration = ArmModel(), load_calibration()
        self.configs = comp.load_config()[2][:6]

    def policy(self):
        self.tuning_path.write_text(json.dumps(self.data), encoding="utf-8")
        return comp.load_policy(self.policy_path, self.tuning_path)

    def args(self, *extra):
        return comp.parse_args(["--mode", "lock", "--hold-kp", "0.5", "--hold-kd", "0.05", *extra, "j4"])

    def signs(self, args, policy):
        with contextlib.redirect_stdout(io.StringIO()):
            return comp.prepare(args, self.model, self.calibration, self.configs, policy)

    def run_live(self, extra=(), motor_class=Motor, **options):
        clock, out, err = Clock(), io.StringIO(), io.StringIO()
        ctrl = Controller(clock, **options)
        ctrl.add_damiao_motor = lambda mid, fid, model: self.motor(ctrl, mid, fid, model, motor_class)
        with patch.object(comp.time, "monotonic", clock.monotonic), patch.object(comp.time, "sleep", clock.sleep), \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = comp.main(["--policy", str(self.policy_path), "--tuning", str(self.tuning_path),
                              "--duration", ".3", "--ramp", ".1", *extra], controller_factory=ctrl.open)
        return code, ctrl, out.getvalue(), err.getvalue()

    def motor(self, ctrl, mid, fid, model, motor_class):
        ctrl.events.append(("add", mid, fid, model))
        return motor_class(ctrl, mid, fid, model)

    def test_pd_raw_encoder_direction_for_all_selected_axes_and_total_cap(self):
        for axis in range(5):
            with self.subTest(axis=axis):
                args = comp.parse_args(["--mode", "lock", "--scale", "0", "--hold-kp", "2", "--hold-kd", ".2", f"j{axis}"])
                policy = self.policy()
                record = policy["joint_tuning"][axis]
                record.update(damping_kd=100, friction_coulomb_nm=10, friction_viscous=100, torque_direction=-1)
                signs = self.signs(args, policy)
                target = self.calibration["encoder_zero_rad"].copy()
                for delta in (-.1, .1):
                    encoder, velocities = target.copy(), [0]*6
                    encoder[axis] += delta
                    velocities[axis] = math.copysign(.2, delta)
                    _, rows = comp.calculate(self.model, self.calibration, self.configs, policy, args, signs,
                        encoder, .5, velocities, target_encoder=target)
                    row = rows[0]
                    self.assertAlmostEqual(row["error_rad"], -delta)
                    self.assertAlmostEqual(row["position_nm"], -delta*2*.5)
                    self.assertAlmostEqual(row["damping_nm"], -.2*velocities[axis]*.5)
                    self.assertEqual(row["gravity_nm"], 0)
                    self.assertEqual(row["friction_nm"], 0)
                    self.assertLess(row["command_nm"]*delta, 0)
                    self.assertLessEqual(abs(row["command_nm"])+comp.torque_step(self.configs[axis]), record["torque_limit_nm"]+1e-12)
                    self.assertAlmostEqual(row["candidate_nm"], row["position_nm"]+row["damping_nm"])

    def test_scale_and_gravity_direction_do_not_change_pd(self):
        target = self.calibration["encoder_zero_rad"].copy()
        enc, vel = target.copy(), [0, 0, 0, 0, .1, 0]
        enc[4] += .05
        results = []
        for scale, direction in ((0, 1), (1, -1)):
            args, policy = self.args("--scale", str(scale)), self.policy()
            policy["joint_tuning"][4]["torque_direction"] = direction
            _, rows = comp.calculate(self.model, self.calibration, self.configs, policy, args,
                self.signs(args, policy), enc, velocities=vel, target_encoder=target)
            results.append(rows[0])
        self.assertEqual(results[0]["position_nm"], results[1]["position_nm"])
        self.assertEqual(results[0]["damping_nm"], results[1]["damping_nm"])
        self.assertNotEqual(results[0]["gravity_nm"], results[1]["gravity_nm"])

    def test_target_is_not_wrapped_or_implicitly_recaptured(self):
        args, policy = self.args(), self.policy()
        signs = self.signs(args, policy)
        target = self.calibration["encoder_zero_rad"].copy()
        with self.assertRaisesRegex(comp.StopTrial, "not captured"):
            comp.calculate(self.model, self.calibration, self.configs, policy, args, signs, target)
        for delta in (.36, 2*math.pi):
            encoder = target.copy()
            encoder[4] += delta
            with self.assertRaisesRegex(comp.StopTrial, "tracking error"):
                comp.calculate(self.model, self.calibration, self.configs, policy, args, signs, encoder,
                               target_encoder=target)

    def test_capture_after_mode_reads_before_enable_and_fixed_through_ramp(self):
        class ModeReadMovesArm(Motor):
            def get_register_u32(self, rid, timeout):
                self.ctrl.zero[4] = 1.1
                return super().get_register_u32(rid, timeout)

            def get_state_snapshot(self):
                state = super().get_state_snapshot()
                state.state.torq = 0.0125 if self.mid == 4 else 0.0
                if self.ctrl.comp_started and self.mid == 4:
                    state.state.pos += .05
                return state

        self.data["joints"]["j4"].update(hold_ki=2, hold_i_limit_nm=.005)
        self.policy()
        path = self.directory/"hold.csv"
        code, ctrl, out, err = self.run_live(["--enable", "--mode", "lock", "--hold-kp", ".5",
            "--hold-kd", ".05", "--scale", ".1", "--show-torque", "--csv", str(path), "j4"], ModeReadMovesArm)
        self.assertEqual(code, 0, err)
        self.assertEqual(out.count("LOCK TARGET"), 1)
        self.assertIn("J4=+1.100000", out)
        self.assertIn("feedback_torque=+0.01250N.m", out)
        with path.open(newline="") as handle:
            rows = list(csv.DictReader(handle))
        self.assertTrue(rows)
        self.assertTrue(all(row["j4_feedback_torque_nm"] == "0.0125" and None not in row for row in rows))
        self.assertNotIn("j0_feedback_torque_nm", rows[0])
        self.assertTrue(all(float(r["j4_target_encoder_rad"]) == 1.1 and r["mode"] == "lock" for r in rows))
        moved = [r for r in rows if float(r["enc4_rad"]) > 1.12]
        self.assertTrue(moved)
        self.assertTrue(all(float(r["j4_position_nm"]) <= 0 and float(r["j4_error_rad"]) < 0 for r in moved))
        enabled = [row for row in rows if row["phase"] == "enabled"]
        self.assertTrue(all(float(row["j4_integral_nm"]) == 0 for row in enabled if float(row["ramp_factor"]) < 1))
        self.assertEqual(float(enabled[-1]["j4_integral_nm"]), -.005)
        shutdown = [row for row in rows if row["phase"] == "ramp_down"]
        self.assertEqual(float(shutdown[-1]["j4_integral_nm"]), 0)
        for row in shutdown:
            self.assertAlmostEqual(float(row["j4_integral_nm"]), -.005*float(row["ramp_factor"]))
        frames = [e for e in ctrl.events if e[0] == "mit"]
        self.assertTrue(all(e[1] == 4 and e[2:6] == (0, 0, 0, 0) and abs(e[-1]) <= .1 for e in frames))
        self.assertEqual(frames[-1][-1], 0)
        self.assertEqual([e[1] for e in ctrl.events if e[0] == "enable"], [4])
        self.assertIn(("disable", 4), ctrl.events)

    def test_live_preview_locks_reference_without_any_control(self):
        code, ctrl, out, err = self.run_live(["--mode", "lock", "--hold-kp", ".5", "--hold-kd", ".05", "j4"])
        self.assertEqual(code, 0, err)
        self.assertEqual(out.count("LOCK TARGET"), 1)
        self.assertFalse(any(e[0] in ("mit", "enable", "disable") for e in ctrl.events))

    def test_integral_respects_total_torque_headroom_and_can_unwind(self):
        self.data["joints"]["j4"].update(hold_ki=10, hold_i_limit_nm=1)
        args, policy = self.args("--scale", "0"), self.policy()
        signs = self.signs(args, policy)
        target = self.calibration["encoder_zero_rad"].copy()
        encoder = target.copy()
        bias, intervals = [0.0]*6, [0.0]*6
        intervals[4] = .1

        def step(error, velocity=0):
            encoder[4] = target[4]-error
            _, rows = comp.calculate(self.model, self.calibration, self.configs, policy, args, signs,
                encoder, velocities=[0, 0, 0, 0, velocity, 0], target_encoder=target,
                integral_bias=bias, integral_dt=intervals)
            bias[4] = rows[0]["integral_nm"]
            return rows[0]

        usable = policy["torque_cap_nm"][4]-comp.torque_step(self.configs[4])
        self.assertAlmostEqual(step(.10)["command_nm"], usable)
        self.assertAlmostEqual(bias[4], usable-.05)
        self.assertAlmostEqual(step(.10)["integral_nm"], usable-.05)
        # Even with the total still positively saturated, negative error unwinds I.
        reversal = step(-.02, velocity=-2)
        self.assertTrue(reversal["limited"])
        self.assertAlmostEqual(reversal["integral_nm"], usable-.05-.02)

    def test_bad_or_zero_hold_settings_refused_before_hardware(self):
        for extra in (["--mode", "lock", "j4"], ["--mode", "lock", "--hold-kp", "1", "j4"],
                      ["--mode", "lock", "--hold-kd", ".1", "j4"]):
            code, ctrl, _, err = self.run_live(["--enable", *extra])
            self.assertEqual(code, 2)
            self.assertIn("requires hold_kp>0", err)
            self.assertEqual(ctrl.events, [])
        for field, value in (("hold_kp", -1), ("hold_kd", float("nan")), ("hold_error_limit_rad", 0)):
            self.data["joints"]["j4"][field] = value
            self.tuning_path.write_text(json.dumps(self.data), encoding="utf-8")
            code, ctrl, _, _ = self.run_live(["--enable", "--mode", "lock", "j4"])
            self.assertNotEqual(code, 0)
            self.assertEqual(ctrl.events, [])

    def test_cli_rejects_j5_and_hold_options_in_free_mode(self):
        for argv in (["--mode", "lock", "j5"], ["--mode", "lock"], ["--hold-kp", "1", "j4"],
                     ["--mode", "lock", "--hold-kd", "-1", "j4"]):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                comp.parse_args(argv)

    def test_gain_overrides_do_not_change_file_or_free_mode(self):
        policy, before = self.policy(), self.tuning_path.read_bytes()
        args = self.args("--hold-kp", "1", "--hold-kd", ".2")
        self.signs(args, policy)
        self.assertEqual(policy["joint_tuning"][4]["hold_kp"], 1)
        self.assertEqual(self.tuning_path.read_bytes(), before)
        self.assertEqual(comp.load_policy(self.policy_path, self.tuning_path)["joint_tuning"][4]["hold_kp"], 0)
        target = self.calibration["encoder_zero_rad"]
        free = comp.parse_args(["j4"])
        q, rows = comp.calculate(self.model, self.calibration, self.configs, policy, free,
            self.signs(free, policy), target)
        self.assertEqual(rows[0]["position_nm"], 0)
        self.assertEqual(rows[0]["hold_kp"], 0)
        self.assertEqual(rows[0]["target_encoder_rad"], "")

    def test_tracking_error_fault_stale_interrupt_and_overspeed_cleanup(self):
        base = ["--enable", "--mode", "lock", "--hold-kp", ".5", "--hold-kd", ".05", "j4"]
        for options in (dict(moving=[4], jump=.5, late_fault=True), dict(fault=[0], late_fault=True),
                        dict(stale=[2], late_fault=True), dict(interrupt=True), dict(run_speed=.5)):
            with self.subTest(options=options):
                code, ctrl, out, err = self.run_live(base, **options)
                self.assertNotEqual(code, 0)
                self.assertIn(("disable", 4), ctrl.events)
                self.assertTrue(all(e[1] == 4 for e in ctrl.events if e[0] in ("mit", "enable", "disable")))
                self.assertEqual(out.count("LOCK TARGET"), 1)
                if options.get("jump"):
                    self.assertIn("tracking error", err)
                if options.get("run_speed"):
                    self.assertIn("BRAKE LATCHED", out)

    def test_braking_removes_pd_and_friction_and_never_returns_to_lock(self):
        self.data["joints"]["j4"].update(friction_coulomb_nm=.6, damping_kd=10, hold_ki=1, hold_i_limit_nm=.05)
        self.policy()
        path = self.directory/"brake.csv"
        code, ctrl, out, err = self.run_live(["--enable", "--mode", "lock", "--hold-kp", ".5",
            "--hold-kd", ".05", "--show-torque", "--csv", str(path), "j4"], run_speed=.5)
        self.assertEqual(code, 2, err)
        with path.open(newline="") as handle:
            rows = list(csv.DictReader(handle))
        brake = [r for r in rows if r["phase"] == "brake"]
        self.assertTrue(brake)
        for row in brake:
            self.assertEqual(float(row["j4_feedback_torque_nm"]), 0)
            for field in ("position_nm", "hold_kp", "hold_kd", "integral_nm", "hold_ki",
                          "friction_nm", "gravity_nm", "command_arg_nm"):
                self.assertEqual(float(row[f"j4_{field}"]), 0)
            self.assertGreater(float(row["j4_kd_arg"]), 0)
        index = next(i for i, r in enumerate(rows) if r["phase"] == "brake")
        self.assertTrue(all(r["phase"] == "brake" for r in rows[index:]))

    def test_old_tuning_without_hold_fields_keeps_free_and_disables_lock(self):
        for record in self.data["joints"].values():
            for key in comp.HOLD_DEFAULTS:
                del record[key]
        policy = self.policy()
        self.assertEqual(policy["joint_tuning"][4]["hold_kp"], 0)
        self.assertEqual(policy["joint_tuning"][4]["hold_error_limit_rad"], .35)

    def test_pd_dissipates_perturbation_in_an_inertial_joint_simulation(self):
        # Independent plant: inertia*q_ddot = tau, no external gravity. With
        # scale=0 this checks P/D restoring sign, damping and closed-loop
        # decay, rather than just repeating the implementation's formula.
        args = self.args("--scale", "0", "--hold-kp", "2", "--hold-kd", ".2")
        policy = self.policy()
        policy["joint_tuning"][4]["torque_limit_nm"] = 1.0
        policy["torque_cap_nm"][4] = 1.0
        signs = self.signs(args, policy)
        target = self.calibration["encoder_zero_rad"].copy()
        delta, speed, inertia, dt = .08, .05, .02, .002
        initial_energy = .5*inertia*speed**2+.5*2*delta**2
        peak_energy = initial_energy
        for _ in range(1500):
            enc, vel = target.copy(), [0]*6
            enc[4] += delta
            vel[4] = speed
            _, rows = comp.calculate(self.model, self.calibration, self.configs, policy, args, signs,
                                    enc, velocities=vel, target_encoder=target)
            speed += rows[0]["command_nm"]/inertia*dt
            delta += speed*dt
            peak_energy = max(peak_energy, .5*inertia*speed**2+.5*2*delta**2)
        self.assertLess(abs(delta), 1e-5)
        self.assertLess(abs(speed), 1e-5)
        self.assertLessEqual(peak_energy, initial_energy*1.01)


if __name__ == "__main__":
    unittest.main()
