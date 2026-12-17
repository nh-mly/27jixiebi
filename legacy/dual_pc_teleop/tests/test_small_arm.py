"""Small-arm USB-CAN and gravity integration without a device."""

import contextlib
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "can"))
import check_gravity as check
import gravity_comp as comp
from configs.roles import (FOLLOWER_POLICY, FOLLOWER_TUNING, MASTER_CALIBRATION,
                           MASTER_MOTORS, MASTER_POLICY, MASTER_TUNING, MASTER_URDF)
from master_pc.calibration import load_master_calibration
from motor_config import load_config
from test_read_angle import Clock, Controller
from urdf_gravity import ArmModel, encoder_to_q, load_calibration


# First complete J1..J6 sample in the operator's readout, in encoder radians.
POSE = [1.52190, -1.14576, 2.64458, -.03109, .06922, -.41129]


class SmallArmTests(unittest.TestCase):
    def test_addresses_ranges_and_source_calibration(self):
        cal = load_calibration(MASTER_CALIBRATION)
        master = load_master_calibration(MASTER_CALIBRATION)
        motors = check.check_mapping(load_config(MASTER_MOTORS)[2], cal)
        self.assertEqual([m.model for m in motors], ["4310", "4340", "4310", "4310", "3507", "3507"])
        self.assertEqual([m.can_id for m in motors], list(range(1, 7)))
        self.assertEqual([m.feedback_id for m in motors], list(range(0x51, 0x57)))
        self.assertEqual(motors[1].mapping_limits, (12.5, 10., 28.))
        self.assertEqual(motors[4].mapping_limits, (12.566, 50., 5.))
        self.assertEqual(encoder_to_q([0]*6, cal), [0]*6)
        for axis in range(6):
            enc = [0]*6
            enc[axis] = .125
            self.assertEqual(encoder_to_q(enc, cal), enc)
            self.assertEqual(encoder_to_q(enc, master), enc)

    def run_fake(self, tool, argv, ctrl):
        clock = Clock()
        out, err = io.StringIO(), io.StringIO()
        with patch.object(tool.time, "monotonic", clock.monotonic), patch.object(tool.time, "sleep", clock.sleep), \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = tool.main(argv, controller_factory=ctrl.open)
        return code, out.getvalue(), err.getvalue()

    def test_replay_through_live_reader_and_preview(self):
        class Replay(Controller):
            def add_damiao_motor(self, mid, fid, model):
                motor = super().add_damiao_motor(mid, fid, model)
                snapshot = motor.get_state_snapshot

                def read():
                    frame = snapshot()
                    frame.state.pos = POSE[mid-1]
                    frame.state.arbitration_id = fid
                    return frame

                motor.get_state_snapshot = read
                if mid == 5:
                    motor.get_register_f32 = Mock(side_effect=[
                        RuntimeError("register 21 not received"), 12.565999984741211, 50., 5.])
                return motor

        for tool, argv in ((check, ["--live"]), (comp, ["--ramp", "0.1"])):
            with self.subTest(module=tool.__name__):
                ctrl = Replay()
                args = ["--small-arm", "--duration", "0.1", *argv]
                self.assertEqual(tool.parse_args(args).transport, "dm-device")
                code, out, err = self.run_fake(tool, args, ctrl)
                self.assertEqual(code, 0, err)
                self.assertIn("READ RETRY J4", err)
                self.assertIn("-0.71519411", out)
                self.assertIn("calculated, NOT sent" if tool is check else "would_send=", out)
                if tool is comp:
                    self.assertIn("PREVIEW SUMMARY", out)
                    self.assertIn("observed_enabled=none", out)
                    self.assertIn("J2 gravity=[-0.07152,-0.07152]", out)
                self.assertEqual([e[2] for e in ctrl.events if e[0] == "add"], list(range(0x51, 0x57)))

    def test_preview_summary_separates_gravity_from_damping(self):
        stats = comp.PreviewStats([2], load_config(MASTER_MOTORS)[2])
        sample = dict(ages_s=[.005]*6, status=[0, 0, 0, 0, 1, 0])
        for t, torque in ((.02, -.001), (.05, .06)):
            stats.observe(t, sample, [dict(axis=2, gravity_nm=torque, damping_nm=-.01, limited=False)])
        with contextlib.redirect_stdout(io.StringIO()) as out:
            stats.report()
        self.assertIn("cycles=2 max_age=5.0ms max_gap=30.0ms observed_enabled=J4", out.getvalue())
        self.assertIn("peak_abs_damping=0.01000", out.getvalue())
        self.assertIn("gravity_below_half_step=1/2 limited=0", out.getvalue())

    def test_free_damping_applied_once_and_within_budget(self):
        args = comp.parse_args(["--small-arm", "j2"])
        model = ArmModel(MASTER_URDF)
        cal = load_calibration(MASTER_CALIBRATION)
        configs = load_config(MASTER_MOTORS)[2]
        policy = comp.load_policy(MASTER_POLICY, MASTER_TUNING, robot=model.name)
        with contextlib.redirect_stdout(io.StringIO()):
            signs = comp.prepare(args, model, cal, configs, policy)
        for factor in (0, .5, 1):
            _, rows = comp.calculate(model, cal, configs, policy, args, signs, POSE,
                                     ramp_factor=factor, velocities=[.2]*6)
            row = rows[0]
            self.assertAlmostEqual(row["kd"], .07*factor)
            self.assertAlmostEqual(row["damping_nm"], -.014*factor)
            self.assertAlmostEqual(row["command_nm"], row["model_nm"]*.1*factor)
        policy["torque_cap_nm"][2] = .1
        _, rows = comp.calculate(model, cal, configs, policy, args, signs, POSE)
        self.assertTrue(rows[0]["limited"])
        self.assertLess(abs(rows[0]["command_nm"]) + .07, .1)
        policy["torque_cap_nm"][2] = .05
        with self.assertRaisesRegex(ValueError, "too small for motor damping"):
            comp.prepare(args, model, cal, configs, policy)

    def test_preview_reports_speed_without_interrupting_readout(self):
        from test_gravity_comp import Controller as SimulatedController
        for enabled in ([], [6]):
            ctrl = SimulatedController(Clock(), moving=[6], enabled=enabled)
            ctrl.zero = [0, *POSE]
            code, out, err = self.run_fake(
                comp, ["--small-arm", "--duration", ".2", "--ramp", ".1", "j2"], ctrl)
            self.assertEqual(code, 0, err)
            self.assertFalse(any(e[0] in ("mit", "enable", "disable") for e in ctrl.events))
            self.assertIn("J5=1.000", out)
            self.assertIn("would_send=", out)
            self.assertNotIn("OUTPUT CHECK FAILED", out)

    def test_free_damping_budget_is_independent_of_brake_settings(self):
        config = load_config(MASTER_MOTORS)[2][5]
        policy = {"torque_cap_nm": [.8]*6}
        for velocity in (-15., -.989, 0., 1.2, 15.):
            kd, remaining = comp.motor_budget(config, policy, .07, free_velocity=velocity)
            self.assertGreaterEqual(remaining, 0)
            if abs(velocity) < 2:
                self.assertAlmostEqual(kd, .07)
            else:
                self.assertLess(kd, .07)
            self.assertLessEqual(remaining + kd*abs(velocity), .8)

    def test_invalid_live_sample_withholds_gravity(self):
        for problem in ("missing", "mismatch", "fault", "stale"):
            with self.subTest(problem=problem):
                ctrl = Controller(**{problem: [5]})
                code, out, err = self.run_fake(check, ["--small-arm", "--live", "--duration", ".1"], ctrl)
                self.assertNotEqual(code, 0)
                self.assertNotIn("model_hold=", out)
                if problem == "mismatch":
                    self.assertIn("PMAX/VMAX/TMAX mismatch", err)
                    self.assertNotIn("READ RETRY", err)

    def test_unverified_calibration_blocks_output_before_open(self):
        factory = Mock()
        with patch.object(sys, "stdin", io.StringIO("J4\n")), contextlib.redirect_stdout(io.StringIO()), \
                contextlib.redirect_stderr(io.StringIO()) as err:
            code = comp.main(["--small-arm", "--enable", "j4"], controller_factory=factory)
        self.assertEqual(code, 2)
        self.assertIn("verified hardware calibration", err.getvalue())
        factory.assert_not_called()

    def test_interactive_scale_selection_and_cleanup(self):
        from test_gravity_comp import Controller as SimulatedController
        original = MASTER_CALIBRATION.read_bytes()
        for options, axes, scales in [
            (["--scale", ".05"], [2], [.05]),
            (["--scale", ".03", "--scale-j2", ".05"], [1, 2], [.03, .05]),
            (["--scale-per-joint", "0,.03,.05,0,0,0"], [2, 1], [.05, .03]),
            (["--scale", ".05", "--scale-j5", ".07"], list(range(6)), [.05]*5 + [.07]),
        ]:
            with self.subTest(options=options):
                ctrl = SimulatedController(Clock())
                ctrl.zero = [0, *POSE]
                joints = ["all"] if len(axes) == 6 else [f"j{i}" for i in axes]
                argv = ["--small-arm", "--enable", "--duration", ".3", "--ramp", ".1", *options, *joints]
                with patch.object(sys.stdin, "isatty", return_value=True), \
                        patch("builtins.input", side_effect=AssertionError("unexpected confirmation")) as prompt:
                    code, out, err = self.run_fake(comp, argv, ctrl)
                self.assertEqual(code, 0, err)
                prompt.assert_not_called()
                self.assertEqual(ctrl.ever_enabled, {i+1 for i in axes})
                self.assertFalse(ctrl.enabled)
                sends = [e for e in ctrl.events if e[0] == "mit"]
                # No damping or gravity until every selected motor is enabled.
                last_enable = max(i for i, e in enumerate(ctrl.events) if e[0] == "enable")
                self.assertFalse(any(e[0] == "mit" and any(e[2:]) for e in ctrl.events[:last_enable]))
                active = [e for e in sends if e[-2] or e[-1]]
                self.assertEqual([e[1] for e in active[:len(axes)]], [i+1 for i in axes])
                self.assertEqual({e[1] for e in sends}, ctrl.ever_enabled)
                torques = ArmModel(MASTER_URDF).evaluate(POSE)["hold_torque"]
                for i, scale in zip(axes, scales):
                    commands = [e[-1] for e in sends if e[1] == i+1]
                    self.assertAlmostEqual(max(commands, key=abs), torques[i]*scale)
                    self.assertEqual(commands[-1], 0)
                self.assertIn("Selected disabled confirmed", out)
        self.assertEqual(MASTER_CALIBRATION.read_bytes(), original)

    def test_small_arm_requires_explicit_selection(self):
        ctrl = Controller()
        with patch.object(sys.stdin, "isatty", return_value=True):
            code, _, err = self.run_fake(comp, ["--small-arm", "--enable"], ctrl)
        self.assertNotEqual(code, 0)
        self.assertIn("explicitly select", err)
        self.assertEqual(ctrl.events, [])

    def test_free_all_starts_while_moving_and_runs_through_j2_j3_speed_changes(self):
        from test_gravity_comp import Controller as SimulatedController

        class MovingArm(SimulatedController):
            def add_damiao_motor(self, mid, fid, model):
                motor = super().add_damiao_motor(mid, fid, model)
                snapshot = motor.get_state_snapshot

                def read():
                    frame = snapshot()
                    if mid == 3:
                        frame.state.pos += .03 * self.tick
                        frame.state.vel = -.989
                    if mid == 4 and self.comp_started:
                        frame.state.vel = 1.2
                    return frame

                motor.get_state_snapshot = read
                return motor

        ctrl = MovingArm(Clock())
        ctrl.zero = [0, *POSE]
        argv = ["--small-arm", "--enable", "--scale", ".05", "--duration", ".3", "--ramp", ".1", "all"]
        with patch.object(sys.stdin, "isatty", return_value=True), patch.object(comp.Trial, "brake") as brake:
            code, out, err = self.run_fake(comp, argv, ctrl)
        self.assertEqual(code, 0, err)
        brake.assert_not_called()
        self.assertEqual(ctrl.ever_enabled, set(range(1, 7)))
        self.assertFalse(ctrl.enabled)
        for mid in range(1, 7):
            frames = [e for e in ctrl.events if e[0] == "mit" and e[1] == mid]
            self.assertGreater(len(frames), 10)
            self.assertAlmostEqual(max(e[-2] for e in frames), .07)
            self.assertEqual(frames[-1][-1], 0)
        self.assertIn("Selected disabled confirmed", out)
        self.assertNotIn("brake_Kd_applied", out)

    def test_small_arm_free_still_stops_on_driver_fault(self):
        from test_gravity_comp import Controller as SimulatedController
        ctrl = SimulatedController(Clock(), fault=[3], late_fault=True)
        ctrl.zero = [0, *POSE]
        with patch.object(sys.stdin, "isatty", return_value=True):
            code, _, err = self.run_fake(comp, ["--small-arm", "--enable", "all"], ctrl)
        self.assertNotEqual(code, 0)
        self.assertTrue(ctrl.ever_enabled)
        self.assertFalse(ctrl.enabled)
        self.assertIn("fault", err.lower())

    def test_all_is_a_standalone_small_arm_free_selector(self):
        self.assertEqual(comp.parse_args(["--small-arm", "ALL"]).axes, tuple(range(6)))
        for options in (["all"], ["--small-arm", "all", "j1"], ["--small-arm", "--mode", "lock", "all"]):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                comp.parse_args(options)

    def test_all_waits_for_last_ack_and_disables_on_failure(self):
        from test_gravity_comp import Controller as SimulatedController

        class MissingLastAck(SimulatedController):
            def add_damiao_motor(self, mid, fid, model):
                motor = super().add_damiao_motor(mid, fid, model)
                if mid == 6:
                    motor.enable = lambda: self.events.append(("enable", mid))
                return motor

        ctrl = MissingLastAck(Clock())
        ctrl.zero = [0, *POSE]
        with patch.object(sys.stdin, "isatty", return_value=True):
            code, _, err = self.run_fake(comp, ["--small-arm", "--enable", "all"], ctrl)
        self.assertEqual(code, 2)
        self.assertIn("J5: enable not acknowledged", err)
        self.assertFalse(any(e[0] == "mit" and any(e[2:]) for e in ctrl.events))
        self.assertEqual({e[1] for e in ctrl.events if e[0] == "disable"}, set(range(1, 7)))
        self.assertFalse(ctrl.enabled)

    def test_status_and_preflight_list_all_conflicts_without_takeover(self):
        from test_gravity_comp import Controller as SimulatedController
        for options in (["--status"], ["--enable", "all"]):
            ctrl = SimulatedController(Clock(), enabled=[1, 3, 6])
            ctrl.zero = [0, *POSE]
            with patch.object(sys.stdin, "isatty", return_value=True):
                code, out, err = self.run_fake(comp, ["--small-arm", *options], ctrl)
            self.assertEqual(code, 2)
            self.assertIn("J0,J2,J5", err)
            self.assertFalse(any(e[0] in ("enable", "mit", "disable") for e in ctrl.events))
            self.assertIn(("close_bus",), ctrl.events)

    def test_disable_only_is_explicit_and_never_starts_compensation(self):
        from test_gravity_comp import Controller as SimulatedController
        for enabled in ([], [1, 4], list(range(1, 7))):
            ctrl = SimulatedController(Clock(), enabled=enabled)
            ctrl.zero = [0, *POSE]
            code, out, err = self.run_fake(comp, ["--small-arm", "--disable-only", "all"], ctrl)
            self.assertEqual(code, 0, err)
            self.assertIn("六轴已失能", out)
            self.assertEqual([e[1] for e in ctrl.events if e[0] == "disable"], enabled[::-1])
            self.assertFalse(any(e[0] in ("mit", "enable") for e in ctrl.events))
            self.assertFalse(ctrl.enabled)
            code, out, err = self.run_fake(comp, ["--small-arm", "--status"], ctrl)
            self.assertEqual(code, 0, err)
            self.assertIn("六轴已失能", out)

    def test_disable_only_never_confirms_bad_feedback_or_failed_writes(self):
        from test_gravity_comp import Controller as SimulatedController
        for opts in (dict(disable_error=[6]), dict(disable_no_ack=True), dict(stale=[2]),
                     dict(missing=[3]), dict(fault=[2]), dict(bad_limits=[4])):
            with self.subTest(opts=opts):
                ctrl = SimulatedController(Clock(), enabled=[1, 6], **opts)
                ctrl.zero = [0, *POSE]
                code, out, err = self.run_fake(comp, ["--small-arm", "--disable-only", "all"], ctrl)
                self.assertEqual(code, 2)
                self.assertNotIn("六轴已失能", out)
                self.assertIn("未确认六轴失能", err)
                self.assertFalse(any(e[0] in ("mit", "enable") for e in ctrl.events))
                if "disable_error" in opts:
                    self.assertIn(("disable", 1), ctrl.events)
                elif "disable_no_ack" not in opts:
                    self.assertFalse(any(e[0] == "disable" for e in ctrl.events))

    def test_recovery_cannot_mix_modes_or_target_the_large_arm(self):
        for args in (["--disable-only", "all"], ["--status"], ["--small-arm", "--disable-only"],
                     ["--small-arm", "--disable-only", "j0"], ["--small-arm", "--status", "--enable"],
                     ["--small-arm", "--disable-only", "--enable", "all"],
                     ["--small-arm", "--status", "--disable-only", "all"]):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                comp.parse_args(args)

    def test_scale_list_is_by_axis_and_cannot_select_a_motor(self):
        args = comp.parse_args(["--small-arm", "--scale-per-joint", "0,.01,.02,.03,.04,.05",
                                "--scale-j2", ".06", "j2"])
        self.assertEqual(args.axes, (2,))
        self.assertEqual(args.axis_scales, [0, .01, .06, .03, .04, .05])
        for options in (["--scale-j1", ".1"], ["--scale-per-joint", ".1,.2"],
                        ["--scale-per-joint", "0,0,-1,0,0,0"], ["--scale-per-joint", "0,0,nan,0,0,0"]):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                comp.parse_args(["--small-arm", *options, "j2"])

    def test_profiles_cannot_be_crossed(self):
        small = ArmModel(MASTER_URDF)
        policy = comp.load_policy(MASTER_POLICY, MASTER_TUNING, robot=small.name)
        self.assertEqual(policy["torque_cap_nm"], [3, 9, 3, 3, .8, .8])
        for policy, tuning in ((FOLLOWER_POLICY, MASTER_TUNING), (MASTER_POLICY, FOLLOWER_TUNING)):
            with self.assertRaisesRegex(ValueError, "different arms"):
                comp.load_policy(policy, tuning, robot=small.name)
        with self.assertRaisesRegex(ValueError, "different arms"):
            check.check_calibration_role(ArmModel(), load_calibration(MASTER_CALIBRATION))
        with self.assertRaisesRegex(ValueError, "different arms"):
            check.check_calibration_role(small, load_calibration())
