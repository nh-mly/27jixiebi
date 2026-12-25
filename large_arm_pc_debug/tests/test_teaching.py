"""Offline teaching integration: fake time and bus; no native SDK or adapter."""
import contextlib
import copy
import io
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

import app
from control.teaching import TeachingSession, JointReference, interpolate, smooth_samples
from tests.drive import Controller, Motor
from tests.test_pc_debug import Clock, ROOT

POSE = [-2.5, -.5, -.3, 0.0, 0.0, 0.0]


class TeachMotor(Motor):
    def send_mit(self, p, v, kp, kd, tau):
        super().send_mit(p, v, kp, kd, tau)
        if kp > 0 and kd > 0:
            # The old free-only fake labels every Kd frame as braking. Native
            # position damping is normal replay, so it must not decay speed.
            self.ctrl.brake_steps -= 1
        if kp > 0 and self.ctrl.follow:
            self.ctrl.zero[self.mid] = p


class TeachController(Controller):
    def __init__(self, clock, *, follow=True, interrupt_at=None, stale_at=None,
                 freeze_at=None, pose=None, **options):
        super().__init__(clock, **options)
        self.zero = (pose or POSE).copy()
        self.follow, self.interrupt_at, self.stale_at = follow, interrupt_at, stale_at
        self.freeze_at = freeze_at

    def add_damiao_motor(self, mid, fid, model):
        self.events.append(("add", mid, fid, model))
        return TeachMotor(self, mid, fid, model)

    def poll_feedback_once(self):
        if self.interrupt_at is not None and self.clock.now >= self.interrupt_at:
            self.interrupt_at = None
            raise KeyboardInterrupt()
        if self.stale_at is not None and self.clock.now >= self.stale_at:
            self.stale.add(2)
        if self.freeze_at is None or self.clock.now < self.freeze_at:
            super().poll_feedback_once()


class TeachingTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)/"teach.json"

    def invoke(self, argv, **options):
        clock = Clock()
        ctrl = TeachController(clock, **options)
        output = io.StringIO()
        with patch.object(time, "monotonic", clock.monotonic), patch.object(time, "sleep", clock.sleep), \
                contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
            code = app.main(argv, controller_factory=ctrl.open)
        return code, ctrl, output.getvalue()

    def file(self, *, axes=(0, 1, 2, 3, 4, 5), delta=.02, partial=False):
        with contextlib.redirect_stdout(io.StringIO()):
            a = app.parse_args(["--record", str(self.path), "all"])
            _, cal, _, _, configs, _, _ = app.setup(a)
        session = TeachingSession(a, cal, configs)
        end = POSE.copy()
        end[1] += delta
        session.samples = [[0.0, *POSE], [.5, *end], [1.0, *end]]
        a.axes = axes
        with contextlib.redirect_stdout(io.StringIO()):
            session.save(complete=not partial, result=2 if partial else 0)
        return self.path

    def edit(self, fn):
        data = json.loads(self.path.read_text(encoding="utf-8"))
        fn(data)
        self.path.write_text(json.dumps(data), encoding="utf-8")

    def test_readonly_record_and_roundtrip_offline_replay(self):
        code, ctrl, output = self.invoke(["--record", str(self.path), "--duration", ".2", "--ramp", ".1", "all"])
        self.assertEqual(code, 0, output)
        self.assertFalse(any(e[0] in ("mit", "enable", "disable") for e in ctrl.events))
        data = json.loads(self.path.read_text(encoding="utf-8"))
        self.assertTrue(data["complete"])
        self.assertFalse(data["compensation_enabled"])
        self.assertEqual(data["samples"][0][1:], POSE)
        self.assertTrue(all(a[0] < b[0] for a, b in zip(data["samples"], data["samples"][1:])))
        with patch.object(app, "backend_factory", side_effect=AssertionError("native accessed")), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(app.main(["--replay", str(self.path)]), 0)

    def test_all_six_record_supports_low_gravity_j5_and_never_controls_gripper(self):
        code, ctrl, output = self.invoke(["--record", str(self.path), "--enable", "--duration", ".3", "--ramp", ".1", "all"])
        self.assertEqual(code, 0, output)
        self.assertEqual(ctrl.ever_enabled, set(range(6)))
        self.assertFalse(ctrl.enabled)
        self.assertFalse(any(e[0] == "add" and e[1] == 6 for e in ctrl.events))
        self.assertTrue(all(e[2:6] == (0, 0, 0, 0) for e in ctrl.events if e[0] == "mit"))

    def test_native_position_replay_uses_board_gains_and_shutdown(self):
        self.file(delta=.04)
        code, ctrl, output = self.invoke(["--replay", str(self.path), "--enable", "--ramp", ".1", "--end-hold", ".1", "all"])
        self.assertEqual(code, 0, output)
        self.assertFalse(ctrl.enabled)
        self.assertEqual(ctrl.ever_enabled, set(range(6)))
        moves = [e for e in ctrl.events if e[0] == "mit" and e[4] > 0]
        self.assertTrue(moves)
        self.assertEqual(max(e[4] for e in moves if e[1] == 1), 88)
        self.assertEqual(max(e[5] for e in moves if e[1] == 1), 3.8)
        self.assertEqual(max(e[4] for e in moves if e[1] == 5), 100)
        self.assertTrue(all(-1.5989 <= e[2] <= .86 for e in moves if e[1] == 1))
        self.assertAlmostEqual(ctrl.zero[1], POSE[1]+.04, delta=.002)
        self.assertIn("REPLAY HOLD", output)

    def test_entry_timeout_reports_stalled_joint_and_disables(self):
        start = POSE.copy()
        start[1] -= .06981
        code, ctrl, output = self.invoke(["--replay", str(self.file()), "--enable", "all"],
                                         follow=False, pose=start)
        self.assertEqual(code, 2, output)
        self.assertIn("entry: position not reached before timeout. J1", output)
        self.assertIn("error=+0.06981rad", output)
        self.assertNotIn("REPLAY PLAY", output)
        self.assertFalse(ctrl.enabled)

    def test_entry_move_is_slow_and_only_selected_axes_are_commanded(self):
        self.file(axes=(1,), delta=.04)
        self.edit(lambda d: [row.__setitem__(2, row[2]+.15) for row in d["samples"]])
        code, ctrl, output = self.invoke(["--replay", str(self.path), "--enable", "--ramp", ".1", "j1"])
        self.assertEqual(code, 0, output)
        self.assertEqual(ctrl.ever_enabled, {1})
        positions = [e[2] for e in ctrl.events if e[0] == "mit" and e[4] > 0]
        self.assertLessEqual(max(abs(a-b) for a, b in zip(positions, positions[1:])), .8/50+.00001)
        self.assertTrue(all(e[1] == 1 for e in ctrl.events if e[0] in ("mit", "enable", "disable")))

    def test_bad_trajectories_fail_before_bus_open(self):
        self.file()
        original = json.loads(self.path.read_text(encoding="utf-8"))
        mutations = [lambda d: d.update(format="xiaobi-teach-v2"),
                     lambda d: d["identity"].update(payload="2kg"),
                     lambda d: d["identity"]["calibration"]["position_sign"].__setitem__(0, 1),
                     lambda d: d["samples"][0].__setitem__(1, 0),
                     lambda d: d["samples"][1].__setitem__(0, 0),
                     lambda d: d["samples"][1].__setitem__(2, float("nan")),
                     lambda d: d["samples"][1].__setitem__(2, .8),
                     lambda d: d.update(controlled_axes=[1]),
                     lambda d: d.update(complete=False)]
        for mutation in mutations:
            data = copy.deepcopy(original)
            mutation(data)
            self.path.write_text(json.dumps(data), encoding="utf-8")
            code, ctrl, output = self.invoke(["--replay", str(self.path), "--enable", "--smooth", "0", "all"])
            self.assertEqual(code, 2, output)
            self.assertFalse(ctrl.events, output)

    def test_partial_file_can_be_inspected_but_never_enabled(self):
        self.file(partial=True)
        code, ctrl, output = self.invoke(["--replay", str(self.path)])
        self.assertEqual(code, 0, output)
        self.assertIn("PARTIAL", output)
        self.assertFalse(ctrl.events)
        code, ctrl, output = self.invoke(["--replay", str(self.path), "--enable", "all"])
        self.assertEqual(code, 2, output)
        self.assertFalse(ctrl.events)

    def test_interrupt_unlimited_record_saves_complete_and_fault_saves_partial(self):
        code, ctrl, output = self.invoke(["--record", str(self.path), "--enable", "--ramp", ".1", "all"], interrupt_at=.7)
        self.assertEqual(code, 130, output)
        self.assertTrue(json.loads(self.path.read_text(encoding="utf-8"))["complete"])
        self.assertFalse(ctrl.enabled)
        self.path.unlink()
        code, ctrl, output = self.invoke(["--record", str(self.path), "--enable", "--ramp", ".1", "all"], stale_at=.7)
        self.assertEqual(code, 2, output)
        self.assertFalse(json.loads(self.path.read_text(encoding="utf-8"))["complete"])
        self.assertFalse(ctrl.enabled)

    def test_cached_feedback_not_recorded_repeatedly(self):
        code, _, output = self.invoke(["--record", str(self.path), "--duration", ".6", "--ramp", ".1", "all"], freeze_at=.5)
        self.assertEqual(code, 0, output)
        data = json.loads(self.path.read_text(encoding="utf-8"))
        self.assertLess(data["samples"][-1][0], .25)

    def test_tracking_failure_delays_and_stale_never_report_success(self):
        self.file(delta=.4)
        for options in (dict(follow=False), dict(stale_at=.6), dict(delay=.15), dict(send_error=True)):
            code, ctrl, output = self.invoke(["--replay", str(self.path), "--enable", "--ramp", ".1", "--smooth", "0", "all"], **options)
            self.assertEqual(code, 2, output)
            self.assertFalse(ctrl.enabled)
    def test_output_never_overwrites_recording(self):
        self.file()
        before = self.path.read_bytes()
        code, ctrl, output = self.invoke(["--record", str(self.path), "all"])
        self.assertEqual(code, 2, output)
        self.assertFalse(ctrl.events)
        self.assertEqual(self.path.read_bytes(), before)

    def test_outside_start_refused_and_overspeed_uses_brake(self):
        self.file()
        outside = POSE.copy()
        outside[0] = 0
        code, ctrl, output = self.invoke(["--replay", str(self.path), "--enable", "all"], pose=outside)
        self.assertEqual(code, 2, output)
        self.assertFalse(ctrl.ever_enabled)
        self.assertIn("outside", output)
        code, ctrl, output = self.invoke(["--replay", str(self.path), "--enable", "--ramp", ".1", "all"],
                                         run_speed=3.2, run_axis=1)
        self.assertEqual(code, 2, output)
        self.assertIn("BRAKE LATCHED", output)
        self.assertFalse(ctrl.enabled)

    def test_cli_rejects_mixed_actions_and_nonfinite_values(self):
        for argv in (["--record", "a.json", "--mode", "lock"],
                     ["--record", "a.json", "--status"],
                     ["--replay", "a.json", "--enable"],
                     ["--replay", "a.json", "--duration", "1"],
                     ["--replay", "a.json", "--speed", "nan"],
                     ["--replay", "a.json", "--smooth", "-1"],
                     ["--replay", "a.json", "--smooth", "4"],
                     ["--record", "a.json", "--validate"]):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                app.parse_args(argv)

    def test_reference_and_endpoints_and_parameter_snapshot(self):
        args = app.parse_args([])
        with contextlib.redirect_stdout(io.StringIO()):
            _, _, _, _, _, policy, _ = app.setup(app.parse_args(["--payload", "2kg"]))
        self.assertEqual(policy["joint_tuning"][2]["gravity_gain"], .8)
        self.assertEqual(policy["joint_tuning"][5]["torque_limit_nm"], .2)
        settings = json.loads(args.teaching_config.read_text(encoding="utf-8"))["joints"]
        self.assertEqual([settings[f"j{i}"]["kp"] for i in range(6)], [88, 88, 88, 30, 120, 100])
        ref = JointReference(0, settings["j1"], (-1, 1))
        for _ in range(1000):
            old = ref.pos
            ref.update(1, .01)
            self.assertTrue(old <= ref.pos <= 1)
            self.assertLessEqual(ref.pos-old, .00800001)
        qs = [[0]*6, [.3]*6, [1]*6]
        smooth = smooth_samples(qs, 3)
        self.assertEqual(smooth[0], qs[0])
        self.assertEqual(smooth[-1], qs[-1])
        self.assertEqual(interpolate([0, 1, 2], qs, .5), [.15]*6)


if __name__ == "__main__":
    unittest.main()
