import contextlib
import io
import json
import math
from pathlib import Path
import random
import subprocess
import sys
import time
import unittest
from unittest.mock import patch

import app
from control.gravity_controller import calculate
from dynamics.urdf_gravity import ArmModel, validate_model
from hardware.motor_config import load_config
from hardware.motor_reader import main as read_main
from tests.drive import Controller

ROOT = Path(__file__).resolve().parents[1]


class Clock:
    def __init__(self):
        self.now = 0.0
    def monotonic(self):
        return self.now
    def sleep(self, seconds):
        self.now += seconds


class DirectPCTests(unittest.TestCase):
    def invoke(self, argv, **options):
        clock = Clock()
        ctrl = Controller(clock, **options)
        output = io.StringIO()
        with patch.object(time, "monotonic", clock.monotonic), patch.object(time, "sleep", clock.sleep), \
                contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
            code = app.main(argv, controller_factory=ctrl.open)
        return code, ctrl, output.getvalue()

    def test_defaults_and_invalid_actions_never_load_native_backend(self):
        args = app.parse_args([])
        self.assertFalse(args.enable)
        self.assertEqual(args.payload, "empty")
        self.assertEqual(args.hz, 50)
        self.assertFalse(args.small_arm_free)
        for argv in (["--enable"], ["--enable", "j6"], ["--disable-only"],
                     ["--enable", "--zero", "j1"], ["--scale-j2", ".5", "j1"],
                     ["--scale", "nan"], ["--payload", "bad"], ["--hz", "1000"]):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                app.parse_args(argv)
        with patch.object(app, "backend_factory", side_effect=AssertionError("native opened")), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(app.main(["--zero", "j1"]), 0)
            self.assertEqual(app.main(["--payload", "2kg", "--validate"]), 0)

    def test_all_seven_motor_ids_and_current_gravity_config(self):
        _, _, motors = load_config(ROOT / "config/motors.json")
        self.assertEqual([m.can_id for m in motors], list(range(7)))
        self.assertEqual([m.feedback_id for m in motors], list(range(16, 23)))
        self.assertEqual([m.model for m in motors], ["8009", "10010", "10010", "4340P", "4340P", "4310", "4310"])
        self.assertEqual(motors[1].sdk_model, "10010L")
        self.assertEqual(motors[1].mapping_limits, (12.5, 25.0, 200.0))
        self.assertEqual(motors[2].mapping_limits, (12.5, 20.0, 200.0))
        with contextlib.redirect_stdout(io.StringIO()):
            a = app.parse_args(["--scale-j1", ".5", "--damping", ".2", "j1"])
            _, calibration, _, _, configs, policy, signs = app.setup(a)
        self.assertEqual([c.can_id for c in configs], list(range(6)))
        self.assertEqual(calibration["encoder_zero_rad"], [0]*6)
        self.assertEqual(calibration["position_sign"], [-1, -1, -1, -1, 1, 1])
        self.assertEqual(signs, [-1, -1, -1, -1, -1, 1])
        self.assertEqual(policy["joint_tuning"][1]["damping_kd"], .2)
        self.assertEqual(policy["joint_tuning"][2]["damping_kd"], 0)
        self.assertEqual(a.axis_scales[1], .5)
        self.assertEqual(json.loads(a.tuning.read_text())["joints"]["j1"]["damping_kd"], 0)

    def test_models_energy_gradient_and_point_payload_moment(self):
        empty = ArmModel(ROOT / "model/arm_v7_empty.urdf")
        loaded = ArmModel(ROOT / "model/arm_v7_payload_2kg.urdf")
        self.assertAlmostEqual(loaded.moving_mass-empty.moving_mass, 2)
        self.assertTrue(validate_model(empty)["passed"])
        self.assertTrue(validate_model(loaded)["passed"])
        rng = random.Random(22)
        for _ in range(12):
            q = [rng.uniform(-2, 2) for _ in range(6)]
            a, b = empty.evaluate(q), loaded.evaluate(q)
            com = a["coms"][-1]
            for i in range(6):
                axis, pivot = a["axes"][i], a["pivots"][i]
                rx, ry = com[0]-pivot[0], com[1]-pivot[1]
                # Force=(0,0,-2g), so -(r cross F) dot axis = 2g*(ry*ax-rx*ay).
                extra = 2*9.79665*(ry*axis[0]-rx*axis[1])
                self.assertAlmostEqual(b["hold_torque"][i]-a["hold_torque"][i], extra, places=9)

    def test_preview_and_status_never_enable_or_send_mit(self):
        for argv in (["--duration", ".3", "--ramp", ".1", "j1"], ["--status"]):
            code, ctrl, _ = self.invoke(argv)
            self.assertEqual(code, 0)
            self.assertFalse(any(e[0] in ("enable", "disable", "mit") for e in ctrl.events))
            self.assertEqual(sum(e[0] == "add" for e in ctrl.events), 6)
            self.assertIn(("close_bus",), ctrl.events)

    def test_only_selected_motor_enabled_driven_and_disabled(self):
        for payload in ("empty", "2kg"):
            code, ctrl, _ = self.invoke(["--enable", "--payload", payload, "--scale", ".1",
                                        "--duration", ".3", "--ramp", ".1", "j1"])
            self.assertEqual(code, 0)
            self.assertEqual(ctrl.ever_enabled, {1})
            self.assertFalse(ctrl.enabled)
            self.assertTrue(any(e[0] == "mit" and e[-1] != 0 for e in ctrl.events))
            self.assertTrue(all(e[1] == 1 for e in ctrl.events if e[0] in ("mit", "enable", "disable")))
            self.assertFalse(any(e[0] == "add" and e[1] == 6 for e in ctrl.events))

    def test_faults_register_mismatch_and_preexisting_enable(self):
        argv = ["--enable", "--duration", ".3", "--ramp", ".1", "j1"]
        for kwargs in (dict(bad_limits={1}), dict(enabled={1}), dict(mode=2), dict(stale={2}), dict(hot={0})):
            code, ctrl, _ = self.invoke(argv, **kwargs)
            self.assertEqual(code, 2)
            self.assertFalse(ctrl.ever_enabled)
        code, ctrl, _ = self.invoke(argv, fault={1}, late_fault=True)
        self.assertEqual(code, 2)
        self.assertIn(("disable", 1), ctrl.events)

    def test_overspeed_stop_and_disable_failure_are_not_success(self):
        argv = ["--enable", "--duration", ".3", "--ramp", ".1", "j1"]
        code, ctrl, output = self.invoke(argv, run_speed=3.2, run_axis=1)
        self.assertEqual(code, 2)
        self.assertIn("STOP", output)
        self.assertFalse(ctrl.enabled)
        self.assertTrue(any(e[0] == "mit" and e[5] > 0 for e in ctrl.events))
        code, _, output = self.invoke(argv, disable_no_ack=True)
        self.assertEqual(code, 2)
        self.assertIn("disabled state not confirmed", output)

    def test_lock_captures_current_position_without_homing(self):
        code, ctrl, _ = self.invoke(["--enable", "--mode", "lock", "--duration", ".3", "--ramp", ".1", "j1"])
        self.assertEqual(code, 0)
        self.assertEqual(ctrl.ever_enabled, {1})
        commands = [e for e in ctrl.events if e[0] == "mit"]
        self.assertTrue(all(e[2:4] == (0.0, 0.0) for e in commands))
        self.assertTrue(any(e[4] > 0 and e[5] > 0 for e in commands))
        self.assertEqual(commands[-1][4:6], (0.0, 0.0))

    def test_low_resolution_j5_is_not_forced_to_output(self):
        code, ctrl, output = self.invoke(["--enable", "j5"])
        self.assertEqual(code, 2)
        self.assertFalse(ctrl.events)
        self.assertIn("below MIT resolution", output)

    def test_import_and_help_are_local_and_offline(self):
        result = subprocess.run([sys.executable, "-B", "-X", "utf8", "app.py", "--help"],
                                cwd=ROOT, text=True, capture_output=True, check=True)
        self.assertIn("--payload", result.stdout)
        for directory in ("control", "hardware", "dynamics"):
            for p in (ROOT/directory).glob("*.py"):
                self.assertNotIn("sys.path.insert(0, str(ROOT.parent", p.read_text(encoding="utf-8"))

    def test_seven_motor_reader_queries_gripper_without_controls(self):
        clock = Clock()
        ctrl = Controller(clock)
        ctrl.zero.append(0.0)
        with patch.object(time, "monotonic", clock.monotonic), patch.object(time, "sleep", clock.sleep), \
                contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            code = read_main(["--all", "--query", "--duration", ".1"], controller_factory=ctrl.open)
        self.assertEqual(code, 0)
        self.assertEqual([e[1] for e in ctrl.events if e[0] == "add"], list(range(7)))
        self.assertFalse(any(e[0] in ("mit", "enable", "disable") for e in ctrl.events))

    def test_explicit_disable_only_all_does_not_start_compensation(self):
        code, ctrl, _ = self.invoke(["--disable-only", "all"], enabled={0, 1, 2, 3, 4, 5})
        self.assertEqual(code, 0)
        self.assertFalse(ctrl.enabled)
        self.assertFalse(any(e[0] in ("enable", "mit") for e in ctrl.events))
        self.assertEqual({e[1] for e in ctrl.events if e[0] == "disable"}, set(range(6)))


if __name__ == "__main__":
    unittest.main()
