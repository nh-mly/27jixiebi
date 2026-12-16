"""Read-only live contract: backend exposes reads, never a control/write API."""
import contextlib
import csv
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace
from urllib.request import urlopen
from urllib.error import HTTPError

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "can"))
import check_gravity as check
from gravity_view_server import PoseViewer
from urdf_gravity import ArmModel, load_calibration
from motor_config import load_config
from test_read_angle import Clock, Controller


class LiveTests(unittest.TestCase):
    def run_check(self, ctrl=None, extra=()):
        ctrl, clock = ctrl or Controller(), Clock()
        out, err = io.StringIO(), io.StringIO()
        with patch.object(check.time, "monotonic", clock.monotonic), \
                patch.object(check.time, "sleep", clock.sleep), \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = check.main(["--live", "--duration", "0.05", *extra], controller_factory=ctrl.open)
        return code, ctrl, out.getvalue(), err.getvalue()

    def test_only_six_read_motors_and_only_j5_torque_output(self):
        code, ctrl, out, _ = self.run_check()
        self.assertEqual(code, 0)
        self.assertEqual([e[1] for e in ctrl.events if e[0] == "add"], list(range(6)))
        self.assertEqual(len([e for e in ctrl.events if e[0] == "read"]), 18)
        self.assertIn("J5 model_hold=", out)
        for i in range(5):
            self.assertNotIn(f"J{i} model_hold=", out)
        names = [e[0] for e in ctrl.events]
        for i, name in enumerate(names):
            if name in ("motor_close", "controller_close"):
                self.assertGreater(i, names.index("close_bus"))

    def test_selected_torques_keep_order_and_still_read_all_six(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "selected.csv"
            code, ctrl, out, _ = self.run_check(extra=["--csv", str(path), "j5", "J4"])
            self.assertEqual(code, 0)
            self.assertEqual([e[1] for e in ctrl.events if e[0] == "add"], list(range(6)))
            line = next(line for line in out.splitlines() if "model_hold=" in line)
            self.assertLess(line.index("J5 model_hold="), line.index("J4 model_hold="))
            for i in range(4):
                self.assertNotIn(f"J{i} model_hold=", out)
            with path.open(newline="") as handle:
                reader = csv.DictReader(handle)
                rows = list(reader)
                torque_columns = [name for name in reader.fieldnames if "hold_nm" in name]
            self.assertEqual(torque_columns, ["j5_model_hold_nm", "j4_model_hold_nm"])
            model, calibration = ArmModel(), load_calibration()
            q = check.encoder_to_q([0.25]*6, calibration)
            expected = model.evaluate(q)["hold_torque"]
            self.assertTrue(rows)
            for row in rows:
                self.assertAlmostEqual(float(row["j5_model_hold_nm"]), expected[5])
                self.assertAlmostEqual(float(row["j4_model_hold_nm"]), expected[4])

    def test_selected_missing_unselected_axis_blanks_all_torques(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "invalid.csv"
            code, _, out, _ = self.run_check(Controller(missing=[0]), extra=["--csv", str(path), "j4", "j5"])
            self.assertEqual(code, 3)
            self.assertNotIn("model_hold=", out)
            with path.open(newline="") as handle:
                rows = list(csv.DictReader(handle))
            self.assertTrue(rows)
            self.assertTrue(all(row["j4_model_hold_nm"] == row["j5_model_hold_nm"] == "" for row in rows))

    def test_csv_changed_selection_rejected_before_backend_open(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "pose.csv"
            self.assertEqual(self.run_check(extra=["--csv", str(path), "j5", "j4"])[0], 0)
            for axes in (["j4", "j5"], ["j5"]):
                code, ctrl, _, err = self.run_check(extra=["--csv", str(path), *axes])
                self.assertEqual(code, 2)
                self.assertIn("CSV header differs", err)
                self.assertEqual(ctrl.events, [])

    def test_bad_joint_selection_rejected_before_hardware(self):
        for names in (["j6"], ["j-1"], ["wrist"], ["j5", "J5"]):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as caught:
                check.main(["--live", *names], controller_factory=lambda *args: self.fail("hardware opened"))
            self.assertEqual(caught.exception.code, 2)

    def test_missing_stale_fault_and_register_fail_no_torque(self):
        for options in ({"missing": [0]}, {"missing": [5]}, {"stale": [2]},
                        {"fault": [3]}, {"bad_registers": [1]}, {"mismatch": [5]}):
            code, ctrl, out, _ = self.run_check(Controller(**options))
            self.assertNotEqual(code, 0)
            self.assertNotIn("J5 model_hold=", out)
            self.assertIn(("close_bus",), ctrl.events)

    def test_bus_close_failure_does_not_release_motor_handles(self):
        code, ctrl, _, _ = self.run_check(Controller(close_error=True))
        self.assertEqual(code, 2)
        self.assertFalse(any(e[0] in ("motor_close", "controller_close") for e in ctrl.events))

    def test_skew_and_arbitration_mismatch_rejected(self):
        configs = load_config()[2][:6]
        args = check.parse_args(["--live"])
        samples = [SimpleNamespace(state=SimpleNamespace(pos=0, vel=0, torq=0, t_mos=25, t_rotor=25,
            status_code=0, fault_code=0, arbitration_id=c.feedback_id),
            feedback_age_s=0.01, feedback_sequence=1) for c in configs]
        self.assertIsNotNone(check.coherent_sample(samples, configs, args)[0])
        self.assertIsNone(check.coherent_sample(samples[:5], configs, args)[0])
        samples[0].feedback_age_s = 0.3
        sample, reason = check.coherent_sample(samples, configs, args)
        self.assertIsNone(sample)
        self.assertIn("spread", reason)
        samples[0].feedback_age_s = 0.01
        samples[0].state.arbitration_id = 123
        self.assertIsNone(check.coherent_sample(samples, configs, args)[0])

    def test_motor_map_must_match_calibration(self):
        calibration = load_calibration()
        configs = load_config()[2]
        calibration["joints"][1]["model"] = "10010L"
        with self.assertRaises(ValueError):
            check.check_mapping(configs, calibration)

    def test_csv_missing_axis_blanks_all_numbers(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "new" / "pose.csv"
            code, _, _, _ = self.run_check(Controller(missing=[0]), extra=["--csv", str(path)])
            self.assertEqual(code, 3)
            import csv
            with path.open(newline="") as handle:
                rows = list(csv.DictReader(handle))
            self.assertTrue(rows)
            self.assertTrue(all(r["j5_model_hold_nm"] == "" and r["q0_rad"] == "" for r in rows))
            self.assertNotIn("j4_model_hold_nm", rows[0])

    def test_fault_after_valid_sample_invalidates_view(self):
        args = check.parse_args(["--live", "--duration", "0.05"])
        ctrl = Controller(drop_after=[3])
        model, calibration = ArmModel(), load_calibration()
        clock = Clock()
        view = SimpleNamespace(states=[])
        view.publish = lambda state, **kwargs: view.states.append(state)
        with patch.object(check.time, "monotonic", clock.monotonic), patch.object(check.time, "sleep", clock.sleep), contextlib.redirect_stdout(io.StringIO()):
            code = check.run_live(args, model, calibration, view, controller_factory=ctrl.open)
        self.assertEqual(code, 3)
        self.assertTrue(any(s["valid"] for s in view.states))
        invalid = [s for s in view.states if not s["valid"]]
        self.assertTrue(invalid)
        self.assertTrue(all(s["j5_hold_nm"] is None for s in invalid))


class ViewerTests(unittest.TestCase):
    def test_small_arm_view_uses_correct_model_and_mapping(self):
        from configs.roles import MASTER_CALIBRATION, MASTER_URDF
        view = PoseViewer(ArmModel(MASTER_URDF), load_calibration(MASTER_CALIBRATION), True, 0, range(6))
        self.addCleanup(view.close)
        metadata = self.read_json(view, "/model")
        self.assertEqual(metadata["robot"], "Custom controller 2")
        self.assertTrue(metadata["small_arm"])
        self.assertEqual(metadata["output_joints"], [f"J{i}" for i in range(6)])
        self.assertEqual(metadata["signs"], [1]*6)

    def read_json(self, view, path):
        with urlopen(f"http://127.0.0.1:{view.port}"+path, timeout=3) as response:
            return json.load(response)

    def test_offline_preview_uses_same_fk_and_only_j5(self):
        model = ArmModel()
        view = PoseViewer(model, load_calibration(), False, 0)
        try:
            metadata = self.read_json(view, "/model")
            self.assertEqual(len(metadata["links"]), 7)
            state = self.read_json(view, "/preview?q=0,0,0,0,0,1.5707963267948966")
            self.assertAlmostEqual(state["j5_hold_nm"], model.evaluate([0, 0, 0, 0, 0, 1.5707963267948966])["hold_torque"][5])
            self.assertNotIn("hold_torque", state)
            with urlopen(f"http://127.0.0.1:{view.port}/mesh/6", timeout=3) as response:
                self.assertGreater(len(response.read()), 84)
            with self.assertRaises(HTTPError):
                self.read_json(view, "/mesh/../../config/motors.json")
        finally:
            view.close()

    def test_live_rejects_preview_and_expires_old_torque(self):
        model = ArmModel()
        view = PoseViewer(model, load_calibration(), True, 0)
        try:
            with self.assertRaises(HTTPError) as rejected:
                self.read_json(view, "/preview?q=0,0,0,0,0,0")
            self.assertEqual(rejected.exception.code, 403)
            view.publish(dict(model.public_pose([0]*6), valid=True), expires_in=0)
            state = self.read_json(view, "/state")
            self.assertFalse(state["valid"])
            self.assertIsNone(state["j5_hold_nm"])
            self.assertIsNone(state["q_rad"])
        finally:
            view.close()

    def test_selected_view_preview_and_expiry_exclude_unselected_torques(self):
        model = ArmModel()
        for live in (False, True):
            view = PoseViewer(model, load_calibration(), live, 0, axes=(5, 4))
            try:
                self.assertEqual(self.read_json(view, "/model")["output_joints"], ["J5", "J4"])
                initial = self.read_json(view, "/state")
                self.assertIsNone(initial["j5_hold_nm"])
                self.assertIsNone(initial["j4_hold_nm"])
                self.assertNotIn("j0_hold_nm", initial)
                if not live:
                    state = self.read_json(view, "/preview?q=0,0,0,0,0,1.5707963267948966")
                    expected = model.evaluate([0, 0, 0, 0, 0, 1.5707963267948966])["hold_torque"]
                    for i in (5, 4):
                        self.assertAlmostEqual(state[f"j{i}_hold_nm"], expected[i])
                    self.assertNotIn("j0_hold_nm", state)
                view.publish(dict(model.public_pose([0]*6, (5, 4)), valid=True), expires_in=0)
                state = self.read_json(view, "/state")
                self.assertFalse(state["valid"])
                self.assertIsNone(state["j5_hold_nm"])
                self.assertIsNone(state["j4_hold_nm"])
            finally:
                view.close()


if __name__ == "__main__":
    unittest.main()
