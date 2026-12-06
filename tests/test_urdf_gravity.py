"""Physics checks independent of the implementation's torque formula."""
import contextlib
import io
import math
import itertools
from pathlib import Path
import random
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "can"))
from urdf_gravity import (ArmModel, DEFAULT_URDF, encoder_to_q, load_calibration,
                          validate_model)
import check_gravity


class GravityTests(unittest.TestCase):
    def setUp(self):
        self.model = ArmModel()
        self.calibration = load_calibration()

    def test_reference_and_each_encoder_sign(self):
        zero = self.calibration["encoder_zero_rad"]
        self.assertEqual(encoder_to_q(zero, self.calibration), [0]*6)
        for axis in range(6):
            enc = zero.copy()
            enc[axis] += 0.1
            q = encoder_to_q(enc, self.calibration)
            self.assertAlmostEqual(q[axis], self.calibration["position_sign"][axis]*0.1)
            self.assertTrue(all(q[i] == 0 for i in range(6) if i != axis))

    def test_j3_live_direction_correction_after_hardware_zero(self):
        self.assertEqual(self.calibration["position_sign"], [-1, -1, -1, -1, 1, 1])
        self.assertEqual(self.calibration["joints"][3]["position_sign"], -1)
        self.assertEqual(self.calibration["encoder_zero_rad"],
                         [0.0]*6)
        enc = self.calibration["encoder_zero_rad"].copy()
        enc[3] += 0.1
        q = encoder_to_q(enc, self.calibration)
        self.assertAlmostEqual(q[3], -0.1)
        self.assertTrue(all(q[i] == 0 for i in (0, 1, 2, 4, 5)))
        # The moving link's frame follows the corrected URDF angle as well.
        self.assertEqual(self.model.forward(q)["transforms"],
                         self.model.forward([0, 0, 0, q[3], 0, 0])["transforms"])

    def test_hardware_zero_preserves_pose_and_gravity_without_double_offset(self):
        previous = load_calibration(
            ROOT / "config/calibration_history/arm_v7_before_hardware_zero_545800dbf3d6.json")
        self.assertEqual(self.calibration["position_sign"], previous["position_sign"])
        for new_encoder in ([0.0]*6, [0.2, -0.3, 0.4, -0.5, 0.6, -0.7]):
            old_encoder = [value+zero for value, zero in
                           zip(new_encoder, previous["encoder_zero_rad"])]
            old_q = encoder_to_q(old_encoder, previous)
            new_q = encoder_to_q(new_encoder, self.calibration)
            expected_q = [-new_encoder[i] if i < 4 else new_encoder[i] for i in range(6)]
            self.assertEqual(new_q, expected_q)
            for actual, expected in zip(new_q, old_q):
                self.assertAlmostEqual(actual, expected)
            for actual, expected in zip(self.model.evaluate(new_q)["hold_torque"],
                                        self.model.evaluate(old_q)["hold_torque"]):
                self.assertAlmostEqual(actual, expected)

    def test_mass_axes_and_zero_geometry_match_reference(self):
        self.assertAlmostEqual(self.model.moving_mass, 5.854103)
        self.assertAlmostEqual(self.model.total_mass, 7.834203)
        pose = self.model.forward([0]*6)
        expected = [[0, 0, -1], [0, -1, 0], [0, 1, 0], [-1, 0, 0], [0, 1, 0], [-1, 0, 0]]
        for actual, target in zip(pose["axes"], expected):
            for a, b in zip(actual, target):
                self.assertAlmostEqual(a, b, delta=1e-5)
        # Shoulder -> elbow points upward; elbow -> wrist points forward at zero.
        shoulder, elbow, wrist = pose["pivots"][1], pose["pivots"][2], pose["pivots"][4]
        self.assertAlmostEqual(elbow[2]-shoulder[2], 0.36, delta=1e-6)
        self.assertGreater(wrist[0]-elbow[0], 0.25)

    def test_six_axis_energy_gradient_across_poses_and_base_tilt(self):
        rng = random.Random(4310)
        for g in ((0, 0, -9.80665), (1.2, -3.1, -8.7)):
            for _ in range(12):
                q = [rng.uniform(-1.0, 1.0) for _ in range(6)]
                analytic = self.model.evaluate(q, g)["hold_torque"]
                for i in range(6):
                    plus, minus = q.copy(), q.copy()
                    plus[i] += 1e-6
                    minus[i] -= 1e-6
                    derivative = (self.model.potential(plus, g)-self.model.potential(minus, g))/2e-6
                    self.assertAlmostEqual(analytic[i], derivative, delta=2e-8)

    def test_known_pendulum_holding_sign_and_base_mass_exclusion(self):
        root = ET.parse(DEFAULT_URDF).getroot()
        for link in root.findall("link"):
            for child in list(link):
                if child.tag != "inertial":
                    link.remove(child)
            name = link.get("name")
            link.find("inertial/mass").set("value", "2" if name == "link1" else "100" if name == "base_link" else "0")
            link.find("inertial/origin").set("xyz", "1 0 0" if name == "link1" else "0 0 0")
        for joint in root.findall("joint"):
            joint.find("origin").set("xyz", "0 0 0")
            joint.find("origin").set("rpy", "0 0 0")
            joint.find("axis").set("xyz", "0 1 0")
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "pendulum.urdf"
            ET.ElementTree(root).write(path)
            model = ArmModel(path)
            for angle in (0, 0.4, 1.2):
                q = [angle, 0, 0, 0, 0, 0]
                torques = model.evaluate(q)["hold_torque"]
                self.assertAlmostEqual(torques[0], -2*9.80665*math.cos(angle))
                self.assertEqual(torques[1:], [0]*5)

    def test_j5_sine_and_no_other_torque_in_public_output(self):
        for angle in (-math.pi/2, 0, math.pi/2):
            pose = self.model.public_pose([0, 0, 0, 0, 0, angle])
            self.assertAlmostEqual(pose["j5_hold_nm"], 0.2041*9.80665*0.00011626*math.sin(angle), delta=1e-9)
            self.assertNotIn("hold_torque", pose)
        self.assertLess(abs(self.model.evaluate([0.7, -0.2, 0.6, 0.5, 0.4, 1])["hold_torque"][0]), 1e-10)

    def test_arbitrary_selection_only_filters_output_after_six_axis_calculation(self):
        q = [0.2, -0.2, 0.5, 0.3, -0.4, 0.8]
        expected = self.model.evaluate(q)["hold_torque"]
        for count in range(1, 7):
            for axes in itertools.combinations(range(6), count):
                axes = axes[::-1]
                with patch.object(self.model, "evaluate", wraps=self.model.evaluate) as calculate:
                    pose = self.model.public_pose(q, axes)
                calculate.assert_called_once_with(q)
                self.assertEqual([key for key in pose if key.endswith("_hold_nm")],
                                 [f"j{i}_hold_nm" for i in axes])
                for i in axes:
                    self.assertEqual(pose[f"j{i}_hold_nm"], expected[i])
                self.assertEqual(len(pose["q_rad"]), 6)

    def test_cli_offline_and_validation_select_same_joints(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.assertEqual(check_gravity.main(["--zero", "j4", "J5"]), 0)
        self.assertLess(output.getvalue().index("J4 model_hold="), output.getvalue().index("J5 model_hold="))
        report = validate_model(self.model, (4, 5))
        self.assertEqual(report["output_joints"], ["J4", "J5"])
        for row in report["scenarios"]:
            self.assertEqual([key for key in row if key.endswith("_hold_nm")], ["j4_hold_nm", "j5_hold_nm"])

    def test_gravity_torque_does_positive_work_downhill(self):
        q = [0.2, -0.1, 0.4, 0.5, -0.2, 0.7]
        hold = self.model.evaluate(q)["hold_torque"]
        norm = math.sqrt(sum(v*v for v in hold))
        downhill = [v-1e-4*t/norm for v, t in zip(q, hold)]
        self.assertLess(self.model.potential(downhill), self.model.potential(q))

    def test_invalid_angles_and_duplicate_joint_rejected(self):
        for values in ([0]*5, [float("nan")]*6, [float("inf")]*6):
            with self.assertRaises(ValueError):
                self.model.evaluate(values)
        root = ET.parse(DEFAULT_URDF).getroot()
        root.append(root.findall("joint")[-1])
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "bad.urdf"
            ET.ElementTree(root).write(path)
            with self.assertRaises(ValueError):
                ArmModel(path)

    def test_offline_paths_never_load_backend(self):
        with patch.object(check_gravity, "backend_factory", side_effect=AssertionError("native import")), contextlib.redirect_stdout(io.StringIO()):
            for args in (["--zero"], ["--q=0,0,0,0,0,1.5707963267948966"], ["--validate"],
                         ["--enc="+",".join(map(str, self.calibration["encoder_zero_rad"]))]):
                self.assertEqual(check_gravity.main(args), 0)
        self.assertTrue(validate_model(self.model)["passed"])


if __name__ == "__main__":
    unittest.main()
