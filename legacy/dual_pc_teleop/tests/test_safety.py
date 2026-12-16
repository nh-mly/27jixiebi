"""Arm-model checks for live paths, without a connected CAN adapter."""

import contextlib
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

from configs.roles import FUTURE_SMALL_ARM_URDF

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "can"))
import check_gravity
import gravity_comp


class RoleSafetyTests(unittest.TestCase):
    def test_follower_rejects_small_model_before_opening_hardware(self):
        factory = Mock()
        error = io.StringIO()
        args = ["--mode", "follow", "--urdf", str(FUTURE_SMALL_ARM_URDF),
                "--network", "grpc-lan", "--bind-ip", "127.0.0.1", "--peer-ip", "127.0.0.1",
                "--follow-config", "config/teleop_follow.example.json", "j4"]
        with contextlib.redirect_stderr(error):
            code = gravity_comp.main(args, controller_factory=factory)
        self.assertEqual(code, 2)
        self.assertIn("requires a large-arm URDF", error.getvalue())
        factory.assert_not_called()

    def test_small_live_readout_rejects_large_arm_defaults(self):
        factory = Mock()
        error = io.StringIO()
        with contextlib.redirect_stderr(error):
            code = check_gravity.main(["--live", "--urdf", str(FUTURE_SMALL_ARM_URDF)],
                                      controller_factory=factory)
        self.assertEqual(code, 1)
        self.assertIn("separate motor and calibration files", error.getvalue())
        factory.assert_not_called()
