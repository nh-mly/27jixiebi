"""Exercise the master controller and the deployed role-specific configuration."""

from pathlib import Path
import unittest

JOINT_MAPPING = Path(__file__).resolve().parents[1] / "config/mapping.yaml"
from control.master_controller import MasterController
from control.joint_mapper import load
from communication.messages.joint_state import JointState, ZERO_RAD

class MappingTests(unittest.TestCase):
    def test_master_sends_only_mapped_fresh_targets(self):
        class Sender:
            def __init__(self):
                self.commands = []

            def send(self, command):
                self.commands.append(command)

        sender = Sender()
        controller = MasterController(load(JOINT_MAPPING, strict=True), sender, [4])
        positions = (0, 0, 0, 0, .1, 0)
        controller.publish(JointState(1.0, positions, 1 << 4), True)
        controller.publish(JointState(1.05, positions, 0), True)
        controller.release()
        first, stale, released = sender.commands

        self.assertEqual((first.sequence, first.timestamp, first.joint_mask), (0, 1.0, 1 << 4))
        self.assertTrue(first.requested)
        self.assertAlmostEqual(first.target_rad[4], -.1)
        self.assertEqual([stale.sequence, released.sequence], [1, 2])
        self.assertTrue(all(not command.requested and command.joint_mask == 0
                            and command.target_rad == ZERO_RAD for command in (stale, released)))
