"""Exercise the master controller and the deployed role-specific configuration."""

from pathlib import Path
import sys
import unittest

from configs.roles import FOLLOWER_MOTORS, JOINT_MAPPING, MASTER_MOTORS
from master_pc.control.master_controller import MasterController
from master_pc.mapping.joint_mapper import load
from shared.messages.joint_state import JointState, ZERO_RAD

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "can"))
from motor_config import load_config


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

    def test_role_profiles_bind_distinct_j4_motor_addresses(self):
        master = load_config(MASTER_MOTORS)[2][4]
        follower = load_config(FOLLOWER_MOTORS)[2][4]
        self.assertEqual((master.model, master.can_id, master.feedback_id), ("3507", 0x05, 0x55))
        self.assertEqual((follower.model, follower.can_id, follower.feedback_id), ("4340P", 0x04, 0x14))
