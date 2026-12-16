"""Compatibility of the shared six-axis model with deployed V1 payloads."""

import unittest

from rm_comm.protocol.arm import ArmCommand, encode_command
from shared.messages.joint_command import JointCommand
from shared.messages.joint_state import ZERO_RAD
from shared.protocol.codec import COMMAND_SIZE, decode_wire_command, wire_target


class ProtocolTests(unittest.TestCase):
    def test_command_uses_existing_seven_slot_payload(self):
        targets = (0, 0, 0, 0, .125, 0)
        command = JointCommand(0xFFFFFFFF, 12.0, targets, 1 << 4, True, 42)
        mask, slots = wire_target(command)
        payload = encode_command(ArmCommand(command.sequence, command.session_id, mask, True, slots))
        self.assertEqual(len(payload), COMMAND_SIZE)
        self.assertEqual(slots[6], 0)
        self.assertEqual(decode_wire_command(payload), JointCommand(0xFFFFFFFF, None, targets, 1 << 4, True, 42))

    def test_release_and_j6_rejection(self):
        self.assertEqual(wire_target(JointCommand(0, None, ZERO_RAD, 0, False)), (0, (*ZERO_RAD, 0)))
        payload = encode_command(ArmCommand(0, 42, 1 << 6, True, (*ZERO_RAD, 0)))
        with self.assertRaisesRegex(ValueError, "invalid joint mask"):
            decode_wire_command(payload)
