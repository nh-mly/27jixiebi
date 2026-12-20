"""Calibrated low-speed startup, firmware capability and transition to relative follow."""
import contextlib
import io
import json
from pathlib import Path
import struct
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from can import gravity_comp as comp
from communication.gravity_teleop import ALIGN_BUTTON, GravityTeleop
from communication.gripper import GripperKeyboard, GRIPPER_MAGIC, OPEN
from control.alignment import DEFAULT_ALIGNMENT, firmware_limits, load_alignment, validate_targets
from control.joint_mapper import JointMap
from tests.fakes import Clock
from tests.test_gravity_teleop import Stream, FEEDBACK
from tests.test_gripper import Console
from communication.protocol import FeedbackDecoder


class AlignmentTests(unittest.TestCase):
    def session(self, *, send=True, mapping=None):
        mapping = mapping or JointMap()
        session = GravityTeleop(mapping, (2,), send=send, alignment_mapping=mapping)
        session.stream = Stream()
        session.stream.pending.clear()
        feedback = FeedbackDecoder().feed(FEEDBACK, 0)[0]
        session.latest_big = SimpleNamespace(valid_mask=0x3F,
            feedback=SimpleNamespace(actual_rad=list(feedback.feedback.actual_rad), state="wait_release"))
        session.latest_big.feedback.actual_rad[2] = -.6
        session.big_time = 0
        return session

    def test_confirmed_pose_zero_offsets_and_firmware_limits(self):
        data = json.loads(DEFAULT_ALIGNMENT.read_text(encoding="utf-8"))
        mapping = load_alignment()
        pose = data["source_pose"]
        for mapped, expected in zip(mapping.apply(pose["small_arm_rad"]), pose["big_arm_rad"]):
            self.assertAlmostEqual(mapped, expected, places=6)
        self.assertEqual(mapping.sign[2], -1)
        self.assertAlmostEqual(mapping.zero[2], -4.3187)
        limits, window, speed, tol = firmware_limits()
        self.assertEqual(limits[2], (-1.1637, 0))
        self.assertEqual((window, speed, tol), (.8, .01, .01))
        errors = validate_targets(pose["big_arm_rad"], mapping.apply(pose["small_arm_rad"]),
                                  tuple(range(6)), limits, window)
        self.assertEqual(len(errors), 2)
        self.assertIn("CAN1", errors[0])
        self.assertIn("CAN5", errors[1])

    def test_target_and_start_bounds_and_window(self):
        limits = firmware_limits()[0]
        for start, target, text in ((-.6, -1.3, "映射目标"), (-1.2, -.8, "大臂起点"),
                                    (-.01, -1.0, "会话窗口")):
            a, b = [0]*6, [0]*6
            a[2], b[2] = start, target
            self.assertIn(text, validate_targets(a, b, (2,), limits, .8)[0])
        self.assertEqual(validate_targets([0]*6, [0]*6, (2,), limits, .8), [])

    def test_alignment_probe_fixed_target_then_relative_without_step_and_gripper_coexists(self):
        clock = Clock()
        mapping = JointMap(sign=(1,1,-1,1,-1,1), zero=(0,0,-1,0,0,0))
        session = self.session(mapping=mapping)
        session.keyboard = GripperKeyboard(Console())
        session.keyboard.action = OPEN
        with patch.object(time, "monotonic", clock.monotonic), contextlib.redirect_stdout(io.StringIO()):
            session.update(dict(encoder_rad=[0,0,-.5,0,0,0], ages_s=[.001]*6))
            session._tick()
            probe = struct.unpack_from("<6f6B", session.stream.writes[-1], 7)
            self.assertEqual(probe[10], 0)  # no arm axes before capability confirmation
            seq = session.align_probe
            session.stream.pending.extend([f"CMD7_OK seq={seq} count=1 al".encode(), b"ign=0\r\n"])
            clock.now = .04
            session._tick()
            command = struct.unpack_from("<6f6B", session.stream.writes[-1], 7)
            self.assertAlmostEqual(command[2], -.5)
            self.assertEqual(command[6:], (OPEN, GRIPPER_MAGIC, 0, ALIGN_BUTTON, 4, 0xA5))
            # Hand movement during alignment must not move the captured goal.
            session.update(dict(encoder_rad=[0,0,-.4,0,0,0], ages_s=[.001]*6))
            clock.now = .08
            session._tick()
            self.assertAlmostEqual(struct.unpack_from("<6f", session.stream.writes[-1], 7)[2], -.5)
            reached_seq = session.sequence
            session.stream.pending.append(f"CMD7_OK seq={reached_seq} count=3 align=2\r\n".encode())
            session.latest_big.feedback.actual_rad[2] = -.5
            clock.now = .12
            session._tick()
            command = struct.unpack_from("<6f6B", session.stream.writes[-1], 7)
            self.assertEqual(session.align_phase, "done")
            self.assertAlmostEqual(command[2], -.5)
            self.assertEqual(command[9], 0)  # now using normal joint filter
            session.update(dict(encoder_rad=[0,0,-.3,0,0,0], ages_s=[.001]*6))
            clock.now = .16
            session._tick()
            self.assertAlmostEqual(struct.unpack_from("<6f", session.stream.writes[-1], 7)[2], -.6)

    def test_old_firmware_never_gets_arm_alignment_targets(self):
        clock, session = Clock(), self.session()
        with patch.object(time, "monotonic", clock.monotonic), contextlib.redirect_stdout(io.StringIO()):
            session.update(dict(encoder_rad=[0,0,-.5,0,0,0], ages_s=[.001]*6))
            session._tick()
            session.stream.pending.append(f"CMD7_OK seq={session.align_probe} count=1\r\n".encode())
            clock.now = 1.01
            session.big_time = clock.now
            session.update(dict(encoder_rad=[0,0,-.5,0,0,0], ages_s=[.001]*6))
            with self.assertRaisesRegex(OSError, "更新固件"):
                session._tick()
        self.assertEqual(len(session.stream.writes), 1)
        self.assertEqual(struct.unpack_from("<6B", session.stream.writes[0], 31)[4], 0)

    def test_unreachable_send_rejects_without_writes_preview_explains(self):
        for send in (True, False):
            session = self.session(send=send)
            session.big_time = time.monotonic()
            session.update(dict(encoder_rad=[0,0,-3,0,0,0], ages_s=[.001]*6))
            with contextlib.redirect_stdout(io.StringIO()) as out:
                if send:
                    with self.assertRaisesRegex(OSError, "CAN2"):
                        session._tick()
                else:
                    session._tick()
                    self.assertIn("不可达", out.getvalue())
            self.assertEqual(session.stream.writes, [])

    def test_cli_alignment_is_optional_and_live_only(self):
        self.assertTrue(comp.parse_args(["--teleop-preview", "--align-small"]).align_small)
        self.assertFalse(comp.parse_args(["--teleop-preview"]).align_small)
        for args in (["--align-small"], ["--zero", "--align-small", "--teleop-preview"]):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                comp.parse_args(args)

    def test_board_rejection_does_not_switch_to_normal_follow(self):
        clock, session = Clock(), self.session()
        session.align_capable = True
        with patch.object(time, "monotonic", clock.monotonic), contextlib.redirect_stdout(io.StringIO()):
            session.update(dict(encoder_rad=[0,0,-.5,0,0,0], ages_s=[.001]*6))
            session._tick()
            seq = session.sequence
            session.stream.pending.append(f"CMD7_OK seq={seq} count=1 align=3\r\n".encode())
            clock.now = .04
            with self.assertRaisesRegex(OSError, "板端拒绝"):
                session._tick()
        self.assertEqual(session.align_phase, "aligning")
        self.assertEqual(len(session.stream.writes), 1)
