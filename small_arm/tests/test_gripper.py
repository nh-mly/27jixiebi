"""Console and UART7 packets without touching a console, serial port or CAN bus."""
import contextlib
import io
import struct
import time
import unittest
from unittest.mock import Mock, patch

from can import gravity_comp as comp
from communication.gripper import GripperKeyboard, HOLD, OPEN, CLOSE, RELEASE, GRIPPER_MAGIC, LABELS
from communication.gripper_keyboard import main
from communication.gravity_teleop import GravityTeleop
from control.joint_mapper import JointMap
from tests.fakes import Clock
from tests.test_gravity_teleop import Stream


class Console:
    def __init__(self):
        self.keys = []

    def kbhit(self):
        return bool(self.keys)

    def getwch(self):
        return self.keys.pop(0)


class GripperTests(unittest.TestCase):
    def test_keyboard_case_repetition_extended_keys_and_no_enter(self):
        console = Console()
        keyboard = GripperKeyboard(console)
        with contextlib.redirect_stdout(io.StringIO()) as out:
            for key, expected in (("O", OPEN), ("o", OPEN), ("C", CLOSE),
                                  (" ", HOLD), ("z", HOLD), ("c", CLOSE)):
                console.keys.append(key)
                keyboard.poll()
                self.assertEqual(keyboard.action, expected)
            # Arrow/function key continuation is not a literal O/C keystroke.
            console.keys.extend(["\xe0", "O", "\x00", "C"])
            keyboard.poll()
            self.assertEqual(keyboard.action, CLOSE)
            keyboard.release()
            self.assertEqual(keyboard.action, RELEASE)
        self.assertEqual(out.getvalue().count("GRIPPER 请求"), 4)
        self.assertIn(LABELS[OPEN], out.getvalue())
        self.assertIn(LABELS[CLOSE], out.getvalue())

    def test_packets_keep_joint_mask_and_support_gripper_only(self):
        for joints, only in (((3,), False), ((), True)):
            with self.subTest(only=only), contextlib.redirect_stdout(io.StringIO()):
                clock, console, stream = Clock(), Console(), Stream()
                session = GravityTeleop(JointMap(), joints, send=True,
                                        gripper_keyboard=True, gripper_only=only)
                session.stream = stream
                session.keyboard = GripperKeyboard(console)
                if not only:
                    session.update(dict(encoder_rad=[0]*6, ages_s=[.001]*6))
                with patch.object(time, "monotonic", clock.monotonic):
                    for key, action in ((None, HOLD), ("O", OPEN), ("c", CLOSE), (" ", HOLD)):
                        if key is not None:
                            console.keys.append(key)
                        session._tick()
                        packet = struct.unpack_from("<6f6B", stream.writes[-1], 7)
                        self.assertEqual(packet[6:], (action, GRIPPER_MAGIC, 0 if only else 0xB2, 0,
                                                       0 if only else 8, 0xA5))
                        clock.now += .05
                    if not only:
                        # Arm target remains the relative target, unaffected by key state.
                        self.assertAlmostEqual(packet[3], session.big_start[3])
                self.assertEqual(len(stream.writes), 4)
                if only:
                    self.assertIsNone(session._sample)

    def test_preview_does_not_send_even_final_release(self):
        stream, console = Stream(), Console()
        console.keys.append("O")
        session = GravityTeleop(JointMap(), (), gripper_keyboard=True, gripper_only=True)
        session.stream, session.keyboard = stream, GripperKeyboard(console)
        with contextlib.redirect_stdout(io.StringIO()):
            session._tick()
            session._stop.set()
            session._run()
        self.assertEqual(session.keyboard.action, OPEN)
        self.assertEqual(stream.writes, [])

    def test_exit_sends_release_with_zero_joint_mask_on_same_worker(self):
        stream, console = Stream(), Console()
        session = GravityTeleop(JointMap(), (3,), send=True, gripper_keyboard=True)
        session.stream, session.keyboard = stream, GripperKeyboard(console)
        session.keyboard.action = CLOSE
        session._stop.set()
        session._run()
        values = struct.unpack_from("<6f6B", stream.writes[-1], 7)
        self.assertEqual(values[:6], (0,)*6)
        self.assertEqual(values[6:], (RELEASE, GRIPPER_MAGIC, 0, 0, 0, 0xA5))
        self.assertEqual(session.keyboard.action, RELEASE)

    def test_feedback_failure_attempts_release_without_replaying_joint_targets(self):
        stream = Stream()
        session = GravityTeleop(JointMap(), (), send=True, gripper_keyboard=True, gripper_only=True)
        session.stream, session.keyboard = stream, GripperKeyboard(Console())
        session.keyboard.action = OPEN
        stream.read_available = Mock(side_effect=OSError("unplugged"))
        with contextlib.redirect_stderr(io.StringIO()):
            session._run()
        self.assertEqual(session.failure, "unplugged")
        self.assertEqual(len(stream.writes), 1)
        self.assertEqual(struct.unpack_from("<6B", stream.writes[0], 31),
                         (RELEASE, GRIPPER_MAGIC, 0, 0, 0, 0xA5))

    def test_cli_and_standalone_lifecycle(self):
        self.assertTrue(comp.parse_args(["--teleop-preview", "--gripper-keyboard"]).gripper_keyboard)
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            comp.parse_args(["--gripper-keyboard"])
        session = Mock(failure=None)
        session.thread.is_alive.return_value = False
        factory = Mock(return_value=session)
        self.assertEqual(main(["--preview", "--port", "COM15"], session_factory=factory), 0)
        self.assertEqual(factory.call_args.args[1], ())
        self.assertEqual(factory.call_args.kwargs, dict(send=False, port="COM15", rate=60.,
                                                        gripper_keyboard=True, gripper_only=True))
        session.start.assert_called_once()
        session.close.assert_called_once()
        session.start.side_effect = OSError("cannot open")
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(main([], session_factory=factory), 2)
        self.assertEqual(session.close.call_count, 2)
