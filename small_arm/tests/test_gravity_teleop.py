"""Gravity/follower integration using recorded telemetry and an in-memory CAN bus."""
import contextlib
import io
from pathlib import Path
import struct
import sys
import threading
import time
import unittest
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

from can import gravity_comp as comp
from communication.gravity_teleop import GravityTeleop
from communication.protocol import FeedbackDecoder
from communication.crc import crc8, crc16
from control.joint_mapper import JointMap
from tests.drive import Controller
from tests.fakes import Clock


FEEDBACK = bytes.fromhex(Path(__file__).with_name("frames.txt").read_text().splitlines()[0])


class Stream:
    def __init__(self):
        self.pending = [FEEDBACK]
        self.writes = []

    def read_available(self):
        return self.pending.pop(0) if self.pending else b""

    def write(self, packet):
        self.writes.append(packet)
        return len(packet)


class GravityTeleopTests(unittest.TestCase):
    def test_target_beyond_former_window_is_sent_without_window_warning(self):
        clock, stream = Clock(), Stream()
        session = GravityTeleop(JointMap(), (0,), send=True)
        session.stream = stream
        actual = FeedbackDecoder().feed(FEEDBACK, 0)[0].feedback.actual_rad
        with patch.object(time, "monotonic", clock.monotonic), contextlib.redirect_stdout(io.StringIO()) as out:
            session.update(dict(encoder_rad=[0]*6, ages_s=[.001]*6))
            session._tick()
            clock.now = .3
            session.update(dict(encoder_rad=[1.2, 0, 0, 0, 0, 0], ages_s=[.001]*6))
            session._tick()
        target = struct.unpack_from("<6f", stream.writes[-1], 7)
        self.assertAlmostEqual(target[0], actual[0] + 1.2, places=6)
        self.assertNotIn("窗口", out.getvalue())

    def test_60hz_schedule_does_not_accumulate_wakeup_delay(self):
        clock, stream = Clock(), Stream()
        session = GravityTeleop(JointMap(), (1,), send=True)
        session.stream = stream
        with patch.object(time, "monotonic", clock.monotonic), contextlib.redirect_stdout(io.StringIO()):
            # Simulate 1ms wake-up granularity and continuous fresh feedback.
            for millisecond in range(1000):
                clock.now = millisecond / 1000
                stream.pending.append(FEEDBACK)
                session.update(dict(encoder_rad=[0]*6, ages_s=[.001]*6))
                session._tick()
        self.assertEqual(len(stream.writes), 60)
        self.assertAlmostEqual(session.next_send, 1.0)

    def test_slow_write_skips_missed_slots_without_catchup_burst(self):
        clock, stream = Clock(), Stream()
        session = GravityTeleop(JointMap(), (1,), send=True)
        session.stream = stream
        original_write = stream.write

        def slow_write(packet):
            clock.now += .055
            return original_write(packet)

        stream.write = slow_write
        with patch.object(time, "monotonic", clock.monotonic), contextlib.redirect_stdout(io.StringIO()):
            session.update(dict(encoder_rad=[0]*6, ages_s=[.001]*6))
            session._tick()
            self.assertAlmostEqual(session.next_send, 4 / 60)
            session._tick()
        self.assertEqual(len(stream.writes), 1)

    def test_start_opens_only_dap_and_waits_for_recorded_telemetry(self):
        port = SimpleNamespace(device="COM9", vid=0xFAED, pid=0x4873)
        serial_module, tools_module, ports_module = (ModuleType(name) for name in
            ("serial", "serial.tools", "serial.tools.list_ports"))
        ports_module.comports = lambda: [port]
        stream = Stream()
        stream.close = Mock()
        factory = Mock(return_value=stream)
        session = GravityTeleop(JointMap(), (3,), stream_factory=factory)
        session._run = Mock()
        with patch.dict(sys.modules, {"serial": serial_module, "serial.tools": tools_module,
                                      "serial.tools.list_ports": ports_module}), \
                contextlib.redirect_stdout(io.StringIO()):
            try:
                session.start()
            finally:
                session.close()
        factory.assert_called_once_with("COM9", 115200)
        session._run.assert_called_once()
        stream.close.assert_called_once()
        self.assertEqual(session.latest_big.valid_mask, 0x3F)
        self.assertEqual(stream.writes, [])

    def test_relative_targets_mask_crc_and_latest_sample(self):
        clock, stream = Clock(), Stream()
        session = GravityTeleop(JointMap(sign=(1, 1, -1, 1, -1, 1), zero=(9,)*6),
                                (2, 4), send=True)
        session.stream = stream
        actual = FeedbackDecoder().feed(FEEDBACK, 0)[0].feedback.actual_rad
        with patch.object(time, "monotonic", clock.monotonic), contextlib.redirect_stdout(io.StringIO()):
            session.update(dict(encoder_rad=[1, 2, 3, 4, 5, 6], ages_s=[.001]*6))
            session._tick()
            first = struct.unpack_from("<6f6B", stream.writes[0], 7)
            for target, initial in zip(first[:6], actual):
                self.assertAlmostEqual(target, initial)
            # Intermediate samples are overwritten instead of being replayed.
            clock.now = .05
            session.update(dict(encoder_rad=[1, 2, 3.04, 4, 4.98, 6], ages_s=[.001]*6))
            session.update(dict(encoder_rad=[1.2, 2, 3.10, 4, 4.95, 6], ages_s=[.001]*6))
            session._tick()
        self.assertEqual(len(stream.writes), 2)
        packet = stream.writes[-1]
        values = struct.unpack_from("<6f6B", packet, 7)
        for i in range(6):
            expected = actual[i] + (-.10 if i == 2 else .05 if i == 4 else 0)
            self.assertAlmostEqual(values[i], expected, places=6)
        self.assertEqual(values[6:], (0, 0, 0xB2, 0, 0x14, 0xA5))
        self.assertEqual(packet[4], crc8(packet[:4]))
        self.assertEqual(int.from_bytes(packet[-2:], "little"), crc16(packet[:-2]))
        self.assertEqual(len(packet), 39)

    def test_preview_never_writes_and_existing_timeouts_stop_sender(self):
        for send, expired in ((False, None), (True, "small"), (True, "big")):
            with self.subTest(send=send, expired=expired):
                clock, stream = Clock(), Stream()
                session = GravityTeleop(JointMap(), (3,), send=send)
                session.stream = stream
                with patch.object(time, "monotonic", clock.monotonic), \
                        contextlib.redirect_stdout(io.StringIO()):
                    session.update(dict(encoder_rad=[0]*6, ages_s=[.001]*6))
                    session._tick()
                    if expired:
                        clock.now = .21 if expired == "small" else .51
                        with self.assertRaisesRegex(OSError, "0.20" if expired == "small" else "0.5"):
                            session._tick()
                self.assertEqual(len(stream.writes), 1 if send else 0)

    def test_serial_write_runs_outside_control_thread_and_close_waits_for_it(self):
        entered, release = threading.Event(), threading.Event()
        worker_ids = []
        stream = Stream()

        def slow_write(packet):
            worker_ids.append(threading.get_ident())
            entered.set()
            if not release.wait(2):
                raise OSError("test write was not released")
            return len(packet)

        stream.write = slow_write
        session = GravityTeleop(JointMap(), (3,), send=True)
        session.stream = stream
        session.update(dict(encoder_rad=[0]*6, ages_s=[.001]*6))
        session.thread = threading.Thread(target=session._run)
        stream.close = Mock()
        with contextlib.redirect_stdout(io.StringIO()):
            session.thread.start()
            try:
                self.assertTrue(entered.wait(2))
                # Publishing a new gravity sample does not wait for the serial write.
                session.update(dict(encoder_rad=[.01]*6, ages_s=[.001]*6))
                self.assertNotEqual(worker_ids, [threading.get_ident()])
            finally:
                release.set()
                session.close()
        self.assertFalse(session.thread.is_alive())
        stream.close.assert_called_once()
        self.assertIsNone(session.failure)

    def test_write_failure_ends_worker_without_retrying_old_target(self):
        stream = Stream()
        stream.write = Mock(side_effect=OSError("serial disconnected"))
        session = GravityTeleop(JointMap(), (3,), send=True)
        session.stream = stream
        session.update(dict(encoder_rad=[0]*6, ages_s=[.001]*6))
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
            session._run()
        self.assertEqual(session.failure, "serial disconnected")
        self.assertIn("小臂补偿继续", err.getvalue())
        stream.write.assert_called_once()
        self.assertEqual(session.sent, 0)

    def test_gravity_reuses_one_bus_ramps_before_follow_and_closes_before_disable(self):
        for fail_start, fail_follow in ((False, False), (True, False), (False, True)):
            with self.subTest(fail_start=fail_start, fail_follow=fail_follow):
                clock = Clock()
                ctrl = Controller(clock)
                ctrl.zero = [0, 1.52, -1.14, 2.64, -.03, .06, -.41]
                session = Mock(failure="serial failed" if fail_follow else None)
                session.start.side_effect = OSError("serial open failed") if fail_start else \
                    lambda: ctrl.events.append(("follow_start",))
                session.update.side_effect = lambda sample: ctrl.events.append(
                    ("follow_sample", clock.now, tuple(sample["encoder_rad"])))
                session.close.side_effect = lambda: ctrl.events.append(("follow_close",))
                with patch.object(time, "monotonic", clock.monotonic), \
                        patch.object(time, "sleep", clock.sleep), \
                        patch.object(sys.stdin, "isatty", return_value=True), \
                        patch.object(comp, "GravityTeleop", return_value=session), \
                        contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                    code = comp.main(["--enable", "--teleop", "--follow-joints", "3",
                                      "--scale", ".05", "--duration", ".3", "--ramp", ".1", "all"],
                                     controller_factory=ctrl.open)
                self.assertEqual(code, 2 if fail_start or fail_follow else 0)
                self.assertEqual(sum(e[0] == "open" for e in ctrl.events), 1)
                self.assertEqual(sum(e[0] == "add" for e in ctrl.events), 6)
                self.assertFalse(ctrl.enabled)
                if fail_start:
                    self.assertFalse(ctrl.ever_enabled)
                    session.update.assert_not_called()
                else:
                    self.assertEqual(ctrl.ever_enabled, set(range(1, 7)))
                    samples = [e for e in ctrl.events if e[0] == "follow_sample"]
                    self.assertTrue(samples)
                    self.assertGreaterEqual(samples[0][1], .1)
                    close_index = ctrl.events.index(("follow_close",))
                    self.assertTrue(any(e[0] == "mit" for e in ctrl.events[close_index+1:]))
                    self.assertLess(close_index, next(i for i, e in enumerate(ctrl.events) if e[0] == "disable"))

    def test_cli_keeps_small_and_big_axis_selection_independent(self):
        args = comp.parse_args(["--enable", "--teleop", "--follow-joints", "2,4", "all"])
        self.assertEqual(args.axes, tuple(range(6)))
        self.assertEqual(args.follow_axes, (2, 4))
        self.assertEqual(args.hz, 100.0)
        self.assertEqual(args.follow_rate, 60.0)
        self.assertEqual(comp.parse_args(["--teleop-preview", "--follow-rate", "60"]).follow_rate, 60.0)
        self.assertEqual(comp.parse_args(["--teleop-preview"]).follow_axes, tuple(range(6)))
        for argv in (["--teleop", "--follow-joints", "3"],
                     ["--enable", "--teleop", "all"], ["--status", "--teleop-preview"],
                     ["--zero", "--teleop-preview"], ["--teleop-preview", "--follow-joints", "6"],
                     ["--teleop-preview", "--follow-rate", "nan"],
                     ["--teleop-preview", "--follow-rate", "61"]):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                comp.parse_args(argv)
