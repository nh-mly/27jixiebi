import contextlib
import io
from pathlib import Path
import struct
import time
import unittest
from unittest.mock import Mock, patch

from can.gravity_comp import parse_args
from communication.crc import crc8, crc16
from communication.gravity_teleop import GravityTeleop
from communication.payload import frame, PayloadClient, ReplyDecoder, SELECT, SET, GET
from communication.payload_debug import parse_args as debug_args
from communication.payload_debug import main as debug_main
from communication.protocol import FeedbackDecoder
from control.joint_mapper import JointMap
from tests.fakes import Clock

FEEDBACK = bytes.fromhex(Path(__file__).with_name("frames.txt").read_text().splitlines()[0])


def response(seq=1, status=0, profile=1, axis=1, marker=0xB2):
    header = b"\xa5\x1e\x00" + bytes([seq])
    header += bytes([crc8(header)])
    body = header + b"\x04\x03" + struct.pack("<6f6B", 1.1, 28, 0, .1, 0, .05,
                                              status, profile, axis, 1, 255, marker)
    return body + crc16(body).to_bytes(2, "little")


class PayloadTests(unittest.TestCase):
    def test_cli_defaults_selection_and_rejects_unsupported_modes(self):
        self.assertEqual(parse_args(["--teleop-preview"]).payload, "empty")
        self.assertEqual(parse_args(["--enable", "--teleop", "--payload", "2kg",
                                     "--follow-joints", "1", "all"]).payload, "2kg")
        self.assertEqual(debug_args(["--joint", "1"]).payload, "empty")
        good = debug_args(["--joint", "1", "--payload", "2kg", "--enable", "--free", "--scale", "1.05"])
        self.assertTrue(good.free)
        for args in (["--joint", "6"], ["--joint", "1", "--free"],
                     ["--joint", "1", "--enable", "--scale", "1.1"],
                     ["--joint", "1", "--payload", "2kg", "--enable", "--scale", "nan"]):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                debug_args(args)

    def test_wire_command_crc_and_split_reply_with_noise(self):
        p = frame(17, SET, "2kg", 1, (1.05, 28, .2, .1, 0, .05), -1)
        self.assertEqual(len(p), 39)
        self.assertEqual(p[5:7], b"\x03\x03")
        self.assertEqual(p[31:37], bytes([SET, 1, 1, 255, 0, 0xB2]))
        self.assertEqual(p[4], crc8(p[:4]))
        self.assertEqual(int.from_bytes(p[-2:], "little"), crc16(p[:-2]))
        decoder = ReplyDecoder()
        reply = response()
        self.assertEqual(decoder.feed(b"noiseCMD7_OK\r\n"+FEEDBACK+reply[:20]), [])
        messages = decoder.feed(reply[20:])
        self.assertEqual(len(messages), 1)
        self.assertEqual(messages[0]["profile"], 1)
        corrupt = reply[:-1] + bytes([reply[-1] ^ 1])
        self.assertEqual(decoder.feed(corrupt), [])

    def test_transaction_requires_applied_profile_ack_not_only_serial_write(self):
        clock = Clock()
        stream = Mock()
        stream.write.side_effect = len
        stream.read_available.side_effect = [response(seq=99), response(seq=1)]
        with patch.object(time, "monotonic", clock.monotonic), patch.object(time, "sleep", clock.sleep):
            reply = PayloadClient(stream, "2kg").transact(GET, 1)
        self.assertEqual(reply["seq"], 1)
        stream.read_available.side_effect = None
        stream.read_available.return_value = b""
        with patch.object(time, "monotonic", clock.monotonic), patch.object(time, "sleep", clock.sleep):
            with self.assertRaisesRegex(OSError, "回执"):
                PayloadClient(stream).select()
        for status, profile in ((2, 1), (0, 0)):
            stream.read_available.return_value = response(status=status, profile=profile, axis=0)
            with self.assertRaises(OSError):
                PayloadClient(stream, "2kg").select()

    def test_follow_frame_tags_profile_without_changing_targets_and_stops_on_reboot(self):
        actual = FeedbackDecoder().feed(FEEDBACK, 0)[0]
        for profile, code in (("empty", 0), ("2kg", 1)):
            session = GravityTeleop(JointMap(), (1,), send=True, payload=profile)
            session.stream = Mock()
            session.stream.write.side_effect = len
            session._write(actual.feedback.actual_rad, 2)
            packet = session.stream.write.call_args.args[0]
            self.assertEqual(packet[33:37], bytes([0xB2, code, 2, 0xA5]))
            self.assertEqual(struct.unpack_from("<6f", packet, 7), actual.feedback.actual_rad)
        session.latest_big = actual
        session.boot_id = actual.boot_id + 1
        with self.assertRaisesRegex(OSError, "重启"):
            session._check_big(0)

    def test_real_start_confirms_payload_before_worker_start(self):
        from types import SimpleNamespace
        import sys
        from types import ModuleType
        modules = {name: ModuleType(name) for name in ("serial", "serial.tools", "serial.tools.list_ports")}
        modules["serial.tools.list_ports"].comports = lambda: [SimpleNamespace(device="COM15", vid=0xFAED, pid=0x4873)]
        pending = [FEEDBACK]
        events = []
        stream = Mock()
        stream.read_available.side_effect = lambda: pending.pop(0) if pending else b""
        def write(packet):
            events.append("select")
            self.assertEqual(packet[31], SELECT)
            pending.append(response(seq=packet[3], axis=0))
            return len(packet)
        stream.write.side_effect = write
        session = GravityTeleop(JointMap(), (1,), send=True, payload="2kg", stream_factory=lambda *a: stream)
        session._run = lambda: events.append("worker")
        with patch.dict(sys.modules, modules), contextlib.redirect_stdout(io.StringIO()):
            session.start()
            session.close()
        self.assertEqual(events, ["select", "worker"])

    def test_standalone_debug_restores_hold_on_exit_and_preserves_profile(self):
        from types import SimpleNamespace, ModuleType
        import sys
        clock = Clock()
        events = []
        stream = Mock()
        feedback = FeedbackDecoder().feed(FEEDBACK, 0)[0]
        class Client:
            def __init__(self, stream, profile, receive):
                self.receive = receive
            def select(self):
                events.append("select")
            def transact(self, op, joint, *args, **kwargs):
                from communication.payload import SAMPLE, FREE, HOLD
                self.receive(FEEDBACK)
                events.append(op)
                if op == SAMPLE:
                    return dict(values=(-1.2, 0, 10, 0, 10, 28), direction=3, debug_axis=1)
                return dict(values=(1.1, 28, 0, .1, 0, .05), direction=1,
                            debug_axis=1 if op == FREE else 255)
        modules = {n: ModuleType(n) for n in ("serial", "serial.tools", "serial.tools.list_ports")}
        modules["serial.tools.list_ports"].comports = lambda: [SimpleNamespace(device="COM15", vid=0xFAED, pid=0x4873)]
        with patch.dict(sys.modules, modules), patch("communication.payload_debug.PayloadClient", Client), \
                patch("communication.payload_debug.HorcoStream", return_value=stream), \
                patch.object(time, "monotonic", clock.monotonic), patch.object(time, "sleep", clock.sleep), \
                contextlib.redirect_stdout(io.StringIO()):
            code = debug_main(["--enable", "--payload", "2kg", "--joint", "1", "--free", "--duration", ".1"])
        from communication.payload import FREE, HOLD
        self.assertEqual(code, 0)
        self.assertEqual(events[0], "select")
        self.assertIn(FREE, events)
        self.assertEqual(events[-1], HOLD)
        stream.close.assert_called_once()
