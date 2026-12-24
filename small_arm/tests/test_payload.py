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
from communication.payload import frame, PayloadClient, ReplyDecoder, SELECT, SET, GET, SWITCH
from communication.gripper import GripperKeyboard, CLOSE, OPEN
from tests.test_gripper import Console
from tests.test_gravity_teleop import Stream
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
    def test_payload_keys_leave_gripper_action_unchanged(self):
        console = Console()
        keyboard = GripperKeyboard(console)
        with contextlib.redirect_stdout(io.StringIO()):
            console.keys = ["C", "E"]
            keyboard.poll()
            self.assertEqual(keyboard.action, CLOSE)
            self.assertEqual(keyboard.payload_request, "empty")
            console.keys = ["L"]
            keyboard.poll()
            self.assertEqual(keyboard.action, CLOSE)
            self.assertEqual(keyboard.payload_request, "2kg")

    def test_live_switch_keeps_follow_origin_gripper_and_waits_for_new_pose(self):
        clock, stream, console = Clock(), Stream(), Console()
        session = GravityTeleop(JointMap(), (1,), send=True, payload="2kg", gripper_keyboard=True)
        session.stream, session.keyboard = stream, GripperKeyboard(console)
        with patch.object(time, "monotonic", clock.monotonic), contextlib.redirect_stdout(io.StringIO()):
            def tick(now, pose=0, reply=None, telemetry=True):
                clock.now = now
                if telemetry:
                    stream.pending.append(FEEDBACK)
                if reply:
                    stream.pending.append(reply)
                session.update(dict(encoder_rad=[pose]*6, ages_s=[.001]*6))
                session._tick()
            console.keys=["C"]
            tick(0)
            original_small, original_big = session.small_start, session.big_start
            console.keys=["E"]
            tick(.05)
            seq=session.payload_switch["seq"]
            self.assertEqual(session.payload,"2kg")
            switch_packets=[p for p in stream.writes if p[5:7]==b"\x03\x03"]
            self.assertEqual(switch_packets[-1][31:33],bytes([SWITCH,0]))
            self.assertEqual(stream.writes[-1][31],CLOSE)
            self.assertEqual(stream.writes[-1][35],0) # no arm motion while switching
            tick(.10,pose=1,reply=response(seq=seq,status=4,profile=0,axis=0))
            self.assertEqual(session.payload,"2kg")
            self.assertEqual(stream.writes[-1][35],0)
            # A stale sequence and an unrelated joint cannot confirm this switch.
            tick(.15,pose=2,reply=response(seq=(seq+1)%256,profile=0,axis=0))
            self.assertIsNotNone(session.payload_switch)
            tick(.20,pose=3,reply=response(seq=seq,profile=0,axis=0))
            self.assertEqual(session.payload,"empty")
            self.assertEqual(stream.writes[-1][35],0) # completion alone is insufficient
            tick(.25,pose=4)
            packet=stream.writes[-1]
            actual=session.latest_big.feedback.actual_rad
            self.assertIs(session.small_start, original_small)
            self.assertIs(session.big_start, original_big)
            self.assertAlmostEqual(struct.unpack_from("<6f",packet,7)[1],original_big[1]+4,places=6)
            self.assertIsNone(session.payload_handoff)
            self.assertEqual(packet[31],CLOSE)
            self.assertEqual(packet[33:37],bytes([0xB2,0,2,0xA5]))
            tick(.30,pose=4.1)
            self.assertAlmostEqual(struct.unpack_from("<6f",stream.writes[-1],7)[1],actual[1]+4.1,places=6)
            # Reverse switch: an OPEN request during transition remains an OPEN.
            console.keys=["L","O"]
            tick(.35,pose=4.1)
            self.assertEqual(session.payload_switch["profile"],"2kg")
            self.assertEqual(stream.writes[-1][31],OPEN)
            self.assertEqual(stream.writes[-1][35],0)
            reverse_seq=session.payload_switch["seq"]
            tick(.85,pose=4.1,reply=response(seq=reverse_seq,profile=1,axis=0))
            tick(.90,pose=4.1)
            self.assertIs(session.small_start, original_small)
            self.assertIs(session.big_start, original_big)
            self.assertAlmostEqual(struct.unpack_from("<6f",stream.writes[-1],7)[1],actual[1]+4.1,places=6)

    def test_handoff_polls_until_fresh_telemetry_and_does_not_recapture_drift(self):
        clock, stream = Clock(), Stream()
        session = GravityTeleop(JointMap(), (1,), send=True, payload="empty")
        session.stream = stream
        with patch.object(time,"monotonic",clock.monotonic),contextlib.redirect_stdout(io.StringIO()):
            def tick(now, feedback=None):
                clock.now=now
                if feedback is not None:
                    stream.pending.append(feedback)
                session.update(dict(encoder_rad=[.25]*6,ages_s=[.001]*6))
                session._tick()
            tick(0)
            original_small,original_big=session.small_start,session.big_start
            session._request_payload("2kg",.01)
            tick(.01)
            seq=session.payload_switch["seq"]
            clock.now=.51
            session._receive_data(FEEDBACK+response(seq=seq,profile=1,axis=0))
            # Telemetry received alongside the ACK is not newer than the ACK
            # and cannot resume arm targets.
            for now in (.52,.58,.64,.70):
                tick(now)
                self.assertEqual(stream.writes[-1][35],0)
                self.assertIsNotNone(session.payload_handoff)
            polls=[p for p in stream.writes if p[5:7]==b"\x03\x03"]
            self.assertGreaterEqual(len(polls),4)
            clock.now=.71
            session._receive_data(response(seq=seq,profile=1,axis=0))
            self.assertEqual(session.resume_after,.51) # repeated ACK cannot restart waiting
            drift=bytearray(FEEDBACK)
            struct.pack_into("<f",drift,24+4,original_big[1]+.3)
            drift[-2:]=crc16(drift[:-2]).to_bytes(2,"little")
            tick(.72,bytes(drift))
            self.assertIsNone(session.payload_handoff)
            self.assertIs(session.small_start,original_small)
            self.assertIs(session.big_start,original_big)
            self.assertAlmostEqual(struct.unpack_from("<6f",stream.writes[-1],7)[1],original_big[1])

    def test_same_confirmed_profile_does_not_pause_reset_or_send_switch(self):
        clock,stream,console=Clock(),Stream(),Console()
        session=GravityTeleop(JointMap(),(1,),send=True,payload="2kg",gripper_keyboard=True)
        session.stream,session.keyboard=stream,GripperKeyboard(console)
        session.payload_confirmed=True
        with patch.object(time,"monotonic",clock.monotonic),contextlib.redirect_stdout(io.StringIO()):
            session.update(dict(encoder_rad=[0]*6,ages_s=[.001]*6))
            session._tick()
            original_small,original_big=session.small_start,session.big_start
            clock.now=.05
            stream.pending.append(FEEDBACK)
            console.keys=["L","C"]
            session.update(dict(encoder_rad=[.2]*6,ages_s=[.001]*6))
            session._tick()
            self.assertIsNone(session.payload_switch)
            self.assertIsNone(session.resume_after)
            self.assertIs(session.small_start,original_small)
            self.assertIs(session.big_start,original_big)
            self.assertTrue(all(p[5:7]==b"\x02\x03" for p in stream.writes))
            self.assertEqual(stream.writes[-1][31],CLOSE)
            self.assertEqual(stream.writes[-1][35],2)
            self.assertAlmostEqual(struct.unpack_from("<6f",stream.writes[-1],7)[1],original_big[1]+.2,places=6)

    def test_gripper_only_does_not_assume_board_profile_before_first_confirmation(self):
        session=GravityTeleop(JointMap(),(),send=True,gripper_keyboard=True,gripper_only=True)
        with contextlib.redirect_stdout(io.StringIO()):
            session._request_payload("empty",0)
        self.assertIsNotNone(session.payload_switch)

    def test_switch_preview_rejection_timeout_and_gripper_only(self):
        clock, stream, console = Clock(), Stream(), Console()
        session=GravityTeleop(JointMap(),(),send=False,gripper_keyboard=True,gripper_only=True)
        session.stream,session.keyboard=stream,GripperKeyboard(console)
        with patch.object(time,"monotonic",clock.monotonic),contextlib.redirect_stdout(io.StringIO()):
            console.keys=["L"]
            session._tick()
            self.assertEqual(session.payload,"2kg")
            self.assertEqual(stream.writes,[])
            session.send=True
            console.keys=["E"]
            session._tick()
            pending=session.payload_switch
            self.assertEqual(stream.writes[-1][35],0)
            with self.assertRaisesRegex(OSError,"拒绝"):
                session._receive_data(response(seq=pending["seq"],status=2,profile=0,axis=0))
            self.assertEqual(session.payload,"2kg")
            clock.now=2.1
            stream.pending.append(FEEDBACK)
            with self.assertRaisesRegex(OSError,"回执超时"):
                session._tick()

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
