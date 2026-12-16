"""Wire layout, mixed-stream recovery and read-only arm integration."""

from binascii import crc_hqx
from dataclasses import replace
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from rm_comm.arm_bridge import ArmFeedbackSource, CommandTracker
from rm_comm.config import CommConfig, ROOT
from rm_comm.protocol import arm, referee
from rm_comm.protocol.stream import StreamDecoder
from rm_comm.protocol.vt13 import RemoteInput
from rm_comm.service import CommunicationService


def vt13_frame(byte_order="little"):
    # Neutral sticks, dial 364, S mode, pause, mouse X -3 and right click.
    word = 0x53A9 | (364 << 65) | (2 << 60) | (1 << 62)
    for offset in (16, 27, 38, 49):
        word |= 1024 << offset
    data = word.to_bytes(10, "little") + struct.pack("<hhhBH", -3, 5, -8, 4, 0x80)
    return data + crc_hqx(data, 0xFFFF).to_bytes(2, byte_order)


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.command = arm.ArmCommand(0xFFFFFFFF, 0x12345678, 0x09, True, (0.5, 5, 5, -0.25, 5, 5, 5))
        self.payload = arm.encode_command(self.command)

    def test_v1_command_bytes(self):
        expected = bytes.fromhex("524d0101ffffffff78563412090100000000003f0000000000000000000080be")
        self.assertEqual(self.payload, expected.ljust(60, b"\0"))
        self.assertEqual(arm.decode_command(self.payload).target_rad, (0.5, 0, 0, -0.25, 0, 0, 0))
        for offset in (2, 3, 12, 13, 14, 44):
            broken = bytearray(self.payload)
            broken[offset] = 0x80
            with self.subTest(offset=offset), self.assertRaises(ValueError):
                arm.decode_command(broken)
        with self.assertRaises(ValueError):
            arm.decode_command(self.payload[:59])
        with self.assertRaises(ValueError):
            arm.decode_command(self.payload[:16] + struct.pack("<f", float("nan")) + self.payload[20:])

    def test_vt13_and_referee_on_same_uart(self):
        command = referee.encode_frame(0x0311, self.payload, 7)
        embedded = referee.encode_frame(0x1234, vt13_frame(), 1)
        corrupt = command[:-1] + bytes((command[-1] ^ 0x80,))
        decoder = StreamDecoder(video=True)
        received = []
        for byte in b"noise" + corrupt + embedded + vt13_frame() + command:
            received.extend(decoder.feed(bytes((byte,))))
        self.assertEqual(len(received), 3)
        self.assertEqual(received[0].payload, vt13_frame())
        remote = received[1]
        self.assertIsInstance(remote, RemoteInput)
        self.assertEqual((remote.switch, remote.pause, remote.dial), (2, True, 364))
        self.assertEqual((remote.mouse_x, remote.mouse_right, remote.keyboard), (-3, True, 0x80))
        self.assertEqual(received[2].payload, self.payload)
        self.assertEqual(decoder.counts["bad_referee_frame"], 1)
        flipped = StreamDecoder(video=True, vt13_crc_byte_order="big")
        self.assertEqual(flipped.feed(vt13_frame("big")), [remote])

    def test_vt13_rejects_referee_crc(self):
        body = vt13_frame()[:-2]
        using_old_crc = body + referee.crc16(body).to_bytes(2, "little")
        decoder = StreamDecoder(video=True)
        self.assertEqual(decoder.feed(using_old_crc + vt13_frame())[0].dial, 364)
        self.assertEqual(decoder.counts["bad_vt13_frame"], 1)
        self.assertEqual((referee.crc8(b"123456789"), referee.crc16(b"123456789")), (0x0B, 0x6F91))

    def test_full_frame_round_trip_and_separate_freshness(self):
        service = CommunicationService(CommConfig())
        payload = struct.pack("<BB5HfB", 101, 2, 3, 4, 5, 6, 110, 17.0, 0b101)
        service.feed("referee", referee.encode_frame(0x0201, payload[:-4], 2), 0.0)
        service.feed("referee", referee.encode_frame(0x0201, payload, 3), 0.0)
        service.feed("video", vt13_frame() + referee.encode_frame(0x0311, self.payload, 4), 0.02)
        state = service.snapshot(0.19)
        self.assertIsNone(state["vt13"])
        self.assertTrue(state["arm_command"]["requested"])
        self.assertEqual(state["counts"]["invalid_referee_payload"], 1)
        self.assertEqual(state["referee"]["0x0201"]["chassis_power_limit_w"], 110)
        self.assertEqual(state["referee"]["0x0201"]["power_outputs"], 0b101)
        outgoing = service.feedback_frame(0.19)
        self.assertEqual(len(outgoing), 309)
        frame = referee.decode_frame(outgoing)
        self.assertEqual(frame.command_id, 0x0310)
        self.assertEqual(arm.decode_feedback(frame.payload)["command"]["session_id"], self.command.session_id)
        service.disconnect("video")
        self.assertIsNone(service.snapshot(0.20)["arm_command"])
        service.feed("video", referee.encode_frame(0x0311, self.payload, 5), 0.21)
        self.assertIsNone(service.snapshot(0.21)["arm_command"])

    def test_session_wrap_release_and_takeover(self):
        tracker = CommandTracker(0.1, 0x3F)
        self.assertTrue(tracker.submit(self.command, 0.0))
        self.assertFalse(tracker.submit(replace(self.command, session_id=5), 0.01))
        self.assertFalse(tracker.submit(replace(self.command, sequence=0, joint_mask=0x40), 0.02))
        self.assertTrue(tracker.submit(replace(self.command, sequence=0), 0.03))
        self.assertFalse(tracker.submit(self.command, 0.04))
        self.assertTrue(tracker.submit(replace(self.command, sequence=1, requested=False), 0.05))
        self.assertIsNone(tracker.active(0.05))
        self.assertTrue(tracker.submit(replace(self.command, session_id=5), 0.06))
        self.assertFalse(tracker.submit(replace(self.command, sequence=2), 0.30))
        self.assertIsNone(tracker.active(0.30))

    def test_truncated_long_frame_does_not_block_input_after_idle(self):
        service = CommunicationService(CommConfig())
        partial = referee.encode_frame(0x0310, bytes(300), 0)[:10]
        service.feed("video", partial, 0.0)
        service.feed("video", vt13_frame(), 0.11)
        status = service.snapshot(0.11)
        self.assertEqual(status["vt13"]["dial"], 364)
        self.assertEqual(status["uart_frames"]["video"]["partial_frame_timeouts"], 1)

    def test_cli_replay(self):
        with tempfile.TemporaryDirectory() as folder:
            recording = Path(folder) / "sample.jsonl"
            rows = [
                {"t": 0.01, "link": "video", "hex": vt13_frame().hex()},
                {"t": 0.02, "link": "video", "hex": referee.encode_frame(0x0311, self.payload, 1).hex()},
            ]
            recording.write_text("\n".join(map(json.dumps, rows)), encoding="utf-8")
            run = subprocess.run([sys.executable, "-m", "rm_comm", "replay", str(recording)],
                                 cwd=ROOT, check=True, capture_output=True, text=True)
        self.assertEqual(json.loads(run.stdout)["arm_command"]["sequence"], self.command.sequence)


class ArmBridgeTests(unittest.TestCase):
    def test_validity_masks_and_read_only_cleanup(self):
        controller = Mock()
        motors = [SimpleNamespace(axis=axis, can_id=axis, feedback_id=axis + 16, sdk_model="4310")
                  for axis in (0, 1, 6)]
        handles = [Mock() for _ in motors]
        controller.add_damiao_motor.side_effect = handles
        for config, handle in zip(motors, handles):
            state = SimpleNamespace(pos=config.axis + 0.5, fault_code=0, status_code=1,
                                    arbitration_id=config.feedback_id)
            handle.get_state_snapshot.return_value = SimpleNamespace(
                feedback_age_s=0.1 if config.axis != 1 else 0.6, state=state,
            )
        source = ArmFeedbackSource(controller, motors, {"encoder_zero_rad": [0] * 6, "position_sign": [-1] * 6},
                                   stale_after_s=0.5)
        feedback = source.read(1, None)
        self.assertEqual((feedback.encoder_mask, feedback.model_mask), (0x41, 0x01))
        self.assertEqual(feedback.model_rad[0], -0.5)
        self.assertEqual(feedback.encoder_rad[6], 6.5)
        source.close()
        controller.close_bus.assert_called_once()
        controller.shutdown.assert_not_called()
        for handle in handles:
            handle.request_feedback.assert_not_called()
            handle.enable.assert_not_called()
            handle.disable.assert_not_called()
