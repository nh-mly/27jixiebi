"""Independent serial and packet tests with a fixed firmware response."""
import unittest
from types import SimpleNamespace
from contextlib import redirect_stdout
from io import StringIO
from communication.daplink_serial import select_port, loopback
from communication.protocol import FeedbackDecoder, command_frame
from communication.messages.joint_command import JointCommand
from communication.messages.joint_state import ZERO_RAD
from pathlib import Path


class LinkTests(unittest.TestCase):
    def setUp(self):
        self.now = 0

    def test_protocol_vectors(self):
        feedback, release, ready = [bytes.fromhex(x) for x in
            Path(__file__).with_name("frames.txt").read_text().splitlines()]
        decoder = FeedbackDecoder()
        self.assertEqual(decoder.feed(feedback[:20], 0.), [])
        reply, ack = decoder.feed(feedback[20:] + ready, .05)
        self.assertEqual((reply.boot_id, reply.ticket), (27, 1))
        self.assertEqual((ack.feedback.state, ack.session_id, ack.acknowledged), ("ready", 12, 1))
        self.assertEqual(command_frame(JointCommand(1,None,ZERO_RAD,0,False),
                                       session_id=12,boot_id=27,ticket=1), release)
        self.assertEqual(decoder.feed(ready[:-1]+bytes([ready[-1]^1]), .1), [])

    def test_serial_port_filter(self):
        dm = SimpleNamespace(device="COM12", vid=0x34b7, pid=0x6877)
        dap = SimpleNamespace(device="COM15", vid=0xfaed, pid=0x4873)
        self.assertEqual(select_port([dap, dm]), "COM15")
        with self.assertRaises(OSError):
            select_port([dap, dm], "COM12")
        with self.assertRaises(OSError):
            select_port([dap, dap])

    def test_loopback_ignores_noise_and_rejects_corrupted_packet(self):
        queue = []

        def write(data):
            self.assertEqual(len(data), 74)
            queue.extend([b"noise" + data[:13], data[13:] if not corrupt else data[14:]])
            return len(data)

        def tick(seconds):
            self.now += round(seconds * 1000)

        stream = SimpleNamespace(write=write, read_available=lambda: queue.pop(0) if queue else b"")
        corrupt = False
        with redirect_stdout(StringIO()):
            self.assertGreater(loopback(stream, 1, clock=lambda: self.now / 1000, sleep=tick), 10)
        corrupt = True
        with redirect_stdout(StringIO()), self.assertRaises(OSError):
            loopback(stream, 1, clock=lambda: self.now / 1000, sleep=tick)
