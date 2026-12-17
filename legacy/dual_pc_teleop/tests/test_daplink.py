"""Run the Python master against the real C stream endpoint, with no board or motors."""

import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from types import SimpleNamespace
from contextlib import redirect_stdout
from io import StringIO

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from communication.daplink_transport import DaplinkTransport
from communication.daplink_serial import check_link, loopback, select_port
from master_pc.control.master_controller import MasterController
from master_pc.mapping.joint_mapper import JointMap
from shared.messages.joint_command import JointCommand
from shared.messages.joint_state import JointState, ZERO_RAD
from shared.protocol.arm_stream import FeedbackDecoder, FRAME_SIZE, command_frame, decode_feedback
from shared.protocol.crc import crc16

J4 = 1 << 4
ANGLES = (0., 0., 0., 0., .125, 0.)


def target(sequence, timestamp=0.0):
    return JointCommand(sequence, timestamp, ANGLES, J4, True)


def release(sequence):
    return JointCommand(sequence, None, ZERO_RAD, 0, False)


def compiler_path():
    if os.environ.get("CC"):
        return os.environ["CC"]
    for name in ("gcc", "clang", "cc"):
        if path := shutil.which(name):
            return path
    mingw = Path("C:/msys64/ucrt64/bin/gcc.exe")
    return str(mingw) if mingw.is_file() else None


class FirmwareTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = compiler_path()
        if not compiler:
            raise unittest.SkipTest("set CC to a GCC or Clang executable to run the C link tests")
        folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(folder.cleanup)
        cls.exe = Path(folder.name) / ("arm_link_host.exe" if os.name == "nt" else "arm_link_host")
        env = os.environ.copy()
        if os.name == "nt":
            env["PATH"] = str(Path(compiler).parent) + os.pathsep + env["PATH"]
        subprocess.run([compiler, "-std=c11", "-pedantic", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", "follower_firmware", "tests/arm_link_host.c", "follower_firmware/arm_link.c",
                        "-o", str(cls.exe)], cwd=ROOT, env=env, check=True, timeout=30)

    def setUp(self):
        self.board = subprocess.Popen([str(self.exe)], text=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.addCleanup(self.close_board)
        self.now = 0
        self.writes = []
        self.pc = DaplinkTransport(self.write, clock=lambda: self.now / 1000)

    def close_board(self):
        self.board.stdin.close()
        try:
            self.assertEqual(self.board.wait(timeout=3), 0)
        finally:
            if self.board.poll() is None:
                self.board.kill()
                self.board.wait()
            self.board.stdout.close()

    def exchange(self, event):
        self.board.stdin.write(event + "\n")
        self.board.stdin.flush()
        result = self.board.stdout.readline().strip()
        self.assertTrue(result, event)
        return result

    def write(self, data):
        self.writes.append(data)
        self.assertEqual(self.exchange(f"R {self.now} {len(data)} {data.hex()}"), "OK")
        return len(data)

    def frame(self, valid=J4, fault=0):
        return bytes.fromhex(self.exchange(f"F {self.now} {valid} {fault} -0.25"))

    def feedback(self, **fields):
        frame = self.frame(**fields)
        self.assertEqual(len(frame), FRAME_SIZE)
        messages = self.pc.feed(frame[:11]) + self.pc.feed(frame[11:])
        self.assertEqual(len(messages), 1)
        return messages[0]

    def poll(self):
        valid, mask, sequence, angle = self.exchange(f"P {self.now}").split()
        return int(valid), int(mask), int(sequence), float(angle)

    def check_stopped(self):
        self.assertEqual(self.poll(), (0, 0, 0, 0.0))

    def ready(self, sequence=0):
        self.feedback()
        self.assertTrue(self.pc.send(release(sequence)))
        message = self.feedback()
        self.assertEqual((message.feedback.state, message.acknowledged), ("ready", sequence))
        return message

    def test_serial_probe_with_fragmented_h723_feedback(self):
        self.assertEqual(self.exchange("B 27 63"), "1")
        self.next_at = 50
        self.tail = b""

        def read():
            if self.tail:
                tail, self.tail = self.tail, b""
                return tail
            if self.now < self.next_at:
                return b""
            self.next_at += 50
            data = bytes.fromhex(self.exchange(f"T {self.now}"))
            self.tail = data[19:]
            return data[:19]

        def tick(seconds):
            self.now += round(seconds*1000)

        stream = SimpleNamespace(read_available=read, write=self.write)
        with redirect_stdout(StringIO()):
            count = check_link(stream, 1, clock=lambda: self.now/1000, sleep=tick)
        self.assertGreater(count, 12)
        self.assertEqual(count, len(self.writes))
        self.assertTrue(all(frame[24:72] == bytes(48) for frame in self.writes))
        self.check_stopped()
        stream.write = len
        with self.assertRaisesRegex(OSError, "只收到"), redirect_stdout(StringIO()):
            check_link(stream, 1, clock=lambda: self.now/1000, sleep=tick)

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

    def test_master_mapping_feedback_and_release(self):
        master = MasterController(JointMap.flipped(), self.pc, [4])
        self.assertEqual(self.feedback().feedback.state, "wait_release")
        self.assertFalse(master.publish(JointState(0, ANGLES, J4), True)[2])
        self.check_stopped()
        master.release()
        self.feedback()
        self.assertTrue(master.publish(JointState(0, ANGLES, J4), True)[2])
        self.assertEqual(self.poll(), (1, J4, 2, -.125))
        reply = self.feedback()
        self.assertEqual(reply.active_mask, J4)
        self.assertEqual(reply.feedback.state, "tracking")
        self.assertEqual(reply.feedback.actual_rad[4], -.25)
        self.assertEqual(reply.feedback.target_rad[4], -.125)
        master.release()
        self.check_stopped()
        self.assertFalse(self.pc.send(target(4)))
        self.assertEqual(self.feedback().feedback.state, "ready")
        self.assertTrue(self.pc.send(target(5)))
        self.pc.close()
        self.pc.close()
        self.check_stopped()

    def test_queued_feedback_before_release_does_not_hide_ack(self):
        self.feedback()
        queued = self.frame()
        self.now = 25
        self.assertTrue(self.pc.send(release(0)))
        self.now = 50
        self.assertEqual(self.pc.feed(queued)[0].feedback.state, "wait_release")
        self.assertFalse(self.pc.send(target(1, .05)))
        self.assertEqual(self.feedback().acknowledged, 0)
        self.assertTrue(self.pc.send(target(2, .05)))
        self.assertEqual(self.poll(), (1, J4, 2, .125))

    def test_timeout_including_uint32_clock_and_sequence_wrap(self):
        self.now = 0xFFFFFFC0
        reply = self.ready(0xFFFFFFFF)
        self.assertTrue(self.pc.send(target(0, self.now / 1000)))
        original = self.writes[-1]
        self.now = (self.now + 249) & 0xFFFFFFFF
        self.assertEqual(self.poll(), (1, J4, 0, .125))
        self.now += 1
        self.check_stopped()
        self.write(original)
        self.write(command_frame(target(1), boot_id=reply.boot_id, ticket=reply.ticket,
                                 session_id=self.pc.session_id))
        self.check_stopped()
        self.assertEqual(self.feedback().feedback.state, "expired")

    def test_delayed_command_and_replay_cannot_extend_deadline(self):
        reply = self.ready()
        command = command_frame(target(1), boot_id=reply.boot_id, ticket=reply.ticket,
                                session_id=self.pc.session_id)
        self.now = 190
        self.write(command)
        self.assertEqual(self.poll(), (1, J4, 1, .125))
        newer = self.feedback()
        self.now = 240
        for session, sequence in ((self.pc.session_id, 1), (self.pc.session_id, 0),
                                  (self.pc.session_id ^ 1, 2)):
            self.write(command_frame(target(sequence), boot_id=newer.boot_id, ticket=newer.ticket,
                                     session_id=session))
        self.assertEqual(self.poll(), (1, J4, 1, .125))
        self.now = 250
        self.check_stopped()
        self.write(command_frame(target(3), boot_id=newer.boot_id, ticket=newer.ticket,
                                 session_id=self.pc.session_id))
        self.check_stopped()
        self.assertEqual(self.feedback().feedback.state, "expired")
        self.assertTrue(self.pc.send(release(4)))
        self.feedback()
        self.assertTrue(self.pc.send(target(5, .25)))
        self.assertEqual(self.poll(), (1, J4, 5, .125))

    def test_all_six_axes_and_stream_history(self):
        self.assertEqual(self.exchange("B 0 63"), "0")
        self.assertEqual(self.exchange("B 7 64"), "0")
        self.assertEqual(self.exchange("B 7 63"), "1")
        self.feedback(valid=63)
        self.assertTrue(self.pc.send(release(0)))
        ready = self.feedback(valid=63)
        six = (.25, -.25, .375, -.5, .125, .75)
        for sequence in range(1, 41):
            self.now += 50
            command = JointCommand(sequence, self.now / 1000, six, 63, True)
            self.assertTrue(self.pc.send(command))
            message = self.feedback(valid=63)
            self.assertEqual((message.active_mask, message.acknowledged), (63, sequence))
            self.assertEqual(message.feedback.target_rad, six)
        self.write(command_frame(release(41), session_id=self.pc.session_id, boot_id=ready.boot_id,
                                 ticket=ready.ticket))
        self.assertEqual(self.poll(), (1, 63, 40, .125))
        self.assertTrue(self.pc.send(release(42)))
        self.check_stopped()

    def test_reboot_requires_release_even_when_ticket_numbers_repeat(self):
        first = self.ready()
        self.assertTrue(self.pc.send(target(1)))
        previous = self.writes[-1]
        self.assertEqual(self.exchange("B 8 16"), "1")
        message = self.ready(sequence=2)
        self.assertEqual(first.ticket, message.ticket)
        self.assertNotEqual(first.boot_id, message.boot_id)
        self.write(previous)
        self.check_stopped()
        self.assertTrue(self.pc.send(target(3)))
        self.assertEqual(self.poll(), (1, J4, 3, .125))

    def test_bad_crc_reserved_bytes_wrong_axis_nan_and_fragment_recovery(self):
        reply = self.ready()
        good = command_frame(target(1), boot_id=reply.boot_id, ticket=reply.ticket,
                             session_id=self.pc.session_id)
        bad_crc = good[:-1] + bytes([good[-1] ^ 1])
        self.write(b"noise" + bad_crc + good[:21])
        self.check_stopped()
        for offset, value in ((24, b"\x01"), (26, b"\x01"), (44, struct.pack("<f", float("nan"))),
                              (52, b"\x01"), (66, b"\x01")):
            bad = bytearray(good[:-2])
            bad[offset:offset + len(value)] = value
            self.write(bad + struct.pack("<H", crc16(bad)))
            self.check_stopped()
        for byte in good:
            self.write(bytes([byte]))
        self.assertEqual(self.poll(), (1, J4, 1, .125))
        self.write(good + good)
        self.assertEqual(self.poll(), (1, J4, 1, .125))

    def test_fault_disarms_and_reboot_rejects_buffered_bytes(self):
        self.ready()
        self.assertTrue(self.pc.send(target(1)))
        old = self.writes[-1]
        self.assertEqual(self.feedback(fault=7).feedback.fault_code, 7)
        self.check_stopped()
        self.assertEqual(self.feedback().feedback.state, "wait_release")
        self.assertFalse(self.pc.send(target(2)))
        self.assertTrue(self.pc.send(release(3)))
        self.feedback()
        self.assertTrue(self.pc.send(target(4)))
        self.assertEqual(self.feedback(valid=0).feedback.state, "fault")
        self.check_stopped()
        self.assertEqual(self.exchange("B 42 16"), "1")
        self.feedback()
        self.write(old)
        self.assertFalse(self.pc.send(target(5)))
        self.check_stopped()

    def test_partial_write_and_expired_feedback(self):
        self.ready()
        self.now = 125
        self.assertFalse(self.pc.send(target(1, 0)))
        self.now = 250
        self.assertFalse(self.pc.send(release(2)))
        self.check_stopped()
        sender = DaplinkTransport(lambda data: len(data) - 1)
        sender.feed(self.frame())
        with self.assertRaisesRegex(OSError, "incomplete"):
            sender.send(release(0))

    def test_feedback_resync_and_duplicate_filter(self):
        first, second = self.frame(), self.frame()
        decoder = FeedbackDecoder()
        damaged = bytearray(first)
        damaged[49] ^= 1
        data = b"garbage" + damaged + first + second
        self.assertEqual([x.ticket for x in decoder.feed(data, 0)], [1, 2])
        self.assertEqual(decoder.invalid_frames, 1)
        self.assertEqual(decode_feedback(second, 0).feedback.actual_rad[4], -.25)
        self.assertEqual(len(self.pc.feed(second + first + second)), 1)


if __name__ == "__main__":
    if not compiler_path():
        sys.exit("Set CC to the path of GCC or Clang to run the C link tests.")
    unittest.main(verbosity=2)
