"""LAN and TLS streaming tests without robot hardware."""

import contextlib
import datetime
import io
import ipaddress
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

try:
    import grpc
    from cryptography import x509
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import rsa
except ImportError:
    grpc = None

from test_gravity_comp import Controller, isolated_trial_config
from test_read_angle import Clock
from test_teleop import J4, KEY, ZERO, wrist
from teleop_follow import AxisLimits


@unittest.skipIf(grpc is None, "requires the optional grpcio and cryptography packages")
class GrpcTeleopTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
        name = x509.Name([x509.NameAttribute(x509.NameOID.COMMON_NAME, "Teleop test")])
        now = datetime.datetime.now(datetime.timezone.utc)
        cls.cert = (x509.CertificateBuilder().subject_name(name).issuer_name(name)
                    .public_key(key.public_key()).serial_number(x509.random_serial_number())
                    .not_valid_before(now - datetime.timedelta(minutes=1))
                    .not_valid_after(now + datetime.timedelta(hours=1))
                    .add_extension(x509.BasicConstraints(ca=True, path_length=None), critical=True)
                    .add_extension(x509.SubjectAlternativeName(
                        [x509.IPAddress(ipaddress.IPv4Address("127.0.0.1"))]), critical=False)
                    .sign(key, hashes.SHA256()).public_bytes(serialization.Encoding.PEM))
        cls.private_key = key.private_bytes(serialization.Encoding.PEM,
                                            serialization.PrivateFormat.PKCS8,
                                            serialization.NoEncryption())

    def listen(self, port=0):
        from rm_comm.transport.teleop_grpc import GrpcServerLink, GrpcTargetReceiver

        server = GrpcServerLink(("127.0.0.1", port), "127.0.0.1", KEY, self.cert, self.private_key)
        self.addCleanup(server.close)
        return server, GrpcTargetReceiver(server, 0.25, J4)

    def connect(self, server, key=KEY):
        from rm_comm.transport.teleop_grpc import GrpcTargetSender

        sender = GrpcTargetSender(("127.0.0.1", server.port), key, self.cert)
        self.addCleanup(sender.close)
        return sender

    def until(self, check, seconds=4, *, message="gRPC condition not reached"):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            value = check()
            if value:
                return value
            time.sleep(0.005)
        self.fail(message)

    def target(self, receiver, sender, angle=0.05):
        def sample():
            sender.send(J4, wrist(angle))
            return receiver.poll()

        return self.until(sample)

    def release_to_arm(self, receiver, sender):
        def sample():
            sender.send(0, ZERO)
            receiver.poll()
            return receiver.released_session is not None

        self.until(sample)

    def test_authentication_and_new_press(self):
        server, receiver = self.listen()
        wrong_key = self.connect(server, bytes(32))
        self.assertIn("incorrect teleop key", self.until(lambda: wrong_key.failure))
        self.assertIsNone(receiver.poll())
        sender = self.connect(server)
        self.until(lambda: receiver.poll() or sender.ready)
        self.assertFalse(sender.send(J4, wrist(0.05)))
        self.assertIsNone(receiver.poll())
        self.release_to_arm(receiver, sender)
        self.assertAlmostEqual(self.target(receiver, sender).target_rad[4], 0.05)
        receiver.begin()
        sender.send(0, ZERO)
        sender.send(J4, wrist(0.07))
        with self.assertRaisesRegex(RuntimeError, "released"):
            self.until(lambda: self.poll_for_stop(receiver))

    @staticmethod
    def poll_for_stop(receiver):
        receiver.poll()
        return False

    def test_receiver_deadline_and_stream_disconnect(self):
        for disconnect in (False, True):
            with self.subTest(disconnect=disconnect):
                server, receiver = self.listen()
                sender = self.connect(server)
                self.release_to_arm(receiver, sender)
                self.target(receiver, sender)
                receiver.begin()
                if disconnect:
                    sender.close()
                with self.assertRaisesRegex(RuntimeError, "disconnected" if disconnect else "timed out"):
                    self.until(lambda: self.poll_for_stop(receiver))

    def test_server_restart_requires_release_before_sending(self):
        server, receiver = self.listen()
        sender = self.connect(server)
        self.release_to_arm(receiver, sender)
        self.target(receiver, sender)
        server.close()
        new_server, new_receiver = self.listen(server.port)
        self.until(lambda: new_receiver.poll() or (sender.ready and new_server.generation > 0))
        self.assertFalse(sender.send(J4, wrist(0.05)))
        self.assertIsNone(new_receiver.poll())
        self.release_to_arm(new_receiver, sender)
        self.assertAlmostEqual(self.target(new_receiver, sender).target_rad[4], 0.05)

    def test_typed_sender_interoperates_with_existing_grpc_stream(self):
        from communication.grpc_transport import GrpcTransport
        from shared.messages.joint_command import JointCommand

        server, receiver = self.listen()
        transport = GrpcTransport(self.connect(server))

        def release():
            transport.send(JointCommand(0, None, ZERO[:6], 0, False))
            receiver.poll()
            return receiver.released_session is not None

        def target():
            command = JointCommand(1, time.monotonic(), wrist(.125)[:6], J4, True)
            transport.send(command)
            return receiver.receive()

        self.until(release)
        received = self.until(target)
        self.assertEqual((received.target_rad[4], received.joint_mask), (.125, J4))
        self.assertIsNone(received.timestamp)

    def test_lan_rejects_other_source_addresses(self):
        from rm_comm.transport.teleop_grpc import GrpcServerLink, GrpcTargetSender

        with GrpcServerLink(("127.0.0.1", 0), "127.0.0.2") as server:
            with GrpcTargetSender(("127.0.0.1", server.port)) as sender:
                self.assertIn("unexpected teleop peer IPv4", self.until(lambda: sender.failure))
                self.assertIsNone(server.stream)

    def test_follow_cli_disables_j4_on_grpc_lan_disconnect(self):
        from follower_pc.hardware.large_arm_controller import run_follow
        from rm_comm.transport.teleop_grpc import GrpcServerLink, GrpcTargetSender

        ctrl = Controller(Clock())
        port_ready = threading.Event()
        port = None

        def listen(local, peer_ip):
            nonlocal port
            server = GrpcServerLink((local[0], 0), peer_ip)
            port = server.port
            port_ready.set()
            return server

        def operate():
            if not port_ready.wait(3):
                return
            with GrpcTargetSender(("127.0.0.1", port)) as sender:
                deadline = time.monotonic() + 4
                while not sender.send(0, ZERO) and time.monotonic() < deadline:
                    time.sleep(0.01)
                while not ctrl.comp_started and time.monotonic() < deadline:
                    sender.send(J4, wrist(0.02))
                    time.sleep(0.02)

        operator = threading.Thread(target=operate, daemon=True)
        out, err = io.StringIO(), io.StringIO()
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            limits = folder / "limits.json"
            limits.write_text(json.dumps({"J4": vars(AxisLimits(-0.3, 0.3, 0.12, 0.4, 0.3, 0.1))}),
                              encoding="utf-8")
            policy, tuning = isolated_trial_config(folder)
            args = ["--enable", "--network", "grpc-lan", "--transport", "dm-device",
                    "--bind-ip", "127.0.0.1", "--peer-ip", "127.0.0.1",
                    "--follow-config", str(limits), "--policy", str(policy),
                    "--tuning", str(tuning), "--hold-kp", "1", "--hold-kd", "0.1", "--follow-wait", "3",
                    "--duration", "2", "--ramp", "0.1", "j4"]
            with (patch("communication.factory.load_key", side_effect=AssertionError("LAN must not load a key")),
                  patch("communication.grpc_transport.GrpcServerLink", side_effect=listen),
                  contextlib.redirect_stdout(out), contextlib.redirect_stderr(err)):
                operator.start()
                code = run_follow(args, controller_factory=ctrl.open)
            operator.join(5)
        self.assertFalse(operator.is_alive())
        self.assertEqual(code, 2, out.getvalue())
        self.assertIn("gRPC stream disconnected", err.getvalue())
        events = [event for event in ctrl.events if event[0] in ("enable", "disable")]
        self.assertEqual(events, [("enable", 4), ("disable", 4)])
