"""gRPC LAN transport that keeps blocking network work off the CAN and UI loops."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import hmac
import secrets
import threading
import time

import grpc

from shared.protocol.v1 import AXES, COMMAND_SIZE, ArmCommand, encode_command
from . import teleop_wire_pb2 as wire, teleop_wire_pb2_grpc as rpc
from shared.protocol.codec import CHALLENGE, NONCE_SIZE, RECEIVE_BUDGET, TARGET, wire_target

KEY_HEADER = "arm-key-bin"
MAX_SAMPLE_AGE_S = 0.12
OPTIONS = (("grpc.enable_http_proxy", 0), ("grpc.enable_retries", 0),
           ("grpc.max_send_message_length", 1024), ("grpc.max_receive_message_length", 1024),
           ("grpc.so_reuseport", 0))


class GrpcServerLink(rpc.TeleopServicer):
    def __init__(self, local, peer_ip, key=None, cert=None, private_key=None):
        if (key is None) != (cert is None) or (key is None) != (private_key is None):
            raise ValueError("supply the shared key, TLS certificate and TLS private key together")
        self.peer_ip, self.key = peer_ip, key
        self.condition = threading.Condition()
        self.stream = None
        self.generation = 0
        self.incoming = deque()
        self.challenge = None
        self.closed = False
        self.executor = ThreadPoolExecutor(max_workers=4)
        self.server = grpc.server(self.executor, options=OPTIONS, maximum_concurrent_rpcs=4)
        rpc.add_TeleopServicer_to_server(self, self.server)
        try:
            address = f"{local[0]}:{local[1]}"
            if key is None:
                self.port = self.server.add_insecure_port(address)
            else:
                credentials = grpc.ssl_server_credentials(((private_key, cert),))
                self.port = self.server.add_secure_port(address, credentials)
            self.server.start()
        except BaseException:
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        with self.condition:
            if self.closed:
                return
            self.closed = True
            self._disconnect(self.stream)
        self.server.stop(0).wait()
        self.executor.shutdown(wait=True)

    def _disconnect(self, context):
        with self.condition:
            if context is not None and self.stream is context:
                self.stream = None
                self.generation += 1
                self.incoming.clear()
                self.challenge = None
                self.condition.notify_all()

    def _read_targets(self, requests, context):
        try:
            for target in requests:
                with self.condition:
                    if self.stream is not context:
                        return
                    if (len(target.nonce) != NONCE_SIZE or len(target.command) != COMMAND_SIZE
                            or len(self.incoming) >= RECEIVE_BUDGET):
                        # Closing the stream preserves the stop semantics if delivery falls behind.
                        return
                    self.incoming.append(target.nonce + target.command)
        except grpc.RpcError:
            pass
        finally:
            self._disconnect(context)

    def Exchange(self, request_iterator, context):
        if context.peer().rpartition(":")[0] != f"ipv4:{self.peer_ip}":
            context.abort(grpc.StatusCode.PERMISSION_DENIED, "unexpected teleop peer IPv4")
        if self.key is not None:
            keys = [value for name, value in context.invocation_metadata() if name == KEY_HEADER]
            if len(keys) != 1 or not hmac.compare_digest(keys[0], self.key):
                context.abort(grpc.StatusCode.UNAUTHENTICATED, "incorrect teleop key")
        with self.condition:
            if self.closed or self.stream is not None:
                context.abort(grpc.StatusCode.UNAVAILABLE, "teleop already has a stream or is closing")
            self.stream = context
            self.generation += 1
        try:
            if not context.add_callback(lambda: self._disconnect(context)):
                return
            threading.Thread(target=self._read_targets, args=(request_iterator, context),
                             daemon=True).start()
            while True:
                with self.condition:
                    self.condition.wait_for(lambda: self.stream is not context or self.challenge is not None)
                    if self.stream is not context:
                        return
                    challenge, self.challenge = self.challenge, None
                yield challenge
        finally:
            self._disconnect(context)

    def send(self, body):
        with self.condition:
            if self.stream is not None:
                self.challenge = wire.Challenge(nonce=body[len(CHALLENGE):])
                self.condition.notify_all()

    def receive(self, prefix, payload_size):
        assert prefix == TARGET and payload_size == NONCE_SIZE + COMMAND_SIZE
        with self.condition:
            targets = tuple(self.incoming)
            self.incoming.clear()
        return iter(targets)


class GrpcTargetSender:
    def __init__(self, peer, key=None, ca=None):
        if (key is None) != (ca is None):
            raise ValueError("supply the shared key and TLS CA certificate together")
        self.condition = threading.Condition()
        self.closed = threading.Event()
        self.attempt = None
        self.failure = None
        self.ready = False
        self.challenge = None
        self.release_pending = False
        self.released = False
        self.target = None
        address = f"{peer[0]}:{peer[1]}"
        if key is None:
            self.channel = grpc.insecure_channel(address, OPTIONS)
        else:
            self.channel = grpc.secure_channel(address, grpc.ssl_channel_credentials(ca), OPTIONS)
        self.stub = rpc.TeleopStub(self.channel)
        self.metadata = () if key is None else ((KEY_HEADER, key),)
        self.worker = threading.Thread(target=self._connect, daemon=True)
        self.worker.start()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        with self.condition:
            self.closed.set()
            self.condition.notify_all()
        self.channel.close()
        self.worker.join()

    def send(self, mask, angles, *, sampled_at=None):
        with self.condition:
            if not self.ready or self.closed.is_set() or (mask and not self.released):
                return False
            if mask:
                self.target = (mask, tuple(angles), time.monotonic() if sampled_at is None else sampled_at)
            else:
                self.target = None
                self.release_pending = self.released = True
            self.condition.notify_all()
        return True

    def _requests(self, attempt):
        sequence, session = 0, secrets.randbits(32)
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.closed.is_set() or self.attempt is not attempt
                                        or self.challenge is not None
                                        and (self.release_pending or self.target is not None))
                if self.closed.is_set() or self.attempt is not attempt:
                    return
                nonce, received_at = self.challenge
                if self.release_pending:
                    mask, angles = 0, (0.0,) * AXES
                    self.release_pending = False
                else:
                    mask, angles, sampled = self.target
                    self.target = None
                    # A queued angle cannot become fresh by borrowing a newer challenge.
                    if sampled < received_at or time.monotonic() - sampled >= MAX_SAMPLE_AGE_S:
                        continue
                self.challenge = None
            command = ArmCommand(sequence, session, mask, bool(mask), angles)
            yield wire.Target(nonce=nonce, command=encode_command(command))
            sequence = (sequence + 1) & 0xFFFFFFFF

    def _connect(self):
        while not self.closed.is_set():
            with self.condition:
                attempt = self.attempt = object()
                self.ready = self.release_pending = self.released = False
                self.challenge = self.target = None
            call = None
            try:
                call = self.stub.Exchange(self._requests(attempt), metadata=self.metadata)
                for challenge in call:
                    if len(challenge.nonce) != NONCE_SIZE:
                        break
                    with self.condition:
                        self.ready = True
                        self.failure = None
                        self.challenge = (challenge.nonce, time.monotonic())
                        self.condition.notify_all()
            except grpc.RpcError as exc:
                with self.condition:
                    if not self.closed.is_set():
                        self.failure = exc.details()
                if exc.code() in (grpc.StatusCode.UNAUTHENTICATED, grpc.StatusCode.PERMISSION_DENIED):
                    return
            finally:
                with self.condition:
                    self.ready = False
                    self.attempt = None
                    self.condition.notify_all()
                if call is not None:
                    call.cancel()
            self.closed.wait(0.25)


class GrpcTransport:
    """Typed command sender backed by the deployed gRPC client."""

    def __init__(self, sender):
        self.sender = sender

    @property
    def failure(self):
        return self.sender.failure

    def send(self, command):
        return self.sender.send(*wire_target(command), sampled_at=command.timestamp)

    def close(self):
        self.sender.close()
