"""Validate fresh targets and manage follower engagement across link restarts."""

from collections import deque
import secrets
import time

from follower_pc.safety.timeout_guard import TimeoutGuard
from shared.protocol.codec import CHALLENGE, COMMAND_SIZE, NONCE_SIZE, TARGET, decode_wire_command
from shared.protocol.command_tracker import CommandTracker


class TargetReceiver:
    def __init__(self, link, timeout_s, mask, *, require_release=False, clock=None):
        self.link, self.timeout_s = link, timeout_s
        self.clock = clock or time.monotonic
        self.tracker = CommandTracker(timeout_s, mask, allow_new_release=require_release)
        self.mask = mask
        self.require_release = require_release
        self.released_session = None
        self.challenges = deque()
        self.timeout = TimeoutGuard(timeout_s)
        self.started = False

    @property
    def deadline(self):
        return self.timeout.deadline

    def close(self):
        self.link.close()

    def poll(self):
        return self.receive()

    def receive(self):
        now = self.clock()
        if self.started and not self.timeout.active(now):
            raise RuntimeError("remote target timed out")
        while self.challenges and self.challenges[0][1] + self.timeout_s <= now:
            self.challenges.popleft()
        if not self.challenges or now - self.challenges[-1][1] >= min(0.05, self.timeout_s / 4):
            nonce = secrets.token_bytes(NONCE_SIZE)
            self.link.send(CHALLENGE + nonce)
            self.challenges.append((nonce, now))
        issued_at = dict(self.challenges)
        for payload in self.link.receive(TARGET, NONCE_SIZE + COMMAND_SIZE):
            issued = issued_at.get(payload[:NONCE_SIZE])
            now = self.clock()
            if self.started and not self.timeout.active(now):
                raise RuntimeError("remote target timed out")
            if issued is None or not self.timeout.fresh(issued, now):
                continue
            try:
                command = decode_wire_command(payload[NONCE_SIZE:])
            except ValueError:
                continue
            if command.requested and (command.joint_mask != self.mask or
                                      self.require_release and command.session_id != self.released_session):
                continue
            if self.tracker.submit(command, now):
                if not command.requested:
                    if self.started:
                        self.timeout.clear()
                        raise RuntimeError("remote operator released control")
                    self.released_session = command.session_id
                self.timeout.renew(issued)
        return self.current()

    def current(self):
        now = self.clock()
        return self.tracker.active(now) if self.timeout.active(now) else None

    def begin(self):
        command = self.receive()
        if command is None:
            raise RuntimeError("no fresh remote target to begin following")
        self.started = True
        return command


class GrpcTargetReceiver(TargetReceiver):
    def __init__(self, link, timeout_s, mask):
        super().__init__(link, timeout_s, mask, require_release=True)
        self.generation = link.generation

    def _check_stream(self):
        generation = self.link.generation
        if generation == self.generation:
            return False
        self.generation = generation
        self.challenges.clear()
        self.tracker.clear()
        self.released_session = None
        self.timeout.clear()
        if self.started:
            raise RuntimeError("remote gRPC stream disconnected")
        return True

    def receive(self):
        self._check_stream()
        command = super().receive()
        return None if self._check_stream() else command


def open_receiver(args, link, axes, *, require_release=False):
    mask = sum(1 << axis for axis in set(axes))
    timeout_s = args.timeout_ms / 1000
    if args.network == "udp":
        return TargetReceiver(link, timeout_s, mask, require_release=require_release)
    return GrpcTargetReceiver(link, timeout_s, mask)
