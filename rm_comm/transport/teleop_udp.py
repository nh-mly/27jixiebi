"""Point-to-point LAN transport for authenticated, short-lived arm requests."""

from collections import deque
import hmac
from ipaddress import IPv4Address
import os
import secrets
import socket
import time

from ..arm_bridge import CommandTracker
from ..protocol.arm import COMMAND_SIZE, ArmCommand, decode_command, encode_command

CHALLENGE = b"RMT1?"
TARGET = b"RMT1!"
NONCE_SIZE = 16
TAG_SIZE = 32
RECEIVE_BUDGET = 32


def endpoint(host, port):
    address = IPv4Address(host)
    if address.is_unspecified or address.is_multicast or not 1 <= port <= 65535:
        raise ValueError("use an explicit unicast IPv4 address and port 1..65535")
    return str(address), port


def load_key():
    try:
        key = bytes.fromhex(os.environ.get("ARM_TELEOP_KEY", ""))
    except ValueError as exc:
        raise ValueError("ARM_TELEOP_KEY must contain 64 hexadecimal digits") from exc
    if len(key) != 32:
        raise ValueError("set the same 32-byte hexadecimal ARM_TELEOP_KEY on both computers")
    return key


class DatagramLink:
    def __init__(self, local, peer, key):
        self.peer, self.key = peer, key
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.bind(local)
            self.socket.setblocking(False)
        except BaseException:
            self.socket.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        self.socket.close()

    def send(self, body):
        packet = body + hmac.digest(self.key, body, "sha256")
        try:
            self.socket.sendto(packet, self.peer)
        except (BlockingIOError, ConnectionResetError, ConnectionRefusedError):
            # UDP can drop a packet. The receiver's deadline still applies.
            pass

    def receive(self, prefix, payload_size):
        for _ in range(RECEIVE_BUDGET):
            try:
                packet, source = self.socket.recvfrom(256)
            except (BlockingIOError, ConnectionResetError, ConnectionRefusedError):
                return
            if (source != self.peer or len(packet) != len(prefix) + payload_size + TAG_SIZE
                    or not packet.startswith(prefix)):
                continue
            body, tag = packet[:-TAG_SIZE], packet[-TAG_SIZE:]
            if hmac.compare_digest(tag, hmac.digest(self.key, body, "sha256")):
                yield body[len(prefix):]


class TargetSender:
    def __init__(self, link):
        self.link = link
        self.sequence = 0
        self.session = secrets.randbits(32)
        self.nonce = None

    def send(self, mask, angles):
        for nonce in self.link.receive(CHALLENGE, NONCE_SIZE):
            self.nonce = nonce
        if self.nonce is None:
            return
        command = ArmCommand(self.sequence, self.session, mask, bool(mask), tuple(angles))
        self.link.send(TARGET + self.nonce + encode_command(command))
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF


class TargetReceiver:
    def __init__(self, link, timeout_s, mask, *, require_release=False, clock=None):
        self.link, self.timeout_s = link, timeout_s
        self.clock = clock or time.monotonic
        self.tracker = CommandTracker(timeout_s, mask, allow_new_release=require_release)
        self.mask = mask
        self.require_release = require_release
        self.released_session = None
        self.challenges = deque()
        self.deadline = 0.0
        self.started = False

    def poll(self):
        now = self.clock()
        if self.started and now >= self.deadline:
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
            if self.started and now >= self.deadline:
                raise RuntimeError("remote target timed out")
            if issued is None or now >= issued + self.timeout_s:
                continue
            try:
                command = decode_command(payload[NONCE_SIZE:])
            except ValueError:
                continue
            if command.requested and (command.joint_mask != self.mask or
                                      self.require_release and command.session_id != self.released_session):
                continue
            if self.tracker.submit(command, now):
                if not command.requested:
                    if self.started:
                        self.deadline = 0.0
                        raise RuntimeError("remote operator released control")
                    self.released_session = command.session_id
                self.deadline = issued + self.timeout_s
        return self.current()

    def current(self):
        now = self.clock()
        return self.tracker.active(now) if now < self.deadline else None

    def begin(self):
        command = self.poll()
        if command is None:
            raise RuntimeError("no fresh remote target to begin following")
        self.started = True
        return command
