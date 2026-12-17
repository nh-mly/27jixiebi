"""Point-to-point LAN transport for authenticated, short-lived arm requests."""

import hmac
from ipaddress import IPv4Address
import os
import secrets
import socket

from shared.protocol.v1 import ArmCommand, encode_command
from shared.protocol.codec import CHALLENGE, NONCE_SIZE, RECEIVE_BUDGET, TARGET, wire_target

TAG_SIZE = 32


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


class UdpTransport:
    """Typed command sender for the existing authenticated UDP option."""

    failure = None

    def __init__(self, link):
        self.sender = TargetSender(link)

    def send(self, command):
        return self.sender.send(*wire_target(command))

    def close(self):
        self.sender.link.close()
