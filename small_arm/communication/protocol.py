"""Application framing for a bidirectional byte stream between PC and firmware."""

from dataclasses import dataclass
import math
import struct

from communication.messages.arm_feedback import ArmFeedback
from communication.messages.joint_command import JointCommand
from communication.messages.joint_state import JOINT_COUNT, JOINT_MASK
from .codec import wire_target
from .crc import crc16
from .v1 import ArmCommand, COMMAND_SIZE, encode_command

COMMAND_HEADER = b"AL\x01\x01"
FEEDBACK_HEADER = b"AL\x01\x02"
FRAME_SIZE = 12 + COMMAND_SIZE + 2
_FEEDBACK = struct.Struct("<IIIIBBBB12f")
_STATES = ("wait_release", "ready", "tracking", "expired", "fault")


@dataclass(frozen=True)
class LinkFeedback:
    boot_id: int
    ticket: int
    session_id: int
    acknowledged: int
    active_mask: int
    valid_mask: int
    feedback: ArmFeedback


def command_frame(command: JointCommand, *, session_id: int, boot_id: int, ticket: int) -> bytes:
    mask, angles = wire_target(command)
    body = encode_command(ArmCommand(command.sequence, session_id, mask, command.requested, angles))
    packet = COMMAND_HEADER + struct.pack("<II", boot_id, ticket) + body
    return packet + struct.pack("<H", crc16(packet))


def decode_feedback(frame: bytes, received_at: float) -> LinkFeedback:
    if len(frame) != FRAME_SIZE or not frame.startswith(FEEDBACK_HEADER):
        raise ValueError("invalid feedback header or length")
    if crc16(frame[:-2]) != int.from_bytes(frame[-2:], "little"):
        raise ValueError("feedback CRC mismatch")
    boot, ticket, session, sequence, state, fault, active, valid, *angles = _FEEDBACK.unpack_from(frame, 4)
    if not boot or state >= len(_STATES) or (active | valid) & ~JOINT_MASK:
        raise ValueError("invalid feedback metadata")
    status = _STATES[state]
    if (bool(active) != (status == "tracking") or active & ~valid
            or (fault and status != "fault") or (status in ("ready", "tracking") and not session)):
        raise ValueError("inconsistent feedback state")
    if not all(map(math.isfinite, angles)):
        raise ValueError("non-finite feedback")
    feedback = ArmFeedback(received_at, tuple(angles[:JOINT_COUNT]), tuple(angles[JOINT_COUNT:]),
                           status, fault)
    return LinkFeedback(boot, ticket, session, sequence, active, valid, feedback)


class FeedbackDecoder:
    """Retain only a possible partial frame between reads."""

    def __init__(self):
        self.pending = bytearray()
        self.invalid_frames = 0

    def feed(self, data: bytes, received_at: float) -> list[LinkFeedback]:
        self.pending.extend(data)
        cursor = 0
        result = []
        while True:
            start = self.pending.find(FEEDBACK_HEADER, cursor)
            if start < 0:
                cursor = max(cursor, len(self.pending) - len(FEEDBACK_HEADER) + 1)
                break
            if len(self.pending) - start < FRAME_SIZE:
                cursor = start
                break
            try:
                result.append(decode_feedback(self.pending[start:start + FRAME_SIZE], received_at))
            except ValueError:
                self.invalid_frames += 1
                cursor = start + 1
            else:
                cursor = start + FRAME_SIZE
        del self.pending[:cursor]
        return result
