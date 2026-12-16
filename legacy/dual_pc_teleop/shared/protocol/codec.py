"""Bridge six-joint teleoperation messages to the deployed V1 wire payload."""

from shared.messages.joint_command import JointCommand
from shared.messages.joint_state import JOINT_COUNT, ZERO_RAD
from .v1 import COMMAND_SIZE, decode_command

CHALLENGE = b"RMT1?"
TARGET = b"RMT1!"
NONCE_SIZE = 16
RECEIVE_BUDGET = 32
DEFAULT_TIMEOUT_MS = 250


def wire_target(command: JointCommand) -> tuple[int, tuple[float, ...]]:
    if not command.requested:
        return 0, (*ZERO_RAD, 0.0)
    return command.joint_mask, (*command.target_rad, 0.0)


def decode_wire_command(payload: bytes) -> JointCommand:
    wire = decode_command(payload)
    return JointCommand(wire.sequence, None, wire.target_rad[:JOINT_COUNT],
                        wire.joint_mask if wire.requested else 0, wire.requested, wire.session_id)
