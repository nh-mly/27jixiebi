"""Team-defined V1 payloads carried by referee commands 0x0311 and 0x0310."""

from dataclasses import dataclass
import math
import struct

COMMAND_SIZE = 60
FEEDBACK_SIZE = 300
AXES = 7
AXIS_MASK = (1 << AXES) - 1
_MAGIC = b"RM"
_VERSION = 1
_COMMAND = struct.Struct("<2sBBIIBB2x7f16x")
_FEEDBACK = struct.Struct("<2sBBIIIBBBB14f")


@dataclass(frozen=True)
class ArmCommand:
    sequence: int
    session_id: int
    joint_mask: int
    requested: bool
    target_rad: tuple[float, ...]


@dataclass(frozen=True)
class ArmFeedback:
    sequence: int
    encoder_mask: int
    model_mask: int
    encoder_rad: tuple[float, ...]
    model_rad: tuple[float, ...]
    accepted: ArmCommand | None = None


def _validated_angles(angles, mask):
    if mask & ~AXIS_MASK:
        raise ValueError("invalid joint mask")
    if len(angles) != AXES:
        raise ValueError("expected seven joint angles")
    result = []
    for axis, angle in enumerate(angles):
        if mask & (1 << axis):
            if not math.isfinite(angle) or abs(angle) > 3.4028234663852886e38:
                raise ValueError(f"J{axis}: angle must be representable as finite float32")
            result.append(angle)
        else:
            result.append(0.0)
    return tuple(result)


def encode_command(command):
    angles = _validated_angles(command.target_rad, command.joint_mask)
    if command.requested and not command.joint_mask:
        raise ValueError("an active request needs a joint target")
    return _COMMAND.pack(
        _MAGIC, _VERSION, 1, command.sequence, command.session_id,
        command.joint_mask, int(command.requested), *angles,
    )


def decode_command(payload):
    if len(payload) != COMMAND_SIZE:
        raise ValueError("V1 joint command must be 60 bytes")
    magic, version, kind, seq, session, mask, flags, *angles = _COMMAND.unpack(payload)
    if (magic, version, kind) != (_MAGIC, _VERSION, 1):
        raise ValueError("invalid joint command magic, version, or type")
    if flags & ~1 or any(payload[14:16]) or any(payload[44:]):
        raise ValueError("invalid joint command flags or reserved bytes")
    if flags & 1 and not mask:
        raise ValueError("an active request needs a joint target")
    return ArmCommand(seq, session, mask, bool(flags), _validated_angles(angles, mask))


def encode_feedback(feedback):
    encoder = _validated_angles(feedback.encoder_rad, feedback.encoder_mask)
    model = _validated_angles(feedback.model_rad, feedback.model_mask)
    if feedback.model_mask & ~feedback.encoder_mask:
        raise ValueError("model angle without valid encoder feedback")
    command = feedback.accepted
    payload = _FEEDBACK.pack(
        _MAGIC, _VERSION, 2, feedback.sequence,
        command.sequence if command else 0, command.session_id if command else 0,
        feedback.encoder_mask, feedback.model_mask, command.joint_mask if command else 0,
        1 if command else 0, *encoder, *model,
    )
    return payload.ljust(FEEDBACK_SIZE, b"\0")


def decode_feedback(payload):
    if len(payload) != FEEDBACK_SIZE or any(payload[_FEEDBACK.size:]):
        raise ValueError("invalid V1 feedback length or padding")
    fields = _FEEDBACK.unpack_from(payload)
    if fields[:3] != (_MAGIC, _VERSION, 2):
        raise ValueError("invalid feedback magic, version, or type")
    _, _, _, seq, cmd_seq, session, encoder_mask, model_mask, cmd_mask, active, *q = fields
    if (active not in (0, 1) or cmd_mask & ~AXIS_MASK or bool(cmd_mask) != bool(active)
            or model_mask & ~encoder_mask or (not active and (cmd_seq or session))):
        raise ValueError("invalid feedback flags or joint masks")
    return {
        "sequence": seq,
        "encoder_mask": encoder_mask,
        "model_mask": model_mask,
        "encoder_rad": _validated_angles(q[:AXES], encoder_mask),
        "model_rad": _validated_angles(q[AXES:], model_mask),
        "command": {"sequence": cmd_seq, "session_id": session, "joint_mask": cmd_mask} if active else None,
    }
