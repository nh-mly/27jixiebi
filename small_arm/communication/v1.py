"""V1 command body. The last float is reserved and zero on the six-axis link."""

from dataclasses import dataclass
import math
import struct

COMMAND_SIZE = 60

AXES = 7
AXIS_MASK = (1 << AXES) - 1
_MAGIC = b"RM"
_VERSION = 1
_COMMAND = struct.Struct("<2sBBIIBB2x7f16x")



@dataclass(frozen=True)
class ArmCommand:
    sequence: int
    session_id: int
    joint_mask: int
    requested: bool
    target_rad: tuple[float, ...]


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
