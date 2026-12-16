"""A target in the follower arm's model coordinates."""

from dataclasses import dataclass
import math

from .joint_state import JOINT_COUNT, JOINT_MASK


@dataclass(frozen=True)
class JointCommand:
    sequence: int
    timestamp: float | None
    target_rad: tuple[float, ...]
    joint_mask: int
    requested: bool
    session_id: int = 0

    def __post_init__(self):
        for value in (self.sequence, self.session_id):
            if type(value) is not int or not 0 <= value <= 0xFFFFFFFF:
                raise ValueError("sequence and session_id must be uint32 values")
        if len(self.target_rad) != JOINT_COUNT:
            raise ValueError("expected six target angles in J0..J5 order")
        if type(self.joint_mask) is not int or self.joint_mask & ~JOINT_MASK:
            raise ValueError("invalid joint mask for J0..J5")
        if self.requested and not self.joint_mask:
            raise ValueError("an active request needs a joint target")
        if any(self.joint_mask & (1 << axis) and not math.isfinite(angle)
               for axis, angle in enumerate(self.target_rad)):
            raise ValueError("selected target angles must be finite")
        if self.timestamp is not None and not math.isfinite(self.timestamp):
            raise ValueError("timestamp must be finite")
