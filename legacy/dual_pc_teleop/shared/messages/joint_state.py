"""Measured angles in the source arm's model coordinates."""

from dataclasses import dataclass

JOINT_COUNT = 6
JOINT_MASK = (1 << JOINT_COUNT) - 1
ZERO_RAD = (0.0,) * JOINT_COUNT


@dataclass(frozen=True)
class JointState:
    timestamp: float
    position_rad: tuple[float, ...]
    valid_mask: int
