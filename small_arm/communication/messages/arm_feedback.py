"""Local follower status in the large arm's model coordinates."""

from dataclasses import dataclass


@dataclass(frozen=True)
class ArmFeedback:
    timestamp: float
    actual_rad: tuple[float, ...]
    target_rad: tuple[float, ...]
    state: str
    fault_code: int = 0
