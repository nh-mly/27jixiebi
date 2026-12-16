"""Per-joint limits for the large-arm follower."""

from dataclasses import dataclass
import json
import math


@dataclass(frozen=True)
class AxisLimits:
    min_rad: float
    max_rad: float
    target_speed_rad_s: float
    target_accel_rad_s2: float
    actual_speed_rad_s: float
    start_error_rad: float

    def contains(self, angle):
        return self.min_rad <= angle <= self.max_rad


def load_limits(path, axes, policy):
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict):
        raise ValueError("follow limits must be a JSON object keyed by joint name")
    result = {}
    for axis in axes:
        row = data.get(f"J{axis}", {})
        try:
            limits = AxisLimits(**row)
            values = tuple(vars(limits).values())
            if any(type(value) not in (int, float) or not math.isfinite(value) for value in values):
                raise ValueError("limits must be finite numbers")
            if not limits.min_rad < limits.max_rad:
                raise ValueError("min_rad must be smaller than max_rad")
            if not 0 < limits.target_speed_rad_s < limits.actual_speed_rad_s <= policy["max_speed_rad_s"]:
                raise ValueError("require 0 < target_speed < actual_speed <= trial speed limit")
            if not (limits.target_accel_rad_s2 > 0
                    and 0 < limits.start_error_rad <= policy["joint_tuning"][axis]["hold_error_limit_rad"]):
                raise ValueError("require positive acceleration and start error within the tracking-error limit")
        except (TypeError, ValueError) as exc:
            raise ValueError(f"J{axis}: configure measured follow limits in {path}: {exc}") from exc
        result[axis] = limits
    return result
