"""Local limits and reference generation for the large arm."""

from dataclasses import dataclass
import json
import math
import time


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


class FollowTargets:
    def __init__(self, receiver, limits):
        self.receiver, self.limits = receiver, limits
        self.reference = None
        self.velocity = None
        self.last_tick = None
        self.command = None

    def wait(self, wait_s):
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            if self.receiver.poll() is not None:
                self.receiver.begin()
                return
            time.sleep(0.01)
        raise RuntimeError("waiting for the operator to press and hold timed out")

    def check_link(self):
        self.command = self.receiver.poll()
        if self.command is None:
            raise RuntimeError("no fresh remote target")
        for axis, limits in self.limits.items():
            if not limits.contains(self.command.target_rad[axis]):
                raise RuntimeError(f"J{axis}: remote target is outside the local joint limits")

    def check_pose(self, pose):
        for axis, limits in self.limits.items():
            if not limits.contains(pose[axis]):
                raise RuntimeError(f"J{axis}: measured pose is outside the local joint limits")

    def seed(self, pose):
        self.check_link()
        self.check_pose(pose)
        for axis, limits in self.limits.items():
            if abs(self.command.target_rad[axis] - pose[axis]) > limits.start_error_rad:
                raise RuntimeError(f"J{axis}: align both arms before following")
        self.reference = list(pose)
        self.velocity = [0.0] * len(pose)
        self.last_tick = time.monotonic()

    def step(self, max_dt):
        self.check_link()
        now = time.monotonic()
        dt = min(now - self.last_tick, max_dt)
        if dt <= 0:
            return self.reference
        self.last_tick = now
        for axis, limits in self.limits.items():
            error = self.command.target_rad[axis] - self.reference[axis]
            accel_step = limits.target_accel_rad_s2 * dt
            # Reserve one integration step for braking before the requested position.
            distance = abs(error)
            braking_time = math.sqrt(dt**2 + 2 * distance / limits.target_accel_rad_s2)
            stopping_speed = 2 * distance / (braking_time + dt)
            speed = math.copysign(min(limits.target_speed_rad_s, stopping_speed), error)
            velocity = self.velocity[axis]
            velocity += max(-accel_step, min(accel_step, speed - velocity))
            position = self.reference[axis] + velocity * dt
            if not limits.contains(position):
                raise RuntimeError(f"J{axis}: local reference reached the joint limit")
            self.reference[axis], self.velocity[axis] = position, velocity
        return self.reference
