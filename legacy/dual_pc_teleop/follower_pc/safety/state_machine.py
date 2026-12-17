"""Engagement and reference generation for the large-arm follower."""

import math
import time

from shared.messages.arm_feedback import ArmFeedback


class FollowTargets:
    def __init__(self, receiver, limits):
        self.receiver, self.limits = receiver, limits
        self.reference = None
        self.velocity = None
        self.last_tick = None
        self.command = None

    @property
    def started(self):
        return self.receiver.started

    @property
    def deadline(self):
        return self.receiver.deadline

    def wait(self, wait_s):
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            if self.receiver.receive() is not None:
                self.receiver.begin()
                return
            time.sleep(0.01)
        raise RuntimeError("waiting for the operator to press and hold timed out")

    def check_link(self):
        self.command = self.receiver.receive()
        if self.command is None:
            raise RuntimeError("no fresh remote target")
        for axis, limits in self.limits.items():
            if not limits.contains(self.command.target_rad[axis]):
                raise RuntimeError(f"J{axis}: remote target is outside the local joint limits")

    def feedback(self, pose, *, enabled):
        state = "following" if enabled else "preview"
        return ArmFeedback(time.monotonic(), tuple(pose), self.command.target_rad, state)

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
