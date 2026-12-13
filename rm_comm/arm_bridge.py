"""Read-only arm_v7 integration and application command freshness."""

from collections import deque
import math
import time

from .protocol.arm import AXES, ArmFeedback


class CommandTracker:
    def __init__(self, timeout_s, joint_mask, *, allow_new_release=False):
        self.timeout_s = timeout_s
        self.joint_mask = joint_mask
        self.allow_new_release = allow_new_release
        self.session = None
        self.sequence = None
        self.current = None
        self.received_at = None
        self.retired = deque(maxlen=64)

    def active(self, now):
        if self.current is None or not 0 <= now - self.received_at < self.timeout_s:
            return None
        return self.current

    def clear(self):
        # Keep sequence history when the serial port reconnects.
        self.current = None

    def submit(self, command, now):
        if command.requested and command.joint_mask & ~self.joint_mask:
            return False
        if command.session_id == self.session:
            delta = (command.sequence - self.sequence) & 0xFFFFFFFF
            if not 0 < delta < 0x80000000:
                return False
        else:
            if (command.session_id in self.retired or self.active(now)
                    or (self.session is not None and not command.requested and not self.allow_new_release)):
                return False
            if self.session is not None:
                self.retired.append(self.session)
            self.session = command.session_id
        self.sequence = command.sequence
        self.received_at = now
        self.current = command if command.requested else None
        return True


class ArmFeedbackSource:
    def __init__(self, controller, motors, calibration, *, stale_after_s, query_hz=0.0, poll_count=1):
        self.controller = controller
        self.stale_after_s = stale_after_s
        self.query_hz = query_hz
        self.poll_count = poll_count
        self.next_query = 0.0
        self.calibration = calibration
        self.handles = []
        self.invalid_axes = set()
        try:
            for config in motors:
                motor = controller.add_damiao_motor(config.can_id, config.feedback_id, config.sdk_model)
                self.handles.append((config, motor))
        except BaseException:
            self.close()
            raise

    def close(self):
        # The SDK's Controller context manager would call shutdown().
        self.controller.close_bus()
        for _, motor in self.handles:
            motor.close()
        self.controller.close()

    def read(self, sequence, command):
        now = time.monotonic()
        if self.query_hz and now >= self.next_query:
            for config, motor in self.handles:
                if config.axis not in self.invalid_axes:
                    motor.request_feedback()
            self.next_query = now + 1 / self.query_hz
        for _ in range(self.poll_count):
            self.controller.poll_feedback_once()

        encoder = [0.0] * AXES
        model = [0.0] * AXES
        encoder_mask = model_mask = 0
        for config, motor in self.handles:
            if config.axis in self.invalid_axes:
                continue
            snapshot = motor.get_state_snapshot()
            if snapshot is None or not 0 <= snapshot.feedback_age_s < self.stale_after_s:
                continue
            state = snapshot.state
            actual_id = getattr(state, "arbitration_id", None)
            if (state.fault_code or state.status_code not in (0, 1) or not math.isfinite(state.pos)
                    or (actual_id is not None and actual_id != config.feedback_id)):
                continue
            axis = config.axis
            encoder[axis] = state.pos
            encoder_mask |= 1 << axis
            if axis < 6:
                zero = self.calibration["encoder_zero_rad"][axis]
                sign = self.calibration["position_sign"][axis]
                model[axis] = sign * (state.pos - zero)
                model_mask |= 1 << axis
        return ArmFeedback(sequence, encoder_mask, model_mask, tuple(encoder), tuple(model), command)
