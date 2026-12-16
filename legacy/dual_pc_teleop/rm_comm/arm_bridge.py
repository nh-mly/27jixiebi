"""Read-only arm_v7 integration and application command freshness."""

import math
import time

from shared.protocol.command_tracker import CommandTracker
from .protocol.arm import AXES, ArmFeedback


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
