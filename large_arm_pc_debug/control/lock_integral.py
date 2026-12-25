"""Slow, bounded host integral trim for native MIT LOCK (motor coordinates)."""
import math

from control.gravity_controller import StopTrial


class LockIntegral:
    def __init__(self):
        self.reset()

    def reset(self):
        self.torque = [0.0]*6
        self.last_time = self.sequence = None
        self.dt = 0.0
        self.fresh = [False]*6
        self.accumulate = False

    def begin_cycle(self, now, sequence, max_gap, accumulate):
        self.dt = 0.0 if self.last_time is None else now-self.last_time
        if not math.isfinite(self.dt) or self.dt < 0 or self.dt > max_gap:
            raise StopTrial("LOCK integral: invalid/delayed update interval")
        self.fresh = [self.sequence is not None and a > b
                      for a,b in zip(sequence, self.sequence or sequence)]
        self.last_time, self.sequence = now, list(sequence)
        self.accumulate = accumulate

    def step(self, axis, error, record, gravity_nm, usable, ramp_factor):
        ki, limit = record["hold_ki"], record["hold_i_limit_nm"]
        if ki == 0 or limit == 0:
            self.torque[axis] = 0.0
            return 0.0, True
        old = max(-limit, min(limit, self.torque[axis]))
        self.torque[axis] = old
        if not self.accumulate or not self.fresh[axis] or ramp_factor < 1.0 or self.dt == 0:
            return old*ramp_factor, True
        if abs(error) <= record["hold_i_deadband_rad"]:
            return old, True  # Hold the learned trim; do not chase encoder noise.
        outside_zone = abs(error) > record["hold_i_zone_rad"]
        if outside_zone and error*old >= 0:
            return old, True
        candidate = max(-limit, min(limit, old+ki*error*self.dt))
        if outside_zone and old*candidate < 0:
            candidate = 0.0  # Outside the zone, permit unwinding only.
        # Conditional integration: don't push gravity+I farther into FF saturation.
        requested = gravity_nm+candidate
        if ((requested > usable and candidate > old) or
                (requested < -usable and candidate < old)):
            return old, True
        self.torque[axis] = candidate
        return candidate, candidate == old
