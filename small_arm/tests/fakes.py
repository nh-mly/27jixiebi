"""Read-only six-motor mock used by the offline tests."""
from types import SimpleNamespace
from hardware.motor_config import MODEL_LIMITS

class Clock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class Motor:
    def __init__(self, ctrl, mid, feedback_id, model):
        self.ctrl, self.mid, self.model = ctrl, mid, model
        ctrl.events.append(("add", mid, feedback_id, model))

    def get_register_f32(self, rid, timeout_ms):
        self.ctrl.events.append(("read", self.mid, rid))
        if self.mid in self.ctrl.bad_registers:
            raise RuntimeError("register timeout")
        if self.mid in self.ctrl.mismatch:
            return 999.0
        return MODEL_LIMITS[self.model][rid - 21]

    def request_feedback(self):
        self.ctrl.events.append(("query", self.mid))

    def get_state_snapshot(self):
        self.ctrl.events.append(("snapshot", self.mid))
        if self.mid in self.ctrl.missing:
            return None
        tick = self.ctrl.tick
        age = 2.0 if self.mid in self.ctrl.stale else 0.001
        if self.ctrl.recover and tick < 4:
            age = 2.0
        if self.mid in self.ctrl.drop_after and tick > 2:
            tick, age = 2, 2.0
        state = SimpleNamespace(pos=0.25, vel=0.0, torq=0.1, t_mos=25.0, t_rotor=26.0,
                                status_code=8 if self.mid in self.ctrl.fault else 0,
                                fault_code=8 if self.mid in self.ctrl.fault else 0)
        return SimpleNamespace(state=state, feedback_sequence=tick, feedback_age_s=age)

    def close(self):
        self.ctrl.events.append(("motor_close", self.mid))


class Controller:
    def __init__(self, **options):
        self.events, self.tick = [], 0
        for key in ("missing", "bad_registers", "mismatch", "stale", "fault", "drop_after"):
            setattr(self, key, set(options.get(key, ())))
        self.recover = options.get("recover", False)
        self.poll_error = options.get("poll_error")
        self.close_error = options.get("close_error", False)

    def open(self, device, channel):
        self.events.append(("open", device, channel))
        return self

    def add_damiao_motor(self, mid, feedback_id, model):
        return Motor(self, mid, feedback_id, model)

    def poll_feedback_once(self):
        self.events.append(("poll",))
        self.tick += 1
        if self.poll_error and self.tick == 3:
            raise self.poll_error

    def close_bus(self):
        self.events.append(("close_bus",))
        if self.close_error:
            raise RuntimeError("close failed")

    def close(self):
        self.events.append(("controller_close",))
