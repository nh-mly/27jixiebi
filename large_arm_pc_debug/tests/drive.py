"""Record commands on an in-memory motor bus."""
from types import SimpleNamespace
from hardware.motor_config import MODEL_LIMITS
from dynamics.urdf_gravity import load_calibration

class Motor:
    def __init__(self, ctrl, mid, fid, model):
        self.ctrl, self.mid, self.fid, self.model = ctrl, mid, fid, model

    def get_register_f32(self, rid, timeout):
        self.ctrl.events.append(("read_f32", self.mid, rid))
        remaining = self.ctrl.register_timeouts.get(self.mid, 0)
        if remaining:
            self.ctrl.register_timeouts[self.mid] = remaining-1
            raise RuntimeError(f"get_register_f32 failed: register {rid} not received within {timeout}ms")
        return MODEL_LIMITS[self.model][rid-21] if self.mid not in self.ctrl.bad_limits else 999.0

    def get_register_u32(self, rid, timeout):
        self.ctrl.events.append(("read_u32", self.mid, rid))
        return self.ctrl.mode

    def request_feedback(self):
        self.ctrl.events.append(("query", self.mid))

    def get_state_snapshot(self):
        c = self.ctrl
        if self.mid in c.missing:
            return None
        after_enable = bool(c.ever_enabled)
        fault = self.mid in c.fault and (not c.late_fault or after_enable)
        age = .5 if self.mid in c.stale and (not c.late_fault or after_enable) else 0.001
        moving = self.mid in c.moving and (not c.late_fault or after_enable)
        pos = c.zero[self.mid]+(c.jump if moving else 0)
        state = SimpleNamespace(pos=pos, vel=1.0 if moving and not c.jump else 0,
            torq=0, t_mos=70 if self.mid in c.hot else 25, t_rotor=25,
            status_code=8 if fault else 1 if self.mid in c.enabled else 0,
            fault_code=8 if fault else 0, arbitration_id=self.fid)
        if c.comp_started and self.mid == c.run_axis and c.run_speed is not None:
            state.vel = c.run_speed
            if c.brake_steps and c.brake_decay:
                state.vel *= max(0, 1-.4*c.brake_steps)
            if c.brake_steps and c.brake_fault:
                state.status_code, state.fault_code = 8, 8
            if c.brake_steps and c.brake_stale:
                age = .5
        return SimpleNamespace(state=state, feedback_age_s=age, feedback_sequence=c.tick)

    def send_mit(self, p, v, kp, kd, tau):
        self.ctrl.events.append(("mit", self.mid, p, v, kp, kd, tau))
        if tau != 0:
            self.ctrl.comp_started = True
        if kd > 0:
            self.ctrl.brake_steps += 1
        if self.ctrl.send_error and self.mid in self.ctrl.enabled:
            raise RuntimeError("send failed")

    def enable(self):
        self.ctrl.events.append(("enable", self.mid))
        self.ctrl.ever_enabled.add(self.mid)
        if not self.ctrl.no_ack:
            self.ctrl.enabled.add(self.mid)
        if self.ctrl.enable_error:
            raise RuntimeError("partial enable failure")

    def disable(self):
        self.ctrl.events.append(("disable", self.mid))
        if self.mid in self.ctrl.disable_error:
            raise RuntimeError("disable failed")
        if not self.ctrl.disable_no_ack:
            self.ctrl.enabled.discard(self.mid)

    def close(self):
        self.ctrl.events.append(("motor_close", self.mid))


class Controller:
    def __init__(self, clock, **options):
        self.clock, self.events, self.tick = clock, [], 0
        self.zero = load_calibration()["encoder_zero_rad"]
        self.enabled = set(options.get("enabled", ()))
        self.ever_enabled = set()
        for key in ("missing", "bad_limits", "fault", "stale", "moving", "hot", "disable_error"):
            setattr(self, key, set(options.get(key, ())))
        for key in ("late_fault", "send_error", "enable_error", "no_ack", "disable_no_ack", "poll_error", "close_error", "interrupt"):
            setattr(self, key, options.get(key, False))
        self.mode, self.jump = options.get("mode", 1), options.get("jump", 0)
        self.delay = options.get("delay", 0)
        self.register_timeouts = dict(options.get("register_timeouts", {}))
        self.comp_started, self.brake_steps = False, 0
        self.run_speed, self.run_axis = options.get("run_speed"), options.get("run_axis", 4)
        self.brake_decay = options.get("brake_decay", True)
        self.brake_fault, self.brake_stale = options.get("brake_fault", False), options.get("brake_stale", False)

    def open(self, device, channel):
        self.events.append(("open", device, channel))
        return self

    def add_damiao_motor(self, mid, fid, model):
        self.events.append(("add", mid, fid, model))
        return Motor(self, mid, fid, model)

    def poll_feedback_once(self):
        self.tick += 1
        self.events.append(("poll",))
        if self.ever_enabled:
            if self.interrupt:
                self.interrupt = False
                raise KeyboardInterrupt()
            if self.poll_error:
                raise RuntimeError("poll failed")
            if self.delay:
                self.clock.now += self.delay

    def close_bus(self):
        self.events.append(("close_bus",))
        if self.close_error:
            raise RuntimeError("close bus failed")

    def close(self):
        self.events.append(("controller_close",))
