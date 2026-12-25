"""Board-equivalent J6 state machine and an optional same-bus keyboard session."""
import json
import math
import os
from pathlib import Path
import sys
import time

from control.gravity_controller import StopTrial

HOLD, OPEN, CLOSE, RELEASE = range(4)
LABELS = {HOLD: "保持当前位置", OPEN: "打开", CLOSE: "闭合", RELEASE: "释放位置环"}


def load_settings(path):
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if data.get("schema_version") != 1:
        raise ValueError("unsupported gripper schema_version")
    keys = ("min_rad", "max_rad", "kp", "kd", "speed_rad_s", "open_stop_nm",
            "close_stop_nm", "command_timeout_ms")
    values = {}
    for key in keys:
        value = data[key]
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
            raise ValueError(f"gripper.{key} must be finite")
        values[key] = value
    if (not -12.5 <= values["min_rad"] < values["max_rad"] <= 12.5 or
            not 0 < values["kp"] <= 500 or not 0 < values["kd"] <= 5 or
            not 0 < values["speed_rad_s"] <= 30 or
            not 0 < values["open_stop_nm"] <= 10 or not 0 < values["close_stop_nm"] <= 10 or
            type(values["command_timeout_ms"]) is not int or not 0 < values["command_timeout_ms"] <= 150):
        raise ValueError("invalid gripper position/gain/speed/torque/timeout settings")
    return values


class GripperControl:
    """Port of board GripperControl_Accept/Output, with uint32 millisecond timing."""
    def __init__(self, settings):
        self.settings = settings
        self.action = HOLD
        self.active = self.ready = self.capture_hold = self.contact_stopped = False
        self.last_rx_ms = 0
        self.reference_rad = self.target_rad = 0.0

    def bounded(self, position):
        return max(self.settings["min_rad"], min(self.settings["max_rad"], position))

    def stop(self):
        self.action = HOLD
        self.active = self.ready = self.contact_stopped = False
        self.capture_hold = True

    def accept(self, action, now_ms):
        action = action if action in (HOLD, OPEN, CLOSE, RELEASE) else HOLD
        if not self.active or self.action != action:
            self.capture_hold, self.contact_stopped = True, False
        self.last_rx_ms = now_ms
        self.action, self.active = action, True

    def output(self, now_ms, healthy, actual, torque, dt):
        if not healthy or not all(math.isfinite(v) for v in (actual, torque, dt)) or dt <= 0:
            self.stop()
            return 0.0, 0.0, 0.0
        if not self.ready:
            self.reference_rad, self.target_rad = actual, self.bounded(actual)
            self.ready = True
        if self.active and ((now_ms-self.last_rx_ms) & 0xFFFFFFFF) > self.settings["command_timeout_ms"]:
            if self.action != RELEASE:
                self.action, self.capture_hold, self.contact_stopped = HOLD, True, False
            self.active = False
        if self.action == RELEASE:
            self.ready = False
            return 0.0, 0.0, 0.0
        if self.capture_hold:
            self.target_rad, self.reference_rad = self.bounded(actual), actual
            self.capture_hold = False
        if self.action in (OPEN, CLOSE) and not self.contact_stopped:
            threshold = self.settings["open_stop_nm" if self.action == OPEN else "close_stop_nm"]
            if abs(torque) >= threshold:
                self.target_rad = self.reference_rad = self.bounded(actual)
                self.contact_stopped = True
            else:
                direction = -1 if self.action == OPEN else 1
                self.reference_rad = self.bounded(self.reference_rad+direction*self.settings["speed_rad_s"]*dt)
                self.target_rad = self.reference_rad
        return self.reference_rad, self.settings["kp"], self.settings["kd"]


class GripperKeyboard:
    def __init__(self, console=None):
        if console is None:
            if os.name != "nt" or not sys.stdin.isatty():
                raise OSError("夹爪键盘需要Windows交互PowerShell终端")
            import msvcrt
            console = msvcrt
        self.console, self.action, self.extended = console, HOLD, False

    def poll(self):
        for _ in range(32):
            if not self.console.kbhit():
                break
            key = self.console.getwch()
            if self.extended:
                self.extended = False
                continue
            if key in ("\x00", "\xe0"):
                self.extended = True
                continue
            if key == "\x03":
                raise KeyboardInterrupt()
            action = {"o": OPEN, "c": CLOSE, " ": HOLD, "r": RELEASE}.get(key.lower())
            if action is not None and action != self.action:
                self.action = action
                print(f"GRIPPER J6: {LABELS[action]}", flush=True)
        return self.action


class GripperSession:
    def __init__(self, settings, keyboard):
        self.control = GripperControl(settings)
        self.keyboard = keyboard
        self.motor = self.config = None
        self.attempted = self.enabled = self.stopping = False
        self.shutdown_factor = 1.0
        self.last_update = None
        self.disable_sequence = None
        self.disable_sent = False

    def snapshot(self, owner):
        snapshot = self.motor.get_state_snapshot()
        if snapshot is None:
            raise StopTrial("J6: missing feedback")
        state, age = snapshot.state, snapshot.feedback_age_s
        if not math.isfinite(age) or not 0 <= age <= owner.args.stale_after:
            raise StopTrial("J6: stale/invalid feedback")
        if (state.status_code not in (0, 1) or state.fault_code != 0 or
                not all(math.isfinite(v) for v in (state.pos,state.vel,state.torq,state.t_mos,state.t_rotor)) or
                getattr(state,"arbitration_id",self.config.feedback_id) != self.config.feedback_id):
            raise StopTrial("J6: fault/invalid feedback")
        if max(state.t_mos,state.t_rotor) > owner.policy["max_temperature_c"]:
            raise StopTrial("J6: temperature exceeds trial limit")
        if not -self.config.mapping_limits[0] <= state.pos <= self.config.mapping_limits[0]:
            raise StopTrial("J6: position outside verified protocol range")
        return snapshot

    def guard(self, owner):
        snapshot = self.snapshot(owner)
        if snapshot.state.status_code != int(self.enabled):
            raise StopTrial(f"J6: expected status {int(self.enabled)}, got {snapshot.state.status_code}; no takeover")

    def arm(self, owner):
        # All blocking mode/range checks already ran before enabling any axis.
        self.guard(owner)
        previous = self.snapshot(owner).feedback_sequence
        self.attempted = True  # Partial writes must also lead to disable attempts.
        self.motor.send_mit(0,0,0,0,0)
        self.motor.enable()
        deadline = time.monotonic()+.5
        while time.monotonic() < deadline:
            owner.poll()
            sample,snapshots = owner.sample()
            s = self.snapshot(owner)
            if s.state.status_code == 1 and s.feedback_sequence > previous:
                self.enabled = True
                owner.guard(sample,snapshots,"gripper enable acknowledgement",owner.args.axes)
                self.control.accept(HOLD, self.now_ms())
                self.send(owner)
                return
            owner.guard(sample,snapshots,"waiting for gripper enable",owner.args.axes)
            time.sleep(1/owner.args.hz)
        raise StopTrial("J6: enable not acknowledged")

    @staticmethod
    def now_ms():
        return int(time.monotonic()*1000) & 0xFFFFFFFF

    def send(self, owner, deadline=None):
        if not self.enabled:
            return
        snapshot = self.snapshot(owner)
        if snapshot.state.status_code != 1:
            raise StopTrial("J6: lost enable during command")
        if deadline is not None and time.monotonic() >= deadline:
            raise StopTrial("J6: command deadline expired")
        now = time.monotonic()
        dt = 1/owner.args.hz if self.last_update is None else now-self.last_update
        # arm() may send a hold on the same instant as the first control tick.
        dt = max(dt, 1e-6)
        self.last_update = now
        if owner.braking_latched:
            self.control.stop()
            self.motor.send_mit(0,0,0,0,0)
            return
        action = self.control.action if self.stopping else self.keyboard.poll()
        self.control.accept(action,self.now_ms())  # Local command heartbeat, no key repeat required.
        was_contact = self.control.contact_stopped
        p,kp,kd = self.control.output(self.now_ms(),True,snapshot.state.pos,snapshot.state.torq,dt)
        # Recheck wall time after keyboard work before any hardware write.
        latest = self.snapshot(owner)
        if (deadline is not None and time.monotonic() >= deadline) or latest.state.status_code != 1:
            raise StopTrial("J6: command expired or lost enable before write")
        if self.stopping:
            kp *= self.shutdown_factor
            kd *= self.shutdown_factor
        self.motor.send_mit(p,0,kp,kd,0)
        if self.control.contact_stopped and not was_contact:
            print(f"GRIPPER J6: 力矩阈值到达，保持{p:+.5f}rad（反馈{snapshot.state.torq:+.3f}N·m）",flush=True)

    def begin_stop(self):
        self.stopping = True
        if self.control.action != RELEASE:
            self.control.accept(HOLD,self.now_ms())

    def finish(self, owner):
        if not self.attempted:
            return True
        try:
            self.request_disable()
            sequence = self.disable_sequence
            deadline = time.monotonic()+.5
            while time.monotonic() < deadline:
                owner.poll()
                s = self.motor.get_state_snapshot()
                if (s is not None and s.feedback_sequence > sequence and
                        getattr(s.state, "arbitration_id", None) == self.config.feedback_id and
                        math.isfinite(s.feedback_age_s) and 0 <= s.feedback_age_s <= owner.args.stale_after and
                        s.state.status_code == 0 and s.state.fault_code == 0):
                    self.enabled = False
                    print("J6 disabled confirmed",flush=True)
                    return True
                time.sleep(1/owner.args.hz)
            raise StopTrial("J6: disabled state not confirmed")
        except BaseException as exc:
            print(f"J6停机确认失败：{exc}",file=sys.stderr)
            return False

    def request_disable(self):
        if not self.attempted or self.disable_sent:
            return
        try:
            previous = self.motor.get_state_snapshot()
            self.disable_sequence = previous.feedback_sequence if previous else -1
        except BaseException:
            self.disable_sequence = -1
        self.motor.disable()
        self.disable_sent = True
