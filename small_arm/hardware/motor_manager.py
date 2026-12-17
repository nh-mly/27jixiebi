"""Single owner of all six CAN handles during a control session."""
import time
from hardware.feedback import coherent_sample
from hardware.motor_reader import verify_limits
from control.gravity_controller import StopTrial, Overspeed, POSITION_MODES


def verify_motor(motor, config, args):
    print(f"VERIFY {config.describe()} max_attempts={args.verify_attempts} "
          f"register_timeout={args.verify_timeout_ms}ms", flush=True)
    try:
        return verify_limits(motor, config, args.verify_timeout_ms, attempts=args.verify_attempts)
    except (RuntimeError, ValueError) as exc:
        raise StopTrial(f"{config.describe()}: range verification failed: {exc}; "
                        "no motors have been enabled") from exc


def enabled_joints(sample):
    return ",".join(f"J{i}" for i, status in enumerate(sample["status"]) if status == 1)


class MotorManager:
    def sample(self):
        snapshots = [m.get_state_snapshot() for m in self.motors]
        sample, reason = coherent_sample(snapshots, self.configs, self.args)
        if sample is None:
            raise StopTrial(reason)
        if self.args.show_torque:
            # Same validated feedback used for the angle and velocity, before sending this tick.
            sample["feedback_torques"] = [snapshot.state.torq for snapshot in snapshots]
        return sample, snapshots

    def guard(self, sample, snapshots, phase, expected_enabled=(), *, allow_brake=False, braking=False):
        enabled = set(expected_enabled)
        if self.args.enable and phase == "preflight" and any(sample["status"]):
            raise StopTrial(f"启动前已使能 {enabled_joints(sample)}。本次未接管或失能。"
                            "请先支撑小臂、退出其他控制器，用 --status 核对六轴。")
        for axis, snapshot in enumerate(snapshots):
            state = snapshot.state
            if max(state.t_mos, state.t_rotor) > self.policy["max_temperature_c"]:
                raise StopTrial(f"J{axis}: temperature exceeds trial limit")
            if self.preview_stats is not None:
                peaks = self.preview_stats.peak_speeds
                peaks[axis] = max(peaks[axis], abs(state.vel))
            if self.args.enable:
                expected = 1 if axis in enabled else 0
                if state.status_code != expected:
                    raise StopTrial(f"J{axis}: expected status {expected}, got {state.status_code} ({phase})")
            if (self.args.mode in POSITION_MODES and self.target_encoder is not None and
                    axis in self.args.axes and not braking and
                    abs(self.target_encoder[axis]-state.pos) > self.policy["joint_tuning"][axis]["hold_error_limit_rad"]):
                raise StopTrial(f"J{axis}: {self.args.mode} tracking error exceeds hold_error_limit_rad")
        if self.args.small_arm_free:
            return
        # Evaluate all health checks first: a fault, lost axis, unselected
        # overspeed must never be hidden by a braking event.
        overspeed = []
        for axis, snapshot in enumerate(snapshots):
            speed = abs(snapshot.state.vel)
            speed_limit = self.policy["max_speed_rad_s"]
            if axis in enabled and (allow_brake or braking):
                if speed >= self.policy["brake_abort_speed_rad_s"]:
                    raise StopTrial(f"J{axis}: speed outside braking envelope; external support/stop required")
                if not braking and speed > speed_limit:
                    overspeed.append(axis)
            elif speed > speed_limit:
                raise StopTrial(f"J{axis}: speed exceeds trial limit")
        if overspeed:
            raise Overspeed("overspeed: " + ",".join(f"J{i}" for i in overspeed))

    def poll(self):
        for motor in self.motors:
            motor.request_feedback()
        # A backend poll may consume only one received frame. Service more
        # than the six queries plus selected MIT replies, rather than letting
        # old frames accumulate while their host-side cache age looks fresh.
        for _ in range(2*len(self.motors)):
            self.ctrl.poll_feedback_once()

    def fresh_status(self, previous=None, *, require_disabled=False):
        """Wait for a complete new feedback round, never accepting cached pre-disable frames."""
        deadline = time.monotonic() + 1.0
        reason = "waiting for new feedback from all six joints"
        while time.monotonic() < deadline:
            self.poll()
            try:
                sample, _ = self.sample()
            except StopTrial as exc:
                reason = str(exc)
            else:
                if previous is None or all(now > old for now, old in zip(sample["sequence"], previous)):
                    if not require_disabled or not any(sample["status"]):
                        return sample
                    reason = f"仍使能 {enabled_joints(sample)}"
            time.sleep(1/self.args.hz)
        raise StopTrial(f"无法确认六轴状态，{reason}")

    def check_or_disable(self):
        first = self.fresh_status()
        sample = self.fresh_status(first["sequence"])
        print(" ".join(f"J{i}={'已使能' if status else '已失能'}"
                       for i, status in enumerate(sample["status"])), flush=True)
        if any(sample["status"]):
            if not self.args.disable_only:
                raise StopTrial(f"仍使能 {enabled_joints(sample)}，只读检查未改变电机状态。")
            # The operator explicitly requested release. Never send MIT or enable,
            # even if the bus fails during recovery.
            failures = []
            for axis in reversed(range(6)):
                if sample["status"][axis]:
                    try:
                        self.motors[axis].disable()
                    except (OSError, RuntimeError) as exc:
                        failures.append(f"J{axis} disable failed: {exc}")
            if failures:
                raise StopTrial(" / ".join(failures))
            sample = self.fresh_status(sample["sequence"], require_disabled=True)
            self.fresh_status(sample["sequence"], require_disabled=True)
        print("六轴已失能 J0 J1 J2 J3 J4 J5", flush=True)

    def initial_pose(self):
        deadline, stable_since, previous = time.monotonic()+5.0, None, None
        last_reason = "waiting for all six axes"
        while time.monotonic() < deadline:
            self.poll()
            try:
                sample, snapshots = self.sample()
            except StopTrial as exc:
                last_reason = str(exc)
                time.sleep(1/self.args.hz)
                continue
            self.guard(sample, snapshots, "preflight")
            if self.args.small_arm_free:
                return sample
            if previous is None or max(abs(a-b) for a, b in zip(sample["encoder_rad"], previous)) > 0.02:
                previous, stable_since = sample["encoder_rad"].copy(), time.monotonic()
            if time.monotonic()-stable_since >= 0.3:
                return sample
            time.sleep(1/self.args.hz)
        raise StopTrial("preflight timeout: " + last_reason)

    def send(self, rows, deadline=None):
        for row in rows:
            if deadline is not None and time.monotonic() >= deadline:
                raise StopTrial("command deadline expired; refusing stale torque")
            axis = row["axis"]
            self.motors[axis].send_mit(0.0, 0.0, 0.0, row.get("kd", 0.0), row["command_nm"])
            self.last_commands[axis] = row["command_nm"]

    def arm(self):
        # Read mode only; never ensure_mode(), because that can write CTRL_MODE.
        for axis in self.args.axes:
            motor = self.motors[axis]
            mode = motor.get_register_u32(10, 500)
            if mode != 1:
                raise StopTrial(f"J{axis}: CTRL_MODE={mode}, requires preconfigured MIT=1; no mode write performed")
            print(f"J{axis} MIT mode verified")
        # Refresh all six disabled states after the blocking register reads.
        self.capture_target(self.initial_pose())
        armed = []
        for axis in self.args.axes:
            sample, snapshots = self.sample()
            self.guard(sample, snapshots, "before enable", armed)
            # Track before any potentially partial native write, so failed
            # enable calls still lead to selected-axis disable attempts.
            self.attempted.append(axis)
            previous_sequence = snapshots[axis].feedback_sequence
            self.motors[axis].send_mit(0, 0, 0, 0, 0)
            self.motors[axis].enable()
            self.last_commands[axis] = 0.0
            deadline = time.monotonic()+0.5
            while time.monotonic() < deadline:
                self.poll()
                sample, snapshots = self.sample()
                if sample["status"][axis] == 1 and snapshots[axis].feedback_sequence > previous_sequence:
                    self.guard(sample, snapshots, "enable acknowledgement", armed+[axis])
                    armed.append(axis)
                    break
                self.guard(sample, snapshots, "waiting for enable", armed)
                time.sleep(1/self.args.hz)
            else:
                raise StopTrial(f"J{axis}: enable not acknowledged")
