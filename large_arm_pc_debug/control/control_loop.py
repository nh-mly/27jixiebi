"""Control loop, ramp and shutdown for the local six-axis arm."""
import math
import sys
import time
from hardware.motor_manager import MotorManager
from control.gravity_controller import StopTrial, Overspeed, brake_gain, calculate
from control.telemetry import PreviewStats, print_rows
from dynamics.urdf_gravity import encoder_to_q, vector
from control.lock_integral import LockIntegral


class Trial(MotorManager):
    def __init__(self, args, model, calibration, configs, policy, signs, ctrl, motors,
                 writer=None, log_handle=None, teleop=None, gripper=None):
        self.args, self.model, self.calibration = args, model, calibration
        self.configs, self.policy, self.signs = configs, policy, signs
        self.ctrl, self.motors, self.writer = ctrl, motors, writer
        self.log_handle = log_handle
        self.teleop = teleop
        self.gripper = gripper
        self.attempted, self.last_commands = [], {}
        self.wrong_ids = [0]*6
        self.last_wrong_sequence = [None]*6
        self.last_wrong_id = [None]*6
        self.braking_latched = False
        self.run_started = None
        self.last_ramp_factor = 0.0
        self.target_encoder = None
        self.lock_integral = LockIntegral()
        self.lock_stopping = False
        preview = args.small_arm_free and not (args.enable or args.status or args.disable_only)
        self.preview_stats = PreviewStats(args.axes, configs) if preview else None

    def capture_target(self, sample):
        if self.args.mode == "lock":
            if self.target_encoder is not None:
                raise StopTrial("lock target may only be captured once per run")
            self.target_encoder = vector(sample["encoder_rad"], 6)
            self.lock_integral.reset()
            print("LOCK TARGET (raw rad, captured before enable; no homing): " + " ".join(
                f"J{i}={self.target_encoder[i]:+.6f}" for i in self.args.axes), flush=True)

    def calculate_rows(self, sample, snapshots, factor):
        if self.args.mode == "lock":
            self.lock_integral.begin_cycle(time.monotonic(),sample["sequence"],
                self.policy["max_loop_gap_s"],self.args.enable and not self.lock_stopping and not self.braking_latched)
        return calculate(self.model, self.calibration, self.configs, self.policy,
                         self.args, self.signs, sample["encoder_rad"], factor,
                         velocities=[s.state.vel for s in snapshots], target_encoder=self.target_encoder,
                         lock_integral=self.lock_integral if self.args.mode == "lock" else None)

    def on_sample(self, elapsed, sample):
        pass

    def run(self):
        sample = self.initial_pose()
        if self.args.enable:
            self.arm()
        else:
            self.capture_target(sample)
        start, last_loop, last_print = time.monotonic(), time.monotonic(), -math.inf
        self.run_started = start
        while not self.args.duration or time.monotonic()-start < self.args.duration:
            now = time.monotonic()
            if self.args.enable and now-last_loop > self.policy["max_loop_gap_s"]:
                raise StopTrial("control loop delayed; refusing old command")
            last_loop = now
            self.poll()
            sample, snapshots = self.sample()
            self.guard(sample, snapshots, "running", self.args.axes if self.args.enable else (),
                       allow_brake=self.args.enable)
            if self.args.enable and time.monotonic()-now > self.policy["max_loop_gap_s"]:
                raise StopTrial("poll delayed beyond control deadline")
            elapsed = time.monotonic()-start
            command_deadline = time.monotonic()+min(self.policy["max_loop_gap_s"],
                                                   self.args.stale_after-max(sample["ages_s"]))
            factor = min(1.0, elapsed/self.args.ramp) if self.args.enable else 1.0
            q, rows = self.calculate_rows(sample, snapshots, factor)
            if self.args.enable:
                self.send(rows, command_deadline)
                self.last_ramp_factor = factor
            elif self.preview_stats:
                self.preview_stats.observe(elapsed, sample, rows)
            self.on_sample(elapsed, sample)
            if self.teleop is not None and factor >= 1.0:
                self.teleop.update(sample)
            self.write_log(elapsed, "enabled" if self.args.enable else "preview", factor, sample, q, rows)
            if time.monotonic()-last_print >= 1/self.args.rate:
                print_rows(q, rows, self.args.enable, sample.get("feedback_torques"))
                last_print = time.monotonic()
                if self.log_handle:
                    self.log_handle.flush()
            time.sleep(max(0, 1/self.args.hz-(time.monotonic()-now)))

    def write_log(self, elapsed, phase, factor, sample, q, rows):
        if self.writer:
            feedback_torques = sample.get("feedback_torques")
            self.writer.writerow([elapsed, phase, self.args.mode, self.args.scale, factor] + sample["encoder_rad"]+q+
                [value for row in rows for value in (row["model_nm"], row["candidate_nm"],
                 row["command_nm"], int(self.args.enable), int(row["limited"]), row.get("kd", 0.0),
                 row["gravity_nm"], row["damping_nm"], row["scale"], row["effective_gain"], row["damping_kd"],
                 row["torque_limit_nm"], row["candidate_sign"], row["velocity_rad_s"], row["friction_nm"],
                 row["friction_coulomb_nm"], row["friction_viscous"], row["friction_deadband_rad_s"],
                 row["position_nm"], row["target_encoder_rad"], row["error_rad"], row["hold_kp"], row["hold_kd"])] +
                [value for row in rows for value in (int(row.get("native_pd", False)), row.get("mit_pos", ""),
                 row.get("mit_kp", 0.0), row.get("kd", 0.0), row.get("total_est_nm", ""))] +
                [value for row in rows for value in (row.get("integral_nm", 0.0), row.get("hold_ki", 0.0),
                 int(row.get("integral_frozen", True)))] +
                ([feedback_torques[row["axis"]] for row in rows] if feedback_torques is not None else []))

    def brake(self):
        """Latched D-only braking with a bounded lifetime; never resume gravity.

        MIT p_des=v_des=tau_ff=Kp=0. Kd is a damping gain, not torque, and
        inherently opposes measured motor-coordinate velocity. At rest the D
        term vanishes: this is not a position hold or a guaranteed arrest.
        """
        self.braking_latched = True
        self.lock_integral.reset()
        if set(self.attempted) != set(self.args.axes):
            raise StopTrial("cannot enter braking before all selected axes are armed")
        print("BRAKE LATCHED: gravity feedforward OFF; p=v=tau_ff=kp=0; D only", flush=True)
        start, last_tick, settled, last_print = time.monotonic(), time.monotonic(), None, -math.inf
        gains = {i: brake_gain(self.configs[i], self.policy, self.args.brake_kd) for i in self.attempted}
        if any(gain <= 0 for gain in gains.values()):
            raise StopTrial("torque cap cannot support a representable D gain")
        while time.monotonic()-start < self.policy["brake_timeout_s"]:
            now = time.monotonic()
            if now-last_tick > self.policy["max_loop_gap_s"]:
                raise StopTrial("braking loop delayed")
            last_tick = now
            self.poll()
            sample, snapshots = self.sample()
            self.guard(sample, snapshots, "braking", self.attempted, braking=True)
            if time.monotonic()-now > self.policy["max_loop_gap_s"]:
                raise StopTrial("braking poll delayed")
            deadline = time.monotonic()+min(self.policy["max_loop_gap_s"],
                                            self.args.stale_after-max(sample["ages_s"]))
            q = encoder_to_q(sample["encoder_rad"], self.calibration)
            theoretical = self.model.evaluate(q)["hold_torque"]
            rows = [dict(axis=i, model_nm=theoretical[i], candidate_nm=0.0, command_nm=0.0,
                         limited=gains[i] < self.args.brake_kd, kd=gains[i],
                         gravity_nm=0.0, damping_nm=-gains[i]*snapshots[i].state.vel,
                         friction_nm=0.0,
                         position_nm=0.0, hold_kp=0.0, hold_kd=0.0,
                         target_encoder_rad=self.target_encoder[i] if self.target_encoder is not None else "",
                         error_rad=self.target_encoder[i]-snapshots[i].state.pos if self.target_encoder is not None else "",
                         friction_coulomb_nm=self.policy["joint_tuning"][i]["friction_coulomb_nm"],
                         friction_viscous=self.policy["joint_tuning"][i]["friction_viscous"],
                         friction_deadband_rad_s=self.policy["joint_tuning"][i]["friction_deadband_rad_s"],
                         scale=self.args.axis_scales[i],
                         effective_gain=self.args.axis_scales[i]*self.policy["joint_tuning"][i]["gravity_gain"],
                         damping_kd=self.policy["joint_tuning"][i]["damping_kd"],
                         torque_limit_nm=self.policy["torque_cap_nm"][i], candidate_sign=self.signs[i],
                         velocity_rad_s=snapshots[i].state.vel) for i in self.args.axes]
            self.send(rows, deadline)
            elapsed = time.monotonic()-(self.run_started if self.run_started is not None else start)
            self.write_log(elapsed, "brake", 0.0, sample, q, rows)
            speeds = [abs(snapshots[i].state.vel) for i in self.attempted]
            if time.monotonic()-last_print >= 1/self.args.rate:
                print("BRAKE: " + " | ".join(
                    f"J{i} velocity={snapshots[i].state.vel:+.4f}rad/s requested_Kd={self.args.brake_kd:g} "
                    f"applied_Kd={gains[i]:.6f} tau_ff=0" +
                    (f" feedback_torque={sample['feedback_torques'][i]:+.5f}N.m" if self.args.show_torque else "")
                    for i in self.args.axes), flush=True)
                if self.log_handle:
                    self.log_handle.flush()
                last_print = time.monotonic()
            if max(speeds) <= self.policy["brake_stop_speed_rad_s"]:
                if settled is None:
                    settled = time.monotonic()
                elif time.monotonic()-settled >= self.policy["brake_settle_s"]:
                    print("BRAKE: low speed confirmed; ending trial, not resuming compensation")
                    return
            else:
                settled = None
            time.sleep(max(0, 1/self.args.hz-(time.monotonic()-now)))
        raise StopTrial("D braking timeout; stopping trial, use external support/stop")

    def stop(self, normal):
        self.lock_stopping = True  # Freeze learned I during the normal ramp down.
        if self.gripper is not None:
            self.gripper.begin_stop()
        arm_ok = gripper_ok = False
        try:
            arm_ok = self._stop_arm(normal)
        finally:
            self.lock_integral.reset()
            if self.gripper is not None:
                gripper_ok = self.gripper.finish(self)
            else:
                gripper_ok = True
        return arm_ok and gripper_ok

    def _stop_arm(self, normal):
        """Healthy stop ramps; abnormal stop immediately attempts disable.

        No calls to unselected motors. No controls at all in preview mode.
        Host death/unplugging cannot be handled by Python; external support is
        required and a motor-side communication watchdog is not assumed here.
        """
        errors, ramp_failed = [], False
        if normal and (self.attempted or (self.gripper is not None and self.gripper.attempted)) and not self.braking_latched:
            initial_factor = self.last_ramp_factor
            start, last_tick = time.monotonic(), time.monotonic()
            try:
                while True:
                    now = time.monotonic()
                    if now-last_tick > self.policy["max_loop_gap_s"]:
                        raise StopTrial("shutdown loop delayed")
                    last_tick = now
                    self.poll()
                    sample, snapshots = self.sample()
                    self.guard(sample, snapshots, "ramp down", self.attempted, allow_brake=True)
                    if time.monotonic()-now > self.policy["max_loop_gap_s"]:
                        raise StopTrial("shutdown poll delayed")
                    factor = initial_factor*max(0, 1-(time.monotonic()-start)/self.args.ramp)
                    command_deadline = time.monotonic()+min(self.policy["max_loop_gap_s"],
                                                           self.args.stale_after-max(sample["ages_s"]))
                    q, rows = self.calculate_rows(sample, snapshots, factor)
                    if self.gripper is not None:
                        self.gripper.shutdown_factor = factor
                    self.send(rows, command_deadline)
                    elapsed = time.monotonic()-(self.run_started if self.run_started is not None else start)
                    self.write_log(elapsed, "ramp_down", factor, sample, q, rows)
                    if factor == 0:
                        break
                    time.sleep(1/self.args.hz)
            except Overspeed as exc:
                ramp_failed = True
                print(f"Ramp down {exc}; entering D braking", file=sys.stderr)
                try:
                    self.brake()
                except BaseException as brake_error:
                    print(f"Braking ended: {brake_error}; disabling selected axes", file=sys.stderr)
            except BaseException as exc:
                ramp_failed = True
                print(f"Ramp stopped: {exc}; disabling selected axes immediately", file=sys.stderr)
        # Disable first on faults: sending another stale torque is unnecessary.
        if self.gripper is not None:
            try:
                self.gripper.request_disable()
            except BaseException as exc:
                errors.append(f"J6 disable failed: {exc}")
        previous_sequences = {}
        for axis in reversed(self.attempted):
            try:
                previous = self.motors[axis].get_state_snapshot()
                previous_sequences[axis] = previous.feedback_sequence if previous is not None else -1
            except BaseException:
                previous_sequences[axis] = -1
            try:
                self.motors[axis].disable()
            except BaseException as exc:
                errors.append(f"J{axis} disable failed: {exc}")
        if self.attempted and not errors:
            # A successful native write is not proof of physical disable.
            try:
                deadline = time.monotonic()+0.5
                while True:
                    self.poll()
                    states = [self.motors[i].get_state_snapshot() for i in self.attempted]
                    if all(s is not None and s.feedback_sequence > previous_sequences[axis] and
                           getattr(s.state, "arbitration_id", None) == self.configs[axis].feedback_id and
                           0 <= s.feedback_age_s <= self.args.stale_after and
                           s.state.status_code == 0 and s.state.fault_code == 0
                           for axis, s in zip(self.attempted, states)):
                        break
                    if time.monotonic() >= deadline:
                        raise StopTrial("disabled state not confirmed")
                    time.sleep(1/self.args.hz)
            except BaseException as exc:
                errors.append(f"disable confirmation failed: {exc}")
        for message in errors:
            print(message + "; support arm and use external power stop", file=sys.stderr)
        if self.attempted and not errors:
            print("Selected disabled confirmed: " + ",".join(f"J{i}" for i in self.attempted))
        return not errors and not ramp_failed
