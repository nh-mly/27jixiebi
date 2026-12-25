"""Teaching uses the existing verified bus owner, guards, braking and shutdown."""
import copy
import math
import time

from control.control_loop import Trial
from control.gravity_controller import StopTrial, calculate
from control.teaching import JointReference, check_pose, interpolate
from control.telemetry import print_rows


class TeachTrial(Trial):
    def __init__(self, *args, teaching, **kwargs):
        super().__init__(*args, **kwargs)
        self.teaching = teaching
        self.references = None
        self.last_tick = None
        self.last_print = -math.inf
        # Replay matches board mode3: native MIT position PD plus gravity and
        # friction FF, with no additional FREE software damping.
        self.replay_policy = copy.deepcopy(self.policy)
        self.replay_policy["free_damping"] = "software"
        for record in self.replay_policy["joint_tuning"]:
            record["damping_kd"] = 0.0

    def capture_target(self, sample):
        if self.args.replay:
            pose = check_pose(sample["encoder_rad"], self.teaching.limits,
                              self.args.axes, "replay start")
            self.target_encoder = pose.copy()
            self.references = [JointReference(pose[i], self.teaching.settings[i], self.teaching.limits[i])
                               for i in range(6)]

    def guard(self, sample, snapshots, phase, expected_enabled=(), **kwargs):
        super().guard(sample, snapshots, phase, expected_enabled, **kwargs)
        if not kwargs.get("braking"):
            check_pose(sample["encoder_rad"], self.teaching.limits, self.args.axes, phase)
            if self.args.replay and self.target_encoder is not None:
                self.check_tracking(sample)

    def check_tracking(self, sample):
        for i in self.args.axes:
            if abs(self.target_encoder[i]-sample["encoder_rad"][i]) > self.teaching.settings[i]["tracking_error_rad"]:
                raise StopTrial(f"J{i}: replay tracking error exceeds tracking_error_rad")

    def on_sample(self, elapsed, sample):
        if self.args.record:
            self.teaching.observe(elapsed, sample)

    def calculate_rows(self, sample, snapshots, factor):
        if not self.args.replay:
            return super().calculate_rows(sample, snapshots, factor)
        if self.target_encoder is None:
            raise StopTrial("replay reference not initialized")
        self.check_tracking(sample)
        q, rows = calculate(self.model, self.calibration, self.configs, self.replay_policy,
                            self.args, self.signs, sample["encoder_rad"], factor,
                            velocities=[s.state.vel for s in snapshots])
        for row in rows:
            i = row["axis"]
            setting = self.teaching.settings[i]
            row.update(mit_pos=self.target_encoder[i], mit_kp=setting["kp"]*factor,
                       kd=setting["kd"]*factor, target_encoder_rad=self.target_encoder[i],
                       error_rad=self.target_encoder[i]-sample["encoder_rad"][i],
                       hold_kp=setting["kp"]*factor, hold_kd=setting["kd"]*factor)
        return q, rows

    def tick(self, desired=None, *, factor=1.0, entry=False):
        now = time.monotonic()
        if self.last_tick is not None and now-self.last_tick > self.policy["max_loop_gap_s"]:
            raise StopTrial("replay loop delayed")
        dt = 1/self.args.hz if self.last_tick is None else now-self.last_tick
        self.last_tick = now
        self.poll()
        sample, snapshots = self.sample()
        self.guard(sample, snapshots, "replay", self.args.axes, allow_brake=True)
        if time.monotonic()-now > self.policy["max_loop_gap_s"]:
            raise StopTrial("replay poll delayed")
        if desired is not None:
            check_pose(desired, self.teaching.limits, self.args.axes, "replay target")
            # Substeps keep the explicit reference integrator stable on a PC
            # when a healthy tick lasts longer than the board's 10ms period.
            steps = max(1, math.ceil(dt/.01))
            for _ in range(steps):
                for i in self.args.axes:
                    self.target_encoder[i] = self.references[i].update(
                        desired[i], dt/steps, self.args.entry_speed if entry else None)
        deadline = time.monotonic()+min(self.policy["max_loop_gap_s"],
                                        self.args.stale_after-max(sample["ages_s"]))
        q, rows = self.calculate_rows(sample, snapshots, factor)
        self.send(rows, deadline)
        self.last_ramp_factor = factor
        if time.monotonic()-self.last_print >= 1/self.args.rate:
            print_rows(q, rows, True, sample.get("feedback_torques"))
            print("REPLAY raw target:", " ".join(f"J{i}={self.target_encoder[i]:+.5f}" for i in self.args.axes))
            self.last_print = time.monotonic()
        time.sleep(max(0, 1/self.args.hz-(time.monotonic()-now)))
        return sample

    def reach(self, goal, label, *, entry=False):
        distance = max(abs(goal[i]-self.target_encoder[i]) for i in self.args.axes)
        speed = min(self.args.entry_speed if entry else math.inf,
                    *(self.teaching.settings[i]["max_vel"] for i in self.args.axes))
        deadline = time.monotonic()+distance/speed+10.0
        while True:
            sample = self.tick(goal, entry=entry)
            pending = []
            for i in self.args.axes:
                ref_error = goal[i] - self.target_encoder[i]
                actual_error = goal[i] - sample["encoder_rad"][i]
                if not (abs(ref_error) < .002 and abs(actual_error) < .05):
                    pending.append((i, ref_error, actual_error))
            if not pending:
                return
            if time.monotonic() >= deadline:
                details = ", ".join(
                    f"J{i} goal={goal[i]:+.5f} actual={sample['encoder_rad'][i]:+.5f} "
                    f"error={err:+.5f}rad ({math.degrees(err):+.2f}deg) ref_error={ref:+.5f}rad"
                    for i, ref, err in pending)
                raise StopTrial(f"{label}: position not reached before timeout. {details}. "
                                "Required |error|<0.05rad, |ref_error|<0.002rad")


    def run(self):
        if self.args.record:
            print(f"TEACH RECORD | {self.args.record} | raw encoder rad | "
                  f"{'FREE补偿' if self.args.enable else '只读记录，不使能电机'}")
            return super().run()
        self.teaching.summary()
        self.initial_pose()
        self.arm()  # Captures fresh current references immediately before enable.
        self.run_started = time.monotonic()
        self.last_tick = None
        # Establish gravity + native current-position PD before moving anywhere.
        while time.monotonic()-self.run_started < self.args.ramp:
            self.tick(factor=min(1.0, (time.monotonic()-self.run_started)/self.args.ramp))
        self.tick()
        print("REPLAY ENTRY: 缓慢进入录制起点")
        self.reach(self.teaching.qs[0], "entry", entry=True)
        print(f"REPLAY PLAY: {self.args.speed:g}倍速")
        start = time.monotonic()
        while time.monotonic()-start < self.teaching.duration:
            elapsed = (time.monotonic()-start)*self.args.speed
            self.tick(interpolate(self.teaching.times, self.teaching.qs, elapsed))
        final = self.teaching.qs[-1]
        self.reach(final, "final")
        print(f"REPLAY HOLD: {self.args.end_hold:g}s")
        end = time.monotonic()+self.args.end_hold
        while time.monotonic() < end:
            self.tick(final)
        # Trial.stop freezes this final reference while ramping FF and gains.
