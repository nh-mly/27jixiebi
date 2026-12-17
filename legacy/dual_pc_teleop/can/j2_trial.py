"""Repeat the 5% small-arm elbow trial at the previously checked supported pose."""

import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
import tempfile
import time

import gravity_comp as app
from configs.roles import (MASTER_CALIBRATION, MASTER_MOTORS, MASTER_POLICY,
                           MASTER_TUNING, MASTER_URDF, ROOT)

# Encoder radians at the 2026-12-16 supported elbow trial, J0..J5.
REFERENCE = (1.188487, -1.445601, 2.546922, .238613, .225684, 1.645362)


class TrialMotor:
    def __init__(self, motor, mid):
        self.motor, self.mid, self.started = motor, mid, None
        self.request_feedback = motor.request_feedback
        self.get_register_f32 = motor.get_register_f32
        self.get_register_u32 = motor.get_register_u32
        self.close = motor.close

    def get_state_snapshot(self):
        snap = self.motor.get_state_snapshot()
        if snap is not None:
            if abs(snap.state.pos - REFERENCE[self.mid-1]) > .015:
                raise app.StopTrial(f"J{self.mid-1} outside the supported trial pose")
            if snap.feedback_age_s > .15:
                raise app.StopTrial("stale trial feedback")
        return snap

    def send_mit(self, p, v, kp, kd, tau):
        if (self.mid != 3 or (p, v, kp) != (0, 0, 0)
                or not 0 <= kd <= .07 or not -.036 <= tau <= 0):
            raise app.StopTrial("outside J2 trial bounds")
        if self.started is not None and time.monotonic() - self.started > 1.45:
            raise app.StopTrial("trial deadline expired")
        self.motor.send_mit(p, v, kp, kd, tau)

    def enable(self):
        if self.mid != 3 or self.started is not None:
            raise app.StopTrial("unexpected enable")
        self.started = time.monotonic()
        self.motor.enable()

    def disable(self):
        self.motor.disable()


class TrialBus:
    def __init__(self, controller):
        self.controller = controller
        self.poll_feedback_once = controller.poll_feedback_once
        self.close_bus = controller.close_bus
        self.close = controller.close

    def add_damiao_motor(self, mid, fid, model):
        return TrialMotor(self.controller.add_damiao_motor(mid, fid, model), mid)


def main(argv=None, *, controller_factory=None, log_dir=ROOT / "logs"):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--enable", action="store_true", help="one supported J2 trial, otherwise preview")
    opts = parser.parse_args(argv)
    cal = app.load_calibration(MASTER_CALIBRATION)
    motors = app.check_mapping(app.load_config(MASTER_MOTORS)[2], cal)
    models = ["4310", "4340", "4310", "4310", "3507", "3507"]
    if (cal["position_sign"] != [1]*6 or cal["encoder_zero_rad"] != [0]*6 or
            [(m.can_id, m.feedback_id, m.sdk_model) for m in motors] !=
            [(i+1, 0x51+i, model) for i, model in enumerate(models)]):
        parser.error("small-arm calibration or motor mapping changed")
    if opts.enable:
        if not sys.stdin.isatty():
            parser.error("use an interactive terminal for the powered trial")
        answer = input("仅限上次支撑姿态。已核对六轴零位与方向、J2 肘部、可立即断电并清空运动区后，输入 J2 进行一次 5% 短测，其他输入取消。\n> ")
        if answer.strip() != "J2":
            print("已取消，未连接电机。")
            return 1
        # Record only the operator's encoder checks for this invocation.
        cal.update(hardware_verified=True, verification_basis="operator checked encoder zero and directions",
                   torque_direction_verified=False)
    policy = json.loads(MASTER_POLICY.read_text(encoding="utf-8-sig"))
    policy.update(max_speed_rad_s=.18, brake_abort_speed_rad_s=.4, brake_timeout_s=.3,
                  max_loop_gap_s=.06, max_temperature_c=45)
    tuning = json.loads(MASTER_TUNING.read_text(encoding="utf-8-sig"))
    tuning["joints"]["j2"] = dict(gravity_gain=1, torque_limit_nm=.08, damping_kd=.07, torque_direction=1)
    with tempfile.TemporaryDirectory() as directory:
        args = ["--urdf", str(MASTER_URDF), "--config", str(MASTER_MOTORS),
                "--transport", "dm-device", "--mode", "free", "--scale", ".05",
                "--duration", ".70", "--ramp", ".25", "--brake-kd", ".07",
                "--hz", "50", "--rate", "4", "--show-torque"]
        for key, data in (("calibration", cal), ("policy", policy), ("tuning", tuning)):
            path = Path(directory) / (key + ".json")
            path.write_text(json.dumps(data), encoding="utf-8")
            args.extend(["--" + key, str(path)])
        phase = "5pct" if opts.enable else "preview"
        log = log_dir / f"small_arm_j2_{phase}_{datetime.now():%Y%m%d_%H%M%S_%f}.csv"
        print(f"J2 ±0.015 rad pose check on all axes. CSV {log}")
        args.extend(["--csv", str(log)])
        if opts.enable:
            args.append("--enable")
        args.append("j2")
        factory = controller_factory or app.backend_factory(app.parse_args(args))
        return app.main(args, controller_factory=lambda d, c: TrialBus(factory(d, c)))


if __name__ == "__main__":
    raise SystemExit(main())
