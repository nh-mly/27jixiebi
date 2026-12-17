"""Small-arm configuration and coherent CAN feedback validation."""
import math
import sys

from hardware.motor_config import DEFAULT_CONFIG
from dynamics.urdf_gravity import DEFAULT_CALIBRATION, DEFAULT_URDF, SMALL_ARM_MODEL_NAME


def apply_gravity_profile(args, parser):
    args.urdf = args.urdf or DEFAULT_URDF
    args.config = args.config or DEFAULT_CONFIG
    args.calibration = args.calibration or DEFAULT_CALIBRATION
    args.transport = args.transport or "dm-device"
    if not args.joints and not getattr(args, "enable", False):
        args.joints = [f"j{i}" for i in range(6)]


def check_calibration_role(model, calibration):
    if model.name != SMALL_ARM_MODEL_NAME or calibration.get("robot") != SMALL_ARM_MODEL_NAME:
        raise ValueError("expected Custom controller 2 model and calibration")
    if calibration.get("hardware_verified") is not True:
        print("Small arm: verify the vertical zero pose and each joint direction on hardware.", file=sys.stderr)


def check_mapping(configs, calibration):
    six = [c for c in configs if c.axis < 6]
    if [c.joint for c in six] != [f"J{i}" for i in range(6)]:
        raise ValueError("all six J0..J5 motors are required; J6 is excluded")
    for config, record in zip(six, calibration["joints"]):
        if (config.joint != record["joint"] or config.model != record["model"] or
                config.can_id != int(record["can_id"], 0) or
                config.feedback_id != int(record["feedback_id"], 0)):
            raise ValueError(f"{config.joint}: motor config differs from calibration; review mapping")
    return six


def coherent_sample(snapshots, configs, args):
    """Reject incomplete, faulted, stale, misaddressed or skewed six-axis inputs."""
    if len(snapshots) != 6 or len(configs) != 6:
        return None, "six complete joint snapshots are required"
    encoder, ages, sequences, statuses = [], [], [], []
    for config, snapshot in zip(configs, snapshots):
        if snapshot is None:
            return None, f"{config.joint}: waiting for feedback"
        state, age = snapshot.state, snapshot.feedback_age_s
        if not math.isfinite(age) or age < 0 or age > args.stale_after:
            return None, f"{config.joint}: stale/invalid feedback age"
        if state.status_code not in (0, 1) or state.fault_code != 0:
            return None, f"{config.joint}: fault/invalid status"
        if not all(math.isfinite(v) for v in (state.pos, state.vel, state.torq, state.t_mos, state.t_rotor)):
            return None, f"{config.joint}: nonfinite feedback"
        actual = getattr(state, "arbitration_id", None)
        if actual is not None and actual != config.feedback_id:
            return None, f"{config.joint}: unexpected feedback ID 0x{actual:X}"
        encoder.append(state.pos)
        ages.append(age)
        sequences.append(snapshot.feedback_sequence)
        statuses.append(state.status_code)
    if max(ages)-min(ages) > args.max_skew:
        return None, "six-axis timestamp spread exceeds --max-skew"
    return dict(encoder_rad=encoder, ages_s=ages, sequence=sequences, status=statuses), ""
