#!/usr/bin/env python3
"""Six-axis URDF gravity, selected-axis limited commissioning output.

Default: read registers/states and print candidate torques, no motor writes.
--enable: requires all six disabled/stationary, selected motors already in MIT,
then only selected motors are enabled/commanded. No homing or mode writes.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time

from check_gravity import check_mapping, coherent_sample
from motor_config import DEFAULT_CONFIG, load_config
from read_angle import backend_factory, nonnegative, positive, validate_transport, verify_limits
from teleop_follow import FollowTargets, load_limits
from urdf_gravity import (ArmModel, DEFAULT_CALIBRATION, DEFAULT_URDF, ROOT,
                          cross, dot, encoder_to_q, load_calibration, parse_output_joints, vector)

DEFAULT_POLICY = ROOT / "config/gravity_trial.json"
DEFAULT_TUNING = ROOT / "config/gravity_tuning.json"
FRICTION_DEFAULTS = {"friction_coulomb_nm": 0.0, "friction_viscous": 0.0,
                     "friction_deadband_rad_s": 0.05}
HOLD_DEFAULTS = {"hold_kp": 0.0, "hold_kd": 0.0, "hold_error_limit_rad": 0.35}
POSITION_MODES = ("lock", "follow")


class StopTrial(RuntimeError):
    pass


class Overspeed(StopTrial):
    pass


MIT_KD_MAX = 5.0
MIT_KD_STEP = MIT_KD_MAX/4095


def parse_args(argv=None):
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    from rm_comm.teleop import add_link_arguments

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--enable", action="store_true", help="enable/send to selected motors only")
    p.add_argument("--mode", choices=("free", *POSITION_MODES), default="free",
                   help="free: gravity/drag assist; lock: hold current pose; follow: track LAN targets")
    p.add_argument("--hold-kp", type=nonnegative, help="override selected joints' position stiffness, N.m/rad")
    p.add_argument("--hold-kd", type=nonnegative, help="override selected joints' position damping, N.m/(rad/s)")
    add_link_arguments(p, sender=False, required=False)
    p.add_argument("--follow-config", type=Path, help="measured per-axis limits for follow mode")
    p.add_argument("--follow-wait", type=positive, default=30.0, help="seconds to wait for operator engagement")
    offline = p.add_mutually_exclusive_group()
    offline.add_argument("--zero", action="store_true", help="offline model-zero calculation")
    offline.add_argument("--q", help="offline six URDF angles in radians; use --q=...")
    p.add_argument("--scale", type=nonnegative, default=0.1)
    for axis in range(6):
        p.add_argument(f"--scale-j{axis}", type=nonnegative, default=None,
                       help=f"gravity scale override for J{axis}; defaults to --scale")
    p.add_argument("--duration", type=nonnegative, default=3.0,
                   help="seconds after arming; default 3, 0 = until Ctrl+C; no maximum")
    p.add_argument("--ramp", type=positive, default=1.0, help="seconds for startup/shutdown ramp")
    p.add_argument("--hz", type=positive, default=50.0)
    p.add_argument("--speed-limit", type=positive, help="rad/s: selected-axis overspeed triggers D braking")
    p.add_argument("--brake-kd", type=positive, default=MIT_KD_MAX,
                   help="requested braking Kd, maximum 5; applied gain respects independent torque caps")
    p.add_argument("--rate", type=positive, default=5.0, help="print lines per second")
    p.add_argument("--show-torque", action="store_true",
                   help="show live driver torque feedback for selected joints and include it in CSV")
    p.add_argument("--invert", default="", help="reverse candidate torque sign for selected joints, e.g. j4,j5")
    p.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    p.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION)
    p.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    p.add_argument("--policy", type=Path, default=DEFAULT_POLICY)
    p.add_argument("--tuning", type=Path, default=DEFAULT_TUNING,
                   help="per-joint gains, total torque caps, damping and direction; read once at startup")
    p.add_argument("--transport", choices=("dm-serial", "dm-device"), default="dm-serial")
    p.add_argument("--serial-port", default="COM13")
    p.add_argument("--serial-baud", type=int, default=921600)
    p.add_argument("--verify-timeout-ms", type=int, default=1000,
                   help="wait for each range register, default 1000ms")
    p.add_argument("--verify-attempts", type=int, default=2,
                   help="read-only range verification attempts on timeout, default 2")
    p.add_argument("--csv", type=Path, help="pose and selected candidate/sent torque log")
    p.add_argument("joints", nargs="*", help="selected j0..j5, default j5; all six always read/computed")
    args = p.parse_args(argv)
    try:
        args.axes = parse_output_joints(args.joints)
        args.axis_scales = [getattr(args, f"scale_j{i}") if getattr(args, f"scale_j{i}") is not None
                            else args.scale for i in range(6)]
        if args.mode in POSITION_MODES and 5 in args.axes:
            raise ValueError(f"{args.mode} mode supports J0..J4 only; explicitly select joints, e.g. j4")
        if args.mode == "free" and (args.hold_kp is not None or args.hold_kd is not None):
            raise ValueError("--hold-kp/--hold-kd require --mode lock or follow")
        if args.mode == "follow":
            if args.zero or args.q is not None:
                raise ValueError("follow requires live feedback; use rm_comm.teleop preview for network-only checks")
            if not (args.bind_ip and args.peer_ip and args.follow_config):
                raise ValueError("follow requires --bind-ip, --peer-ip and --follow-config")
        args.inverted = parse_output_joints(args.invert.split(",")) if args.invert else ()
        if not set(args.inverted) <= set(args.axes):
            raise ValueError("--invert may name selected output joints only")
        if args.transport == "dm-device":
            args.serial_port = None
        validate_transport(args)
        if args.verify_timeout_ms <= 0 or not 1 <= args.verify_attempts <= 3:
            raise ValueError("--verify-timeout-ms must be >0; --verify-attempts must be 1..3")
        if not 10 <= args.hz <= 100 or args.rate > args.hz:
            raise ValueError("--hz must be 10..100 and --rate <= --hz")
        if args.brake_kd > MIT_KD_MAX:
            raise ValueError("--brake-kd must be >0 and <=5 (MIT encoding range)")
        if not 0.1 <= args.ramp <= 3 or (args.duration > 0 and args.ramp > args.duration):
            raise ValueError("--ramp must be 0.1..3 seconds and <= a finite nonzero --duration")
        if args.enable and (args.zero or args.q is not None):
            raise ValueError("offline --zero/--q cannot be used with --enable")
        if args.enable and args.mode == "free" and all(args.axis_scales[i] == 0 for i in args.axes):
            raise ValueError("--enable in free mode requires a positive gravity scale on a selected joint")
        if args.csv and (args.zero or args.q is not None):
            raise ValueError("--csv is for live readout/trial only")
        if args.show_torque and (args.zero or args.q is not None):
            raise ValueError("--show-torque requires live motor feedback")
    except ValueError as exc:
        p.error(str(exc))
    # Fixed freshness checks cannot be weakened by a mistaken command-line argument.
    args.stale_after, args.max_skew = 0.2, 0.1
    return args


def load_tuning(path):
    # The Chinese `units` and `usage_notes` fields in this JSON are human-facing
    # help text. Keep parameter values under joints strict so typos still fail.
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if data.get("schema_version") != 1:
        raise ValueError("unsupported gravity tuning schema_version")
    joints = data.get("joints")
    if not isinstance(joints, dict) or set(joints) != {f"j{i}" for i in range(6)}:
        raise ValueError("gravity tuning must contain exactly j0..j5")
    records = []
    required = {"gravity_gain", "torque_limit_nm", "damping_kd", "torque_direction"}
    optional = set(FRICTION_DEFAULTS) | set(HOLD_DEFAULTS)
    legacy_integral = {"hold_ki", "hold_i_limit_nm"}
    for i in range(6):
        record = joints[f"j{i}"]
        if (not isinstance(record, dict) or not required <= set(record) or
                set(record)-required-optional-legacy_integral):
            raise ValueError(f"j{i}: expected tuning fields {sorted(required)} "
                             f"and optional {sorted(optional)}")
        # Previously saved tuning files remain valid with friction disabled.
        record = {**FRICTION_DEFAULTS, **HOLD_DEFAULTS, **record}
        for key in record:
            value = record[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"j{i}.{key} must be a finite number")
        if record["gravity_gain"] < 0 or record["damping_kd"] < 0 or record["torque_limit_nm"] <= 0:
            raise ValueError(f"j{i}: gains must be >=0 and torque limit >0")
        if record["torque_direction"] not in (-1, 1):
            raise ValueError(f"j{i}.torque_direction must be +1 or -1")
        if (record["friction_coulomb_nm"] < 0 or record["friction_viscous"] < 0 or
                record["friction_deadband_rad_s"] <= 0):
            raise ValueError(f"j{i}: friction coefficients must be >=0 and deadband >0")
        if record["hold_kp"] < 0 or record["hold_kd"] < 0 or record["hold_error_limit_rad"] <= 0:
            raise ValueError(f"j{i}: hold gains must be >=0 and hold_error_limit_rad >0")
        if record.pop("hold_ki", 0.0) != 0:
            raise ValueError(f"j{i}: integral hold was removed; remove hold_ki and hold_i_limit_nm from tuning")
        if record.pop("hold_i_limit_nm", 0.0) < 0:
            raise ValueError(f"j{i}: remove the obsolete hold_i_limit_nm from tuning")
        record["torque_direction"] = int(record["torque_direction"])
        records.append(record)
    return records


def load_policy(path, tuning_path=DEFAULT_TUNING):
    policy = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if "torque_cap_nm" in policy:
        raise ValueError("torque_cap_nm moved to gravity_tuning.json: use per-joint torque_limit_nm")
    policy["joint_tuning"] = load_tuning(tuning_path)
    policy["torque_cap_nm"] = [record["torque_limit_nm"] for record in policy["joint_tuning"]]
    for key in ("max_speed_rad_s", "max_temperature_c", "max_loop_gap_s",
                "brake_abort_speed_rad_s", "brake_timeout_s", "brake_stop_speed_rad_s", "brake_settle_s"):
        v = float(policy[key])
        if not math.isfinite(v) or v <= 0:
            raise ValueError(f"invalid trial policy: {key}")
        policy[key] = v
    if not policy["brake_stop_speed_rad_s"] < policy["max_speed_rad_s"] < policy["brake_abort_speed_rad_s"]:
        raise ValueError("require brake stop speed < trigger speed < braking abort speed")
    if policy["brake_settle_s"] >= policy["brake_timeout_s"]:
        raise ValueError("brake settle interval must be shorter than timeout")
    return policy


def torque_step(config):
    """Classic Damiao MIT tau is a 12-bit signed-range mapped field."""
    return 2*config.mapping_limits[2]/4095


def j5_peak_bound(model):
    # J5's only downstream body is link6. Distance of its COM from its joint
    # axis bounds its gravity moment for every orientation of the other axes.
    axis, com = model.joints[5]["axis"], model.links[6]["com"]
    radial = cross(axis, com)
    return model.links[6]["mass"]*9.80665*math.sqrt(dot(radial, radial))


def prepare(args, model, calibration, configs, policy):
    for axis in args.axes:
        record = policy["joint_tuning"][axis]
        for key in ("hold_kp", "hold_kd"):
            if getattr(args, key) is not None:
                record[key] = getattr(args, key)
        if args.mode in POSITION_MODES and (record["hold_kp"] <= 0 or record["hold_kd"] <= 0):
            raise ValueError(f"J{axis}: {args.mode} requires hold_kp>0 and hold_kd>0; "
                             "set tuning or --hold-kp/--hold-kd before enabling")
    if args.speed_limit is not None:
        if not policy["brake_stop_speed_rad_s"] < args.speed_limit <= 3.0:
            raise ValueError("--speed-limit must be above brake stop speed and <=3.0 rad/s")
        policy["max_speed_rad_s"] = args.speed_limit
        # Keep a distinct braking envelope above the requested trigger. The
        # gain limiter below uses this effective envelope, not the old value.
        policy["brake_abort_speed_rad_s"] = max(policy["brake_abort_speed_rad_s"], 2*args.speed_limit)
    for axis in range(6):
        cap, step = policy["torque_cap_nm"][axis], torque_step(configs[axis])
        _, velocity_range, torque_range = configs[axis].mapping_limits
        if cap <= step or cap > torque_range:
            raise ValueError(f"J{axis}: cap must exceed one MIT step and not exceed verified mapping range")
        record = policy["joint_tuning"][axis]
        if (record["friction_coulomb_nm"] or record["friction_viscous"]) and (
                record["friction_deadband_rad_s"] < 2*velocity_range/4095):
            raise ValueError(f"J{axis}: friction deadband must be >= one velocity encoding step")
    if args.enable and 5 in args.axes:
        peak = j5_peak_bound(model)*args.axis_scales[5]*policy["joint_tuning"][5]["gravity_gain"]
        step = torque_step(configs[5])
        if peak < step/2:
            raise ValueError(f"J5 below MIT resolution: scaled theoretical maximum {peak:.8f} N.m "
                             f"< half step {step/2:.8f} N.m. Preview only; no dithering or forced amplification.")
    signs = [int(v)*record["torque_direction"] for v, record in
             zip(calibration["position_sign"], policy["joint_tuning"])]
    for axis in args.inverted:
        signs[axis] *= -1
    print("OUTPUT REQUESTED: preflight first; no motors enabled yet" if args.enable else
          "PREVIEW ONLY: no enable, disable, mode write or MIT control")
    print("All J0..J5 read/computed; selected=" + ",".join(f"J{i}" for i in args.axes))
    print(f"Mode={args.mode}; " + ("start at the current pose; software PD; friction assist OFF; "
          "normal damping_kd replaced by hold_kd" if args.mode in POSITION_MODES else "free gravity and drag assist"))
    duration_text = f"{args.duration:g}s" if args.duration else "unlimited (Ctrl+C to stop)"
    print(f"scale={args.scale:g} (global default) duration={duration_text} ramp={args.ramp:g}s; "
          "MIT kp=kd=0 in normal mode; gravity+position+damping+friction share total torque cap; no homing")
    print(f"Tuning file: {args.tuning} (loaded once; restart after edits)")
    trigger = ("Follow per-axis overspeed" if args.mode == "follow"
               else f"Overspeed >{policy['max_speed_rad_s']:g}rad/s")
    print(f"{trigger}: p=v=tau_ff=kp=0, "
          f"request Kd={args.brake_kd:g}, bounded by torque caps; no automatic compensation restart")
    print(f"Braking abort speed >= {policy['brake_abort_speed_rad_s']:g}rad/s; "
          "applied Kd accounts for this envelope")
    print("Relative travel-from-start guard: OFF for all six axes")
    print("Motor torque signs are virtual-work candidates; NOT physically verified.")
    for i in args.axes:
        record = policy["joint_tuning"][i]
        axis_scale = args.axis_scales[i]
        effective = axis_scale*record["gravity_gain"]
        if not math.isfinite(effective):
            raise ValueError(f"J{i}: effective gravity gain is nonfinite")
        print(f"J{i} candidate_sign={signs[i]:+d} scale={axis_scale:g} "
              f"gravity_gain={record['gravity_gain']:g} "
              f"effective_gain={effective:g} damping_kd={record['damping_kd']:g} "
              f"hold_kp={record['hold_kp']:g} hold_kd={record['hold_kd']:g} "
              f"hold_error_limit={record['hold_error_limit_rad']:g}rad "
              f"torque_direction={record['torque_direction']:+d} cap={policy['torque_cap_nm'][i]:.5f}N.m "
              f"friction_coulomb={record['friction_coulomb_nm']:g}N.m "
              f"friction_viscous={record['friction_viscous']:g} "
              f"friction_deadband={record['friction_deadband_rad_s']:g}rad/s "
              f"MIT_step={torque_step(configs[i]):.8f}N.m "
              f"brake_Kd_applied={brake_gain(configs[i], policy, args.brake_kd):.6f}")
    if 5 in args.axes:
        print(f"J5 scaled model peak <= {j5_peak_bound(model)*args.axis_scales[5]*policy['joint_tuning'][5]['gravity_gain']:.8f} N.m; "
              "a small requested value is not a precisely representable motor output")
    return signs


def verify_motor(motor, config, args):
    """Retry read-only timeouts before arming; never retry a scale mismatch."""
    for attempt in range(1, args.verify_attempts+1):
        print(f"VERIFY {config.describe()} attempt={attempt}/{args.verify_attempts} "
              f"register_timeout={args.verify_timeout_ms}ms", flush=True)
        try:
            return verify_limits(motor, config, args.verify_timeout_ms)
        except RuntimeError as exc:
            message = str(exc).lower()
            timed_out = "register" in message and ("timeout" in message or "not received" in message)
            if timed_out and attempt < args.verify_attempts:
                print(f"READ RETRY {config.joint}: {exc}", file=sys.stderr)
                continue
            raise StopTrial(f"{config.describe()}: range verification failed: {exc}; "
                            "no motors have been enabled") from exc
        except ValueError as exc:
            raise StopTrial(f"{config.describe()}: {exc}; no motors have been enabled") from exc


def brake_gain(config, policy, requested):
    """Bound the entire D contribution, not only the (zero) feedforward field.

    Reserve worst-case one torque code, one Kd code and target-velocity
    quantization. This is an estimate within the monitored velocity envelope,
    not a hardware torque limiter or a guarantee between feedback samples.
    """
    cap = policy["torque_cap_nm"][config.axis]
    velocity_bound = policy["brake_abort_speed_rad_s"] + config.mapping_limits[1]/4095
    gain_bound = (cap-torque_step(config))/velocity_bound
    allowed = max(0, min(requested, gain_bound)-MIT_KD_STEP)
    return math.floor(allowed/MIT_KD_STEP)*MIT_KD_STEP


def friction_torque(velocity, record):
    """Velocity-following assist, zero near rest; no remembered direction.

    Smooth Coulomb onset from deadband to twice deadband. The viscous term
    uses only speed above deadband. This cannot identify user intent or
    compensate breakaway friction while stationary.
    """
    excess = max(0.0, abs(velocity)-record["friction_deadband_rad_s"])
    if excess == 0:
        return 0.0
    blend = min(1.0, excess/record["friction_deadband_rad_s"])
    magnitude = record["friction_coulomb_nm"]*blend + record["friction_viscous"]*excess
    return math.copysign(magnitude, velocity)


def calculate(model, calibration, configs, policy, args, signs, encoder, ramp_factor=1.0,
              velocities=None, target_encoder=None):
    # Per-axis scales affect gravity; damping, friction and lock gains are independent.
    velocities = [0.0]*6 if velocities is None else vector(velocities, 6)
    encoder = vector(encoder, 6)
    position_control = args.mode in POSITION_MODES
    if position_control:
        if target_encoder is None:
            raise StopTrial(f"{args.mode} target not captured; refusing output")
        target_encoder = vector(target_encoder, 6)
    q = encoder_to_q(encoder, calibration)
    torques = model.evaluate(q)["hold_torque"]
    rows = []
    for axis in args.axes:
        record = policy["joint_tuning"][axis]
        axis_scale = args.axis_scales[axis]
        effective_gain = axis_scale*record["gravity_gain"]
        gravity_nm = torques[axis]*signs[axis]*effective_gain*ramp_factor
        # Motor-coordinate software damping is independent of gravity sign
        # and global gravity scale. Sum first, then clamp the total, so normal
        # damping cannot silently bypass the torque cap through native Kd.
        error = target_encoder[axis]-encoder[axis] if position_control else 0.0
        if position_control and abs(error) > record["hold_error_limit_rad"]:
            raise StopTrial(f"J{axis}: {args.mode} tracking error exceeds hold_error_limit_rad")
        position_nm = record["hold_kp"]*error*ramp_factor if position_control else 0.0
        damping_gain = record["hold_kd"] if position_control else record["damping_kd"]
        damping_nm = -damping_gain*velocities[axis]*ramp_factor
        # Velocity-following friction assist can encourage drift. Disable it
        # in lock mode instead of fighting it with another control term.
        friction_nm = 0.0 if position_control else friction_torque(velocities[axis], record)*ramp_factor
        requested = gravity_nm+position_nm+damping_nm+friction_nm
        # Reserve one entire code step for native floating-point/quantization
        # error. The documented cap bounds estimated decoded wire torque too.
        # Apply one shared per-axis output cap after summing all active terms.
        usable = policy["torque_cap_nm"][axis]-torque_step(configs[axis])
        command = max(-usable, min(usable, requested))
        if not all(math.isfinite(v) for v in
                   (torques[axis], axis_scale, effective_gain, gravity_nm, position_nm, damping_nm, friction_nm,
                    requested, command)):
            raise StopTrial("nonfinite calculated torque")
        rows.append(dict(axis=axis, model_nm=torques[axis], candidate_nm=requested,
                         command_nm=command, limited=command != requested,
                         gravity_nm=gravity_nm, damping_nm=damping_nm, friction_nm=friction_nm,
                         position_nm=position_nm, target_encoder_rad=target_encoder[axis] if position_control else "",
                         error_rad=error if position_control else "", hold_kp=record["hold_kp"] if position_control else 0.0,
                         hold_kd=record["hold_kd"] if position_control else 0.0,
                         friction_coulomb_nm=record["friction_coulomb_nm"],
                         friction_viscous=record["friction_viscous"],
                         friction_deadband_rad_s=record["friction_deadband_rad_s"],
                         scale=axis_scale, effective_gain=effective_gain, damping_kd=record["damping_kd"],
                         torque_limit_nm=record["torque_limit_nm"],
                         candidate_sign=signs[axis], velocity_rad_s=velocities[axis],
                         below_half_step=abs(command) < torque_step(configs[axis])/2))
    return q, rows


def print_rows(q, rows, enabled, feedback_torques=None):
    print("q_deg=" + ",".join(f"{math.degrees(v):+.2f}" for v in q) + " | " + " | ".join(
        f"J{r['axis']} model={r['model_nm']:+.8f} candidate={r['candidate_nm']:+.8f} "
        f"gravity={r['gravity_nm']:+.8f} damping={r['damping_nm']:+.8f} friction={r['friction_nm']:+.8f} " +
        (f"target={r['target_encoder_rad']:+.5f}rad error={r['error_rad']:+.5f}rad "
        f"position={r['position_nm']:+.8f} " if r['target_encoder_rad'] != "" else "") +
        f"{'send_arg' if enabled else 'would_send'}={r['command_nm']:+.8f}N.m" +
        (f" feedback_torque={feedback_torques[r['axis']]:+.5f}N.m"
         if feedback_torques is not None else "") +
        (" LIMIT" if r["limited"] else "") + (" BELOW_HALF_STEP" if r["below_half_step"] else "")
        for r in rows), flush=True)


def open_log(path, axes, *, show_torque=False):
    if not path:
        return None, None
    header = (["time_s", "phase", "mode", "scale", "ramp_factor"] + [f"enc{i}_rad" for i in range(6)] +
              [f"q{i}_rad" for i in range(6)] +
              [f"j{i}_{key}" for i in axes for key in
               ("model_nm", "candidate_nm", "command_arg_nm", "sent", "limited", "kd_arg",
                "gravity_nm", "damping_nm", "scale", "effective_gain", "damping_kd", "torque_limit_nm",
                "candidate_sign", "velocity_rad_s", "friction_nm", "friction_coulomb_nm",
                "friction_viscous", "friction_deadband_rad_s", "position_nm", "target_encoder_rad",
                "error_rad", "hold_kp", "hold_kd")])
    if show_torque:
        header.extend(f"j{i}_feedback_torque_nm" for i in axes)
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists() and path.stat().st_size:
        with path.open(encoding="utf-8", newline="") as source:
            if next(csv.reader(source), None) != header:
                raise ValueError("CSV header differs; choose a new filename")
    handle = path.open("a", encoding="utf-8", newline="")
    writer = csv.writer(handle)
    if handle.tell() == 0:
        writer.writerow(header)
    return handle, writer


class Trial:
    def __init__(self, args, model, calibration, configs, policy, signs, ctrl, motors,
                 writer=None, log_handle=None, *, follow=None):
        self.args, self.model, self.calibration = args, model, calibration
        self.configs, self.policy, self.signs = configs, policy, signs
        self.ctrl, self.motors, self.writer = ctrl, motors, writer
        self.log_handle = log_handle
        self.attempted, self.last_commands = [], {}
        self.braking_latched = False
        self.run_started = None
        self.last_ramp_factor = 0.0
        self.target_encoder = None
        self.follow = follow

    def capture_target(self, sample):
        if self.follow is not None:
            print("FOLLOW WAIT: align arms, release the small-arm button, then press and hold", flush=True)
            self.follow.wait(self.args.follow_wait)
            sample = self.initial_pose()
            self.follow.seed(encoder_to_q(sample["encoder_rad"], self.calibration))
            self.target_encoder = vector(sample["encoder_rad"], 6)
            print("FOLLOW READY: local reference starts at the measured pose", flush=True)
        elif self.args.mode == "lock":
            if self.target_encoder is not None:
                raise StopTrial("lock target may only be captured once per run")
            self.target_encoder = vector(sample["encoder_rad"], 6)
            print("LOCK TARGET (raw rad, captured before enable; no homing): " + " ".join(
                f"J{i}={self.target_encoder[i]:+.6f}" for i in self.args.axes), flush=True)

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
        if self.follow is not None:
            self.follow.check_pose(encoder_to_q(sample["encoder_rad"], self.calibration))
        for axis, snapshot in enumerate(snapshots):
            state = snapshot.state
            if max(state.t_mos, state.t_rotor) > self.policy["max_temperature_c"]:
                raise StopTrial(f"J{axis}: temperature exceeds trial limit")
            if self.args.enable:
                expected = 1 if axis in enabled else 0
                if state.status_code != expected:
                    raise StopTrial(f"J{axis}: expected status {expected}, got {state.status_code} ({phase})")
            if (self.args.mode in POSITION_MODES and self.target_encoder is not None and
                    axis in self.args.axes and not braking and
                    abs(self.target_encoder[axis]-state.pos) > self.policy["joint_tuning"][axis]["hold_error_limit_rad"]):
                raise StopTrial(f"J{axis}: {self.args.mode} tracking error exceeds hold_error_limit_rad")
        # Evaluate all health checks first: a fault, lost axis, unselected
        # overspeed must never be hidden by a braking event.
        overspeed = []
        for axis, snapshot in enumerate(snapshots):
            speed = abs(snapshot.state.vel)
            speed_limit = self.policy["max_speed_rad_s"]
            if self.follow is not None and axis in self.follow.limits:
                speed_limit = self.follow.limits[axis].actual_speed_rad_s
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

    def initial_pose(self):
        deadline, stable_since, previous = time.monotonic()+5.0, None, None
        last_reason = "waiting for all six axes"
        while time.monotonic() < deadline:
            if self.follow is not None and self.follow.receiver.started:
                self.follow.check_link()
            self.poll()
            try:
                sample, snapshots = self.sample()
            except StopTrial as exc:
                last_reason = str(exc)
                time.sleep(1/self.args.hz)
                continue
            self.guard(sample, snapshots, "preflight")
            if not self.args.enable and self.args.mode == "free":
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
        # Blocking register reads may age earlier state; collect another stable,
        # fully disabled six-axis pose before any control or enable frame.
        self.capture_target(self.initial_pose())
        armed = []
        for axis in self.args.axes:
            sample, snapshots = self.sample()
            self.guard(sample, snapshots, "before enable", armed)
            if self.follow is not None:
                self.follow.check_link()
            # Track before any potentially partial native write, so failed
            # enable calls still lead to selected-axis disable attempts.
            self.attempted.append(axis)
            previous_sequence = snapshots[axis].feedback_sequence
            self.motors[axis].send_mit(0, 0, 0, 0, 0)
            if self.follow is not None:
                self.follow.check_link()
            self.motors[axis].enable()
            self.last_commands[axis] = 0.0
            deadline = time.monotonic()+0.5
            while time.monotonic() < deadline:
                self.poll()
                sample, snapshots = self.sample()
                if self.follow is not None:
                    self.follow.check_link()
                if sample["status"][axis] == 1 and snapshots[axis].feedback_sequence > previous_sequence:
                    self.guard(sample, snapshots, "enable acknowledgement", armed+[axis])
                    armed.append(axis)
                    break
                self.guard(sample, snapshots, "waiting for enable", armed)
                time.sleep(1/self.args.hz)
            else:
                raise StopTrial(f"J{axis}: enable not acknowledged")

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
            if self.follow is not None:
                reference = self.follow.step(1 / self.args.hz)
                self.target_encoder = [
                    zero + sign * angle for zero, sign, angle in
                    zip(self.calibration["encoder_zero_rad"], self.calibration["position_sign"], reference)
                ]
                command_deadline = min(command_deadline, self.follow.receiver.deadline)
            factor = min(1.0, elapsed/self.args.ramp) if self.args.enable else 1.0
            q, rows = calculate(self.model, self.calibration, self.configs, self.policy,
                                self.args, self.signs, sample["encoder_rad"], factor,
                                velocities=[s.state.vel for s in snapshots], target_encoder=self.target_encoder)
            if self.args.enable:
                self.send(rows, command_deadline)
                self.last_ramp_factor = factor
            self.write_log(elapsed, "enabled" if self.args.enable else "preview", factor, sample, q, rows)
            if time.monotonic()-last_print >= 1/self.args.rate:
                if self.follow is not None:
                    print("FOLLOW (model rad): " + " | ".join(
                        f"J{i} requested={self.follow.command.target_rad[i]:+.4f} "
                        f"reference={self.follow.reference[i]:+.4f} measured={q[i]:+.4f}"
                        for i in self.args.axes), flush=True)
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
                ([feedback_torques[row["axis"]] for row in rows] if feedback_torques is not None else []))

    def brake(self):
        """Latched D-only braking with a bounded lifetime; never resume gravity.

        MIT p_des=v_des=tau_ff=Kp=0. Kd is a damping gain, not torque, and
        inherently opposes measured motor-coordinate velocity. At rest the D
        term vanishes: this is not a position hold or a guaranteed arrest.
        """
        self.braking_latched = True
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
        """Healthy stop ramps; abnormal stop immediately attempts disable.

        No calls to unselected motors. No controls at all in preview mode.
        Host death/unplugging cannot be handled by Python; external support is
        required and a motor-side communication watchdog is not assumed here.
        """
        errors, ramp_failed = [], False
        if normal and self.attempted and not self.braking_latched:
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
                    q, rows = calculate(self.model, self.calibration, self.configs, self.policy,
                                        self.args, self.signs, sample["encoder_rad"], factor,
                                        velocities=[s.state.vel for s in snapshots], target_encoder=self.target_encoder)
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


def main(argv=None, *, controller_factory=None):
    args = parse_args(argv)
    ctrl, motors, handle, trial = None, [], None, None
    follow, link = None, None
    code, normal = 2, False
    try:
        model, calibration = ArmModel(args.urdf), load_calibration(args.calibration)
        device, channel, configs = load_config(args.config)
        configs = check_mapping(configs, calibration)
        policy = load_policy(args.policy, args.tuning)
        signs = prepare(args, model, calibration, configs, policy)
        if args.mode == "follow":
            from rm_comm.teleop import open_link, open_receiver

            limits = load_limits(args.follow_config, args.axes, policy)
            for axis, limit in limits.items():
                zero = calibration["encoder_zero_rad"][axis]
                sign = calibration["position_sign"][axis]
                endpoint_max = max(abs(zero + sign * angle) for angle in (limit.min_rad, limit.max_rad))
                if endpoint_max > configs[axis].mapping_limits[0]:
                    raise ValueError(f"J{axis}: follow limits exceed the encoder position range")
                print(f"FOLLOW J{axis}: {limit}")
            policy["brake_stop_speed_rad_s"] = min(
                policy["brake_stop_speed_rad_s"], min(limit.actual_speed_rad_s for limit in limits.values()) / 4)
            link = open_link(args)
            follow = FollowTargets(open_receiver(args, link, args.axes, require_release=True), limits)
        if args.zero or args.q is not None:
            q = vector(args.q.split(","), 6) if args.q is not None else [0]*6
            encoder = [z+s*angle for z, s, angle in zip(calibration["encoder_zero_rad"], calibration["position_sign"], q)]
            q, rows = calculate(model, calibration, configs, policy, args, signs, encoder,
                                target_encoder=encoder if args.mode == "lock" else None)
            print_rows(q, rows, False)
            return 0
        handle, writer = open_log(args.csv, args.axes, show_torque=args.show_torque)
        factory = controller_factory or backend_factory(args)
        ctrl = factory(device, channel)
        for config in configs:
            motor = ctrl.add_damiao_motor(config.can_id, config.feedback_id, config.sdk_model)
            motors.append(motor)
            verify_motor(motor, config, args)
            print("VERIFIED " + config.describe())
        trial = Trial(args, model, calibration, configs, policy, signs, ctrl, motors, writer, handle, follow=follow)
        trial.run()
        code, normal = 0, True
    except Overspeed as exc:
        print(f"STOP: {exc}; cancelling gravity feedforward and entering D braking", file=sys.stderr)
        code = 2
        try:
            trial.brake()
        except BaseException as brake_error:
            print(f"Braking ended: {brake_error}; disabling selected axes", file=sys.stderr)
    except KeyboardInterrupt:
        print("Interrupted; stopping selected axes", file=sys.stderr)
        code, normal = 130, True
    except (OSError, RuntimeError, ValueError, ImportError, KeyError, TypeError) as exc:
        print(f"STOP: {exc}", file=sys.stderr)
        code = 2
    finally:
        if trial is not None and not trial.stop(normal and follow is None):
            code = 2
        if ctrl is not None:
            try:
                ctrl.close_bus()
            except BaseException as exc:
                print(f"close_bus failed: {exc}; handles retained until process exit", file=sys.stderr)
                code = 2
            else:
                try:
                    for motor in motors:
                        motor.close()
                    ctrl.close()
                except BaseException as exc:
                    print(f"resource cleanup failed: {exc}", file=sys.stderr)
                    code = 2
        if handle:
            handle.close()
        if link is not None:
            link.close()
    return code


if __name__ == "__main__":
    raise SystemExit(main())
