"""Gravity feedforward, drive damping, position terms and per-axis limits."""
import json
import math
from pathlib import Path
from dynamics.urdf_gravity import ROOT, GRAVITY, SMALL_ARM_MODEL_NAME, cross, dot, encoder_to_q, vector

DEFAULT_POLICY = ROOT / "config/gravity_trial.json"
DEFAULT_TUNING = ROOT / "config/gravity_tuning_empty.json"
FRICTION_DEFAULTS = {"friction_coulomb_nm": 0.0, "friction_viscous": 0.0,
                     "friction_deadband_rad_s": 0.05}
HOLD_DEFAULTS = {"hold_kp": 0.0, "hold_kd": 0.0, "hold_error_limit_rad": 0.35,
                 "hold_ki": 0.0, "hold_i_limit_nm": 0.0,
                 "hold_i_zone_rad": 0.1, "hold_i_deadband_rad": 0.001}
POSITION_MODES = ("lock",)


class StopTrial(RuntimeError):
    pass


class Overspeed(StopTrial):
    pass


MIT_KD_MAX = 5.0
MIT_KP_MAX = 500.0
MIT_KD_STEP = MIT_KD_MAX/4095


def load_tuning(path, *, robot=None):
    # The Chinese `units` and `usage_notes` fields in this JSON are human-facing
    # help text. Keep parameter values under joints strict so typos still fail.
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if robot is not None and (robot == SMALL_ARM_MODEL_NAME) != (data.get("robot") == SMALL_ARM_MODEL_NAME):
        raise ValueError("gravity tuning and URDF belong to different arms")
    if data.get("schema_version") != 1:
        raise ValueError("unsupported gravity tuning schema_version")
    joints = data.get("joints")
    if not isinstance(joints, dict) or set(joints) != {f"j{i}" for i in range(6)}:
        raise ValueError("gravity tuning must contain exactly j0..j5")
    records = []
    required = {"gravity_gain", "torque_limit_nm", "damping_kd", "torque_direction"}
    optional = set(FRICTION_DEFAULTS) | set(HOLD_DEFAULTS)
    for i in range(6):
        record = joints[f"j{i}"]
        if (not isinstance(record, dict) or not required <= set(record) or
                set(record)-required-optional):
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
        validate_integral(record, f"j{i}")
        record["torque_direction"] = int(record["torque_direction"])
        records.append(record)
    return records


def validate_integral(record, label):
    for key in ("hold_ki", "hold_i_limit_nm", "hold_i_zone_rad", "hold_i_deadband_rad"):
        value = record[key]
        if isinstance(value, bool) or not math.isfinite(value) or value < 0:
            raise ValueError(f"{label}.{key} must be finite and nonnegative")
    if (record["hold_i_zone_rad"] <= record["hold_i_deadband_rad"] or
            (record["hold_ki"] > 0 and (record["hold_i_limit_nm"] <= 0 or
             record["hold_i_zone_rad"] > record["hold_error_limit_rad"]))):
        raise ValueError(f"{label}: require deadband < I zone <= tracking limit and a positive I torque limit when Ki>0")


def load_policy(path, tuning_path=DEFAULT_TUNING, *, robot=None, small_arm_free=False):
    policy = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if policy.get("free_damping", "software") not in ("motor", "software"):
        raise ValueError("free_damping must be motor or software")
    if policy.get("free_damping") == "motor" and policy.get("robot") != SMALL_ARM_MODEL_NAME:
        raise ValueError("motor-side free damping requires the small-arm profile")
    if robot is not None and (robot == SMALL_ARM_MODEL_NAME) != (policy.get("robot") == SMALL_ARM_MODEL_NAME):
        raise ValueError("trial policy and URDF belong to different arms")
    if "torque_cap_nm" in policy:
        raise ValueError("torque_cap_nm moved to gravity_tuning.json: use per-joint torque_limit_nm")
    policy["joint_tuning"] = load_tuning(tuning_path, robot=robot)
    policy["torque_cap_nm"] = [record["torque_limit_nm"] for record in policy["joint_tuning"]]
    keys = ("max_temperature_c", "max_loop_gap_s")
    if not small_arm_free:
        keys += ("max_speed_rad_s", "brake_abort_speed_rad_s", "brake_timeout_s",
                 "brake_stop_speed_rad_s", "brake_settle_s")
    for key in keys:
        v = float(policy[key])
        if not math.isfinite(v) or v <= 0:
            raise ValueError(f"invalid trial policy: {key}")
        policy[key] = v
    if small_arm_free:
        return policy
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
    return model.links[6]["mass"]*abs(GRAVITY[2])*math.sqrt(dot(radial, radial))


def motor_budget(config, policy, kd, *, free_velocity=None):
    """Reserve driver damping and one torque code, using the latest speed in free mode."""
    available = policy["torque_cap_nm"][config.axis] - torque_step(config)
    if kd:
        # Keep the original low-speed torque reserve. Above it, use measured
        # speed to estimate damping torque, without entering a braking state.
        speed = (policy["brake_abort_speed_rad_s"] if free_velocity is None
                 else max(1.0, abs(free_velocity)))
        bound = speed + config.mapping_limits[1]/4095
        if free_velocity is not None and abs(free_velocity) > 1.0:
            kd = min(kd, max(0.0, available/bound - MIT_KD_STEP))
            return kd, max(0.0, available - (kd + MIT_KD_STEP)*bound)
        available -= (kd + MIT_KD_STEP)*bound
    if available <= 0:
        raise ValueError(f"{config.joint}: torque cap too small for motor damping")
    return kd, available


def prepare(args, model, calibration, configs, policy):
    driver_damping = args.mode == "free" and policy.get("free_damping") == "motor"
    for axis in args.axes:
        record = policy["joint_tuning"][axis]
        if driver_damping and record["damping_kd"] > MIT_KD_MAX:
            raise ValueError(f"J{axis}: motor damping exceeds MIT Kd range")
        for key in ("hold_kp", "hold_kd", "hold_ki", "hold_i_limit_nm"):
            if getattr(args, key, None) is not None:
                record[key] = getattr(args, key)
        validate_integral(record, f"J{axis}")
        if args.mode in POSITION_MODES and record["hold_i_limit_nm"] > policy["torque_cap_nm"][axis]-torque_step(configs[axis]):
            raise ValueError(f"J{axis}: integral torque limit exceeds feedforward budget")
        if args.mode in POSITION_MODES and (record["hold_kp"] <= 0 or record["hold_kd"] <= 0):
            raise ValueError(f"J{axis}: {args.mode} requires hold_kp>0 and hold_kd>0; "
                             "set tuning or --hold-kp/--hold-kd before enabling")
        if args.mode in POSITION_MODES and (record["hold_kp"] > MIT_KP_MAX or record["hold_kd"] > MIT_KD_MAX):
            raise ValueError(f"J{axis}: native MIT LOCK requires 0<Kp<=500 and 0<Kd<=5; "
                             "adjust hold_kp/hold_kd (no silent clipping)")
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
        if driver_damping and axis in args.axes:
            motor_budget(configs[axis], policy, record["damping_kd"],
                         free_velocity=0.0 if args.small_arm_free else None)
        if (record["friction_coulomb_nm"] or record["friction_viscous"]) and (
                record["friction_deadband_rad_s"] < 2*velocity_range/4095):
            raise ValueError(f"J{axis}: friction deadband must be >= one velocity encoding step")
    # Teaching explicitly supports all six axes, as the firmware does. Tiny
    # gravity on J5 may quantize to zero; replay has its own native position PD.
    teaching = bool(getattr(args, "record", None) or getattr(args, "replay", None))
    if args.enable and args.mode == "free" and 5 in args.axes and not args.small_arm_free and not teaching:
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
    replay = bool(getattr(args, "replay", None))
    print("Mode=teach replay; native MIT position PD + gravity/friction FF; start from fresh current pose"
          if replay else f"Mode={args.mode}; " + ("capture current pose once; native MIT position PD + gravity/I FF; "
          "bounded host I trim; software P/D and friction assist OFF" if args.mode in POSITION_MODES else "free gravity and drag assist"))
    duration_text = f"{args.duration:g}s" if args.duration else "unlimited (Ctrl+C to stop)"
    print(f"scale={args.scale:g} (global default) duration={'from trajectory' if replay else duration_text} ramp={args.ramp:g}s")
    print("Native position PD: torque_limit_nm caps FF only; total motor torque is not limited by this software cap"
          if replay or args.mode in POSITION_MODES else "MIT kp=0, motor-side kd; damping is estimated, excluded from feedforward; no homing"
          if driver_damping else
          "MIT kp=kd=0 in normal mode; gravity+position+damping+friction share total torque cap; no homing")
    print(f"Tuning file: {args.tuning} (loaded once; restart after edits)")
    if args.small_arm_free:
        print("小臂自由补偿：有效反馈即可启动，无静止等待、超速制动或超速退出。")
    else:
        trigger = f"Overspeed >{policy['max_speed_rad_s']:g}rad/s"
        print(f"{trigger}: p=v=tau_ff=kp=0, "
              f"request Kd={args.brake_kd:g}, bounded by torque caps; no automatic compensation restart")
        print(f"Braking abort speed >= {policy['brake_abort_speed_rad_s']:g}rad/s; "
              "applied Kd accounts for this envelope")
    print("Teaching: selected-axis soft limits and replay tracking checks active" if teaching else
          "Relative travel-from-start guard: OFF for all six axes")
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
              f"hold_ki={record['hold_ki']:g} I_limit={record['hold_i_limit_nm']:g}N.m "
              f"hold_error_limit={record['hold_error_limit_rad']:g}rad "
              f"torque_direction={record['torque_direction']:+d} cap={policy['torque_cap_nm'][i]:.5f}N.m "
              f"friction_coulomb={record['friction_coulomb_nm']:g}N.m "
              f"friction_viscous={record['friction_viscous']:g} "
              f"friction_deadband={record['friction_deadband_rad_s']:g}rad/s "
              f"MIT_step={torque_step(configs[i]):.8f}N.m" +
              ("" if args.small_arm_free else
               f" brake_Kd_applied={brake_gain(configs[i], policy, args.brake_kd):.6f}"))
    if 5 in args.axes:
        print(f"J5 scaled model peak <= {j5_peak_bound(model)*args.axis_scales[5]*policy['joint_tuning'][5]['gravity_gain']:.8f} N.m; "
              "a small requested value is not a precisely representable motor output")
    return signs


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
              velocities=None, target_encoder=None, lock_integral=None):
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
        # LOCK sends native MIT PD. These position/damping estimates are for
        # diagnostics only and must never be added to tau_ff a second time.
        error = target_encoder[axis]-encoder[axis] if position_control else 0.0
        if position_control and abs(error) > record["hold_error_limit_rad"]:
            raise StopTrial(f"J{axis}: {args.mode} tracking error exceeds hold_error_limit_rad")
        position_nm = record["hold_kp"]*error*ramp_factor if position_control else 0.0
        damping_gain = record["hold_kd"] if position_control else record["damping_kd"]
        driver_damping = not position_control and policy.get("free_damping") == "motor"
        kp = record["hold_kp"]*ramp_factor if position_control else 0.0
        kd = damping_gain*ramp_factor if driver_damping or position_control else 0.0
        if position_control and (not 0 < record["hold_kp"] <= MIT_KP_MAX or
                                 not 0 < record["hold_kd"] <= MIT_KD_MAX):
            raise StopTrial("LOCK native MIT gain out of range")
        budget_kd, usable = motor_budget(configs[axis], policy, kd if driver_damping else 0.0,
                                  free_velocity=velocities[axis] if args.small_arm_free else None)
        if driver_damping:
            kd = budget_kd
        damping_nm = -(kd if driver_damping else damping_gain*ramp_factor)*velocities[axis]
        # Velocity-following friction assist can encourage drift. Disable it
        # in lock mode instead of fighting it with another control term.
        friction_nm = 0.0 if position_control else friction_torque(velocities[axis], record)*ramp_factor
        integral_nm, integral_frozen = 0.0, True
        if position_control and lock_integral is not None:
            integral_nm, integral_frozen = lock_integral.step(axis,error,record,gravity_nm,usable,ramp_factor)
        requested = gravity_nm+integral_nm if position_control else gravity_nm+(0.0 if driver_damping else damping_nm)+friction_nm
        # The estimated cap applies at the sampled velocity, not between frames.
        command = max(-usable, min(usable, requested))
        if not all(math.isfinite(v) for v in
                   (torques[axis], axis_scale, effective_gain, gravity_nm, position_nm, damping_nm, friction_nm,
                    requested, command, kp, kd, integral_nm)):
            raise StopTrial("nonfinite calculated torque")
        rows.append(dict(axis=axis, model_nm=torques[axis], candidate_nm=requested, kd=kd,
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
        rows[-1].update(integral_nm=integral_nm, integral_frozen=integral_frozen,
                         hold_ki=record["hold_ki"] if position_control else 0.0)
        if position_control:
            rows[-1].update(mit_pos=target_encoder[axis], mit_kp=kp,
                            native_pd=True, total_est_nm=command+position_nm+damping_nm,
                            hold_kp=kp, hold_kd=kd)
    return q, rows
