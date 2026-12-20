#!/usr/bin/env python3
"""Six-axis URDF gravity, selected-axis limited commissioning output.

Default: read registers/states and print candidate torques, no motor writes.
--enable: requires all six disabled, selected motors already in MIT,
then only selected motors are enabled/commanded. No homing or mode writes.
Small-arm free mode starts on valid feedback without a speed or stillness gate.
"""
from __future__ import annotations
import argparse
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hardware.feedback import apply_gravity_profile, check_calibration_role, check_mapping
from hardware.motor_config import load_config
from hardware.motor_reader import backend_factory, nonnegative, positive, validate_transport
from hardware.motor_manager import verify_motor
from dynamics.urdf_gravity import ArmModel, load_calibration, parse_output_joints, vector
from control.control_loop import Trial
from control.telemetry import open_log, print_rows
from control.joint_mapper import load as load_joint_map
from communication.teleop_master import DEFAULT_MAPPING, parse_joints as parse_follow_joints
from communication.gravity_teleop import GravityTeleop
from control.alignment import DEFAULT_ALIGNMENT, load_alignment
from control.gravity_controller import (Overspeed, POSITION_MODES, MIT_KD_MAX,
                                        DEFAULT_POLICY, DEFAULT_TUNING, load_policy, prepare, calculate)


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    action = p.add_mutually_exclusive_group()
    action.add_argument("--enable", action="store_true", help="enable/send to selected motors only")
    action.add_argument("--status", action="store_true", help="read small-arm enable states once, no control")
    action.add_argument("--disable-only", action="store_true",
                        help="small arm only, requires all and mechanical support; disable without starting motion")
    p.add_argument("--mode", choices=("free", *POSITION_MODES), default="free",
                       help="free: gravity/drag assist; lock: hold current pose")
    p.add_argument("--hold-kp", type=nonnegative, help="override selected joints' position stiffness, N.m/rad")
    p.add_argument("--hold-kd", type=nonnegative, help="override selected joints' position damping, N.m/(rad/s)")
    offline = p.add_mutually_exclusive_group()
    offline.add_argument("--zero", action="store_true", help="offline model-zero calculation")
    offline.add_argument("--q", help="offline six URDF angles in radians; use --q=...")
    p.add_argument("--scale", type=nonnegative, default=0.1,
                   help="gravity multiplier for selected joints, e.g. 0.05 for 5%%")
    p.add_argument("--scale-per-joint", metavar="S0,S1,S2,S3,S4,S5",
                       help="six gravity multipliers in J0..J5 order, overriding --scale")
    for axis in range(6):
        p.add_argument(f"--scale-j{axis}", type=nonnegative, default=None,
                       help=f"gravity scale override for J{axis}; defaults to --scale")
    p.add_argument("--duration", type=nonnegative, default=3.0,
                   help="seconds after arming; default 3, 0 = until Ctrl+C; no maximum")
    p.add_argument("--ramp", type=positive, default=1.0, help="seconds for startup/shutdown ramp")
    p.add_argument("--hz", type=positive, default=50.0)
    p.add_argument("--speed-limit", type=positive, help="overspeed trigger in rad/s (except small-arm free mode)")
    p.add_argument("--brake-kd", type=positive,
                   help="braking Kd, maximum 5 (except small-arm free mode)")
    p.add_argument("--rate", type=positive, default=5.0, help="print lines per second")
    p.add_argument("--show-torque", action="store_true",
                   help="show live driver torque feedback for selected joints and include it in CSV")
    p.add_argument("--invert", default="", help="reverse candidate torque sign for selected joints, e.g. j4,j5")
    p.add_argument("--config", type=Path)
    p.add_argument("--small-arm", action="store_true", help=argparse.SUPPRESS)
    p.add_argument("--calibration", type=Path)
    p.add_argument("--urdf", type=Path)
    p.add_argument("--policy", type=Path)
    p.add_argument("--tuning", type=Path,
                   help="per-joint gains, total torque caps, damping and direction; read once at startup")
    p.add_argument("--transport", choices=("dm-serial", "dm-device"))
    p.add_argument("--serial-port", default="COM13")
    p.add_argument("--serial-baud", type=int, default=921600)
    p.add_argument("--verify-timeout-ms", type=int, default=1000,
                   help="wait for each range register, default 1000ms")
    p.add_argument("--verify-attempts", type=int, default=2,
                   help="read-only range verification attempts on timeout, default 2")
    p.add_argument("--csv", type=Path, help="pose and selected candidate/sent torque log")
    follow = p.add_mutually_exclusive_group()
    follow.add_argument("--teleop", action="store_true", help="send big-arm relative targets while compensating")
    follow.add_argument("--teleop-preview", action="store_true", help="show relative targets without sending 0x0302")
    p.add_argument("--follow-joints", help="big-arm CAN axes, e.g. 3 or 0,1,2,3,4,5; preview defaults to all")
    p.add_argument("--follow-port", help="wireless DAP port; auto-detect by default")
    p.add_argument("--follow-rate", type=positive, default=25.0, help="DAP send rate Hz, 10..30 (default 25)")
    p.add_argument("--follow-mapping", type=Path, default=DEFAULT_MAPPING, help="relative mode uses mapping signs")
    p.add_argument("--gripper-keyboard", action="store_true", help="UART7 position gripper: O=0rad, C=2rad, Space hold")
    p.add_argument("--align-small", action="store_true", help="calibrated low-speed startup alignment, then relative follow")
    p.add_argument("--align-mapping", type=Path, default=DEFAULT_ALIGNMENT, help="startup sign/zero calibration JSON")
    p.add_argument("joints", nargs="*", help="select joints, e.g. j1 j2, or all for all six small-arm joints")
    args = p.parse_args(argv)
    args.small_arm_free = args.mode == "free"
    if args.status or args.disable_only:
        if not args.small_arm_free or args.zero or args.q is not None or args.csv:
            p.error("--status and --disable-only require live --small-arm free mode without --csv")
        if (args.disable_only or args.joints) and [name.lower() for name in args.joints] != ["all"]:
            p.error("use --status or --disable-only all")
    if args.small_arm_free and (args.speed_limit is not None or args.brake_kd is not None):
        p.error("--small-arm free mode has no overspeed braking; omit --speed-limit and --brake-kd")
    if args.brake_kd is None:
        args.brake_kd = MIT_KD_MAX
    if any(name.lower() == "all" for name in args.joints):
        if args.mode != "free" or len(args.joints) != 1:
            p.error("use all by itself in free mode")
        args.joints = [f"j{i}" for i in range(6)]
    apply_gravity_profile(args, p)
    args.policy = args.policy or DEFAULT_POLICY
    args.tuning = args.tuning or DEFAULT_TUNING
    try:
        args.follow_axes = parse_follow_joints(args.follow_joints) if args.follow_joints else tuple(range(6))
        if args.teleop or args.teleop_preview:
            if args.mode != "free" or args.status or args.disable_only or args.zero or args.q is not None:
                raise ValueError("--teleop/--teleop-preview require live free mode")
            if args.teleop and not args.enable:
                raise ValueError("--teleop requires --enable for small-arm gravity compensation")
            if args.teleop and not args.follow_joints:
                raise ValueError("--teleop requires --follow-joints, e.g. --follow-joints 3")
            if not 10 <= args.follow_rate <= 30:
                raise ValueError("--follow-rate must be 10..30 Hz")
        elif args.follow_joints or args.follow_port or args.gripper_keyboard or args.align_small:
            raise ValueError("follow/gripper/alignment options require --teleop or --teleop-preview")
        args.axes = parse_output_joints(args.joints)
        args.axis_scales = [args.scale]*6
        if getattr(args, "scale_per_joint", None) is not None:
            args.axis_scales = vector(args.scale_per_joint.split(","), 6)
            if any(scale < 0 for scale in args.axis_scales):
                raise ValueError("--scale-per-joint requires six nonnegative numbers in J0..J5 order")
        for i in range(6):
            override = getattr(args, f"scale_j{i}")
            if override is not None:
                if i not in args.axes:
                    raise ValueError(f"--scale-j{i} supplied without selecting j{i}")
                args.axis_scales[i] = override
        if args.mode in POSITION_MODES and 5 in args.axes:
            raise ValueError(f"{args.mode} mode supports J0..J4 only; explicitly select joints, e.g. j4")
        if args.mode == "free" and (args.hold_kp is not None or args.hold_kd is not None):
            raise ValueError("--hold-kp/--hold-kd require --mode lock")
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


def check_small_arm_trial(args, calibration, configs, policy, signs):
    """Local free trials use the explicit CLI selection without a second prompt."""
    if calibration.get("hardware_verified") is True:
        return
    if not (args.mode == "free" and sys.stdin and sys.stdin.isatty()):
        raise ValueError("small-arm output requires verified hardware calibration; use preview only")
    print("小臂本次出力参数（仅本次有效）")
    for i in args.axes:
        tuning = policy["joint_tuning"][i]
        print(f"{configs[i].describe()}  scale={args.axis_scales[i]:g}  "
              f"重力倍率={args.axis_scales[i]*tuning['gravity_gain']:.1%}  方向={signs[i]:+d}  "
              f"Kd={tuning['damping_kd']:g}  力矩上限={policy['torque_cap_nm'][i]:g} N·m")
    print(f"六轴编码器零位(rad) {calibration['encoder_zero_rad']}  方向 {calibration['position_sign']}")
    duration = f"{args.duration:g} 秒" if args.duration else "持续运行，Ctrl+C 停止"
    print(f"运行 {duration}，正常退出另需 {args.ramp:g} 秒降力。未选轴不使能。")


def main(argv=None, *, controller_factory=None):
    args = parse_args(argv)
    ctrl, motors, handle, trial, teleop = None, [], None, None, None
    code, normal = 2, False
    try:
        model = ArmModel(args.urdf)
        calibration = load_calibration(args.calibration)
        check_calibration_role(model, calibration)
        small_output = args.enable
        if small_output and not args.joints:
            raise ValueError("explicitly select the small-arm joint(s) for output")
        device, channel, configs = load_config(args.config)
        configs = check_mapping(configs, calibration)
        if args.status or args.disable_only:
            policy, signs = None, None
            print("仅失能，机械臂可能下落。请确保已有机械支撑。" if args.disable_only else "只读检查六轴使能状态。",
                  flush=True)
        else:
            policy = load_policy(args.policy, args.tuning, robot=model.name, small_arm_free=args.small_arm_free)
            signs = prepare(args, model, calibration, configs, policy)
        if small_output:
            check_small_arm_trial(args, calibration, configs, policy, signs)
        if args.zero or args.q is not None:
            q = vector(args.q.split(","), 6) if args.q is not None else [0]*6
            encoder = [z+s*angle for z, s, angle in zip(calibration["encoder_zero_rad"], calibration["position_sign"], q)]
            q, rows = calculate(model, calibration, configs, policy, args, signs, encoder,
                                target_encoder=encoder if args.mode == "lock" else None)
            print_rows(q, rows, False)
            return 0
        if args.teleop or args.teleop_preview:
            teleop = GravityTeleop(load_joint_map(args.follow_mapping, strict=True), args.follow_axes,
                                   send=args.teleop, port=args.follow_port, rate=args.follow_rate,
                                   gripper_keyboard=args.gripper_keyboard,
                                   alignment_mapping=load_alignment(args.align_mapping) if args.align_small else None)
        handle, writer = open_log(args.csv, args.axes, show_torque=args.show_torque)
        factory = controller_factory or backend_factory(args)
        ctrl = factory(device, channel)
        for config in configs:
            motor = ctrl.add_damiao_motor(config.can_id, config.feedback_id, config.sdk_model)
            motors.append(motor)
            verify_motor(motor, config, args)
            print("VERIFIED " + config.describe())
        trial = Trial(args, model, calibration, configs, policy, signs, ctrl, motors, writer, handle, teleop)
        if teleop is not None:
            teleop.start()
        if args.status or args.disable_only:
            trial.check_or_disable()
        else:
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
        # End serial output before the existing small-arm ramp-down/disable.
        if teleop is not None:
            try:
                teleop.close()
            except Exception as exc:
                print(f"teleop close failed: {exc}", file=sys.stderr)
                code = 2
            if teleop.failure is not None:
                code = 2
        if trial is not None and not trial.stop(normal):
            code = 2
            if trial.attempted:
                print("小臂停机异常，请核对失能回执。若未确认，请使用现场急停或切断电机电源。", file=sys.stderr)
        if args.disable_only and code != 0:
            print("未确认六轴失能，请保持支撑并使用现场急停或切断电机电源。", file=sys.stderr)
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
        if trial is not None and trial.preview_stats:
            trial.preview_stats.report()
    return code


if __name__ == "__main__":
    raise SystemExit(main())
