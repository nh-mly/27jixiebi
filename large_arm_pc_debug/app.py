"""电脑通过USB-CAN直接调试大臂重力补偿；默认只读，--enable才使能所选轴。"""
import argparse
import json
from pathlib import Path
import sys

from control.control_loop import Trial
from control.gravity_controller import Overspeed, load_policy, prepare, calculate
from control.telemetry import open_log, print_rows
from dynamics.urdf_gravity import ArmModel, load_calibration, parse_output_joints, validate_model, vector
from hardware.feedback import check_calibration_role, check_mapping
from hardware.motor_config import load_config
from hardware.motor_manager import verify_motor
from hardware.motor_reader import backend_factory, nonnegative, positive, validate_transport

ROOT = Path(__file__).resolve().parent


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--enable", action="store_true", help="使能并控制明确选中的关节")
    mode.add_argument("--status", action="store_true", help="只读检查J0～J5使能状态")
    mode.add_argument("--disable-only", action="store_true", help="明确请求六轴失能，不启动补偿")
    p.add_argument("--mode", choices=("free", "lock"), default="free")
    p.add_argument("--payload", choices=("empty", "2kg"), default="empty")
    offline = p.add_mutually_exclusive_group()
    offline.add_argument("--zero", action="store_true", help="离线计算模型零姿态，不打开设备")
    offline.add_argument("--q", help="离线六轴URDF角度rad，例如 --q=0,-.2,.3,0,0,0")
    offline.add_argument("--validate", action="store_true", help="离线校验重力与势能梯度")
    p.add_argument("--scale", type=nonnegative, default=1.0, help="在配置倍率上再乘的系数，默认1")
    for i in range(6):
        p.add_argument(f"--scale-j{i}", type=nonnegative, help=f"仅覆盖J{i}的命令行倍率")
    p.add_argument("--duration", type=nonnegative, default=3.0, help="默认3秒，0持续到Ctrl+C")
    p.add_argument("--ramp", type=positive, default=1.0, help="启停升降力时间s")
    p.add_argument("--hz", type=positive, default=50.0)
    p.add_argument("--rate", type=positive, default=5.0, help="打印频率，不是控制频率")
    p.add_argument("--speed-limit", type=positive)
    p.add_argument("--brake-kd", type=positive, default=5.0)
    p.add_argument("--hold-kp", type=nonnegative)
    p.add_argument("--hold-kd", type=nonnegative)
    p.add_argument("--damping", type=nonnegative, help="本次所选轴的软件阻尼")
    p.add_argument("--torque-limit", type=positive, help="本次所选轴的软件力矩上限N.m")
    p.add_argument("--direction", type=int, choices=(-1, 1))
    p.add_argument("--friction-c", type=nonnegative)
    p.add_argument("--friction-v", type=nonnegative)
    p.add_argument("--deadband", type=positive)
    p.add_argument("--config", type=Path, default=ROOT / "config/motors.json")
    p.add_argument("--calibration", type=Path, default=ROOT / "config/calibration.json")
    p.add_argument("--tuning", type=Path, help="覆盖当前payload默认调参JSON")
    p.add_argument("--policy", type=Path, default=ROOT / "config/gravity_trial.json")
    p.add_argument("--transport", choices=("dm-device", "dm-serial"), default="dm-device")
    p.add_argument("--serial-port", help="仅dm-serial后端使用，不是UART7 DAP端口")
    p.add_argument("--serial-baud", type=int, default=921600)
    p.add_argument("--verify-timeout-ms", type=int, default=1000)
    p.add_argument("--verify-attempts", type=int, default=2)
    p.add_argument("--show-torque", action="store_true")
    p.add_argument("--csv", type=Path)
    p.add_argument("joints", nargs="*", help="明确选择j0..j5，如j1或j0 j1；all选六轴，J6夹爪不参与")
    a = p.parse_args(argv)
    if a.enable and not a.joints:
        p.error("--enable必须明确选关节，例如j1")
    if a.disable_only and [x.lower() for x in a.joints] != ["all"]:
        p.error("六轴失能请显式使用 --disable-only all")
    if any(x.lower() == "all" for x in a.joints):
        if len(a.joints) != 1:
            p.error("all不能与其他关节混用")
        a.joints = [f"j{i}" for i in range(6)]
    if not a.joints:
        a.joints = [f"j{i}" for i in range(6)]
    try:
        a.axes = parse_output_joints(a.joints)
        a.axis_scales = [a.scale] * 6
        for i in range(6):
            value = getattr(a, f"scale_j{i}")
            if value is not None:
                if i not in a.axes:
                    raise ValueError(f"--scale-j{i}需要选中j{i}")
                a.axis_scales[i] = value
        if not 10 <= a.hz <= 100 or a.rate > a.hz:
            raise ValueError("--hz需为10～100且--rate不能超过--hz")
        if not .1 <= a.ramp <= 3 or (a.duration and a.ramp > a.duration):
            raise ValueError("--ramp需为0.1～3秒，不能超过非零duration")
        if a.brake_kd > 5 or a.verify_timeout_ms <= 0 or not 1 <= a.verify_attempts <= 3:
            raise ValueError("brake-kd不能超过5，寄存器超时需大于0，重试次数1～3")
        is_offline = a.zero or a.q is not None or a.validate
        if is_offline and (a.enable or a.status or a.disable_only or a.csv):
            raise ValueError("离线计算不能与使能/状态/失能/CSV混用")
        if a.mode != "lock" and (a.hold_kp is not None or a.hold_kd is not None):
            raise ValueError("hold-kp/hold-kd仅用于--mode lock")
        if (a.status or a.disable_only) and a.mode != "free":
            raise ValueError("状态/失能检查不使用lock模式")
        if a.enable and a.mode == "free" and not any(a.axis_scales[i] > 0 for i in a.axes):
            raise ValueError("启用自由补偿至少一个所选轴倍率大于0")
        validate_transport(a)
    except ValueError as exc:
        p.error(str(exc))
    a.urdf = ROOT / "model" / ("arm_v7_empty.urdf" if a.payload == "empty" else "arm_v7_payload_2kg.urdf")
    a.tuning = a.tuning or ROOT / "config" / f"gravity_tuning_{a.payload}.json"
    a.stale_after, a.max_skew = .2, .1
    a.small_arm_free = False  # Reused trial engine: keep large-arm speed/braking checks active.
    a.inverted = ()
    return a


def setup(a):
    model = ArmModel(a.urdf)
    calibration = load_calibration(a.calibration)
    check_calibration_role(model, calibration)
    device, channel, all_configs = load_config(a.config)
    configs = check_mapping(all_configs, calibration)
    if a.status or a.disable_only:
        return model, calibration, device, channel, configs, None, None
    policy = load_policy(a.policy, a.tuning, robot=model.name, small_arm_free=False)
    overrides = dict(damping="damping_kd", torque_limit="torque_limit_nm", direction="torque_direction",
                     friction_c="friction_coulomb_nm", friction_v="friction_viscous", deadband="friction_deadband_rad_s")
    for axis in a.axes:
        for option, key in overrides.items():
            value = getattr(a, option)
            if value is not None:
                policy["joint_tuning"][axis][key] = value
    policy["torque_cap_nm"] = [r["torque_limit_nm"] for r in policy["joint_tuning"]]
    signs = prepare(a, model, calibration, configs, policy)
    return model, calibration, device, channel, configs, policy, signs


def main(argv=None, *, controller_factory=None):
    a = parse_args(argv)
    ctrl, motors, trial, handle = None, [], None, None
    normal, result = False, 2
    try:
        model, calibration, device, channel, configs, policy, signs = setup(a)
        print(f"大臂PC直连USB-CAN | payload={a.payload} | tuning={a.tuning}", flush=True)
        if a.validate:
            report = validate_model(model)
            print(json.dumps(report, ensure_ascii=False, indent=2))
            return 0
        if a.zero or a.q is not None:
            q = [0.0]*6 if a.zero else vector(a.q.split(","), 6)
            encoder = [z+s*x for z, s, x in zip(calibration["encoder_zero_rad"], calibration["position_sign"], q)]
            q, rows = calculate(model, calibration, configs, policy, a, signs, encoder,
                                target_encoder=encoder if a.mode == "lock" else None)
            print_rows(q, rows, False)
            return 0
        handle, writer = open_log(a.csv, a.axes, show_torque=a.show_torque)
        factory = controller_factory or backend_factory(a)
        ctrl = factory(device, channel)
        for config in configs:
            motor = ctrl.add_damiao_motor(config.can_id, config.feedback_id, config.sdk_model)
            motors.append(motor)
            verify_motor(motor, config, a)
            print("VERIFIED " + config.describe(), flush=True)
        trial = Trial(a, model, calibration, configs, policy, signs, ctrl, motors, writer, handle)
        if a.status or a.disable_only:
            trial.check_or_disable()
        else:
            trial.run()
        result, normal = 0, True
    except Overspeed as exc:
        print(f"STOP: {exc}；进入已有D刹车流程", file=sys.stderr)
        try:
            trial.brake()
        except BaseException as brake_error:
            print(f"刹车结束：{brake_error}；尝试失能", file=sys.stderr)
    except KeyboardInterrupt:
        result, normal = 130, True
        print("停止本次调试", file=sys.stderr)
    except (OSError, RuntimeError, ValueError, ImportError, KeyError, TypeError) as exc:
        print(f"STOP: {exc}", file=sys.stderr)
    finally:
        if trial is not None and not trial.stop(normal):
            result = 2
        if ctrl is not None:
            try:
                ctrl.close_bus()
            except BaseException as exc:
                print(f"CAN关闭失败：{exc}", file=sys.stderr)
                result = 2
            else:
                try:
                    for motor in motors:
                        motor.close()
                    ctrl.close()
                except BaseException as exc:
                    print(f"资源清理失败：{exc}", file=sys.stderr)
                    result = 2
        if handle:
            handle.close()
    return result


if __name__ == "__main__":
    raise SystemExit(main())
