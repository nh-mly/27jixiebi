#!/usr/bin/env python3
"""Run the CtrBoard gravity compensation on the PC: compute and SEND it.

Two control modes, both taken from the firmware:

  free  (fsm_geforce_off / motor_par_send)   kp=0, kd=0.07, tau=gravity
        The arm becomes light but is not held; it can drift.

  lock  (fsm_lock / motor_lock)              kp=5..12 smoothed, kd=0.01, tau=gravity
        The position at lock time is held, so the arm stays where it is put.

Gravity model: the firmware's own gravity_comp.c / gravity_math.c /
gravity_identified.c compiled unchanged (see gravity/).

Axes whose hardware is disconnected can be frozen with --fixed "5=-1.5455":
the model keeps using that angle, and the axis is never queried, enabled or
commanded.

Safety:
  * default is a DRY RUN: nothing is enabled and no frame is sent
  * --enable is required to drive the motors
  * torque is clamped to the firmware's motor_limits table
  * frames whose status >= 8 (protection) are ignored, the last good angle is used
  * on exit the torque and gain are ramped down before the motors are disabled;
    the arm goes limp, so keep holding it

Examples:
    python3 can/hold_arm.py                              # dry run, free mode
    python3 can/hold_arm.py --enable --mode lock         # hold position
    python3 can/hold_arm.py --enable --fixed "5=-1.5455" # J5 unplugged
    python3 can/hold_arm.py --enable --test 2:+0.3 --duration 3   # sign test
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent

VENDOR = ROOT / "vendor"
if VENDOR.is_dir():
    sys.path.insert(0, str(VENDOR))
sys.path.insert(0, str(HERE))

_LIB_NAME = "dm_device.dll" if sys.platform.startswith("win") else "libdm_device.so"
LIB = HERE / "lib" / _LIB_NAME
if sys.platform.startswith("win") and LIB.parent.is_dir():
    # dm_device.dll delay-loads libusb-1.0.dll that sits next to it; that
    # dependency is resolved through PATH, not the DLL's own directory.
    os.add_dll_directory(str(LIB.parent))
    os.environ["PATH"] = str(LIB.parent) + os.pathsep + os.environ.get("PATH", "")
if LIB.exists() and "MOTOR_DM_DEVICE_LIB" not in os.environ:
    os.environ["MOTOR_DM_DEVICE_LIB"] = str(LIB)

from gravity_bridge import GravityModel  # noqa: E402
from slave_map import JointMap, load as load_joint_map  # noqa: E402


def start_viewer(port: int):
    """在本进程内起 armview 网页视图（和控制器共用同一个适配器）。"""
    try:
        import armview
    except ImportError:
        sibling = ROOT.parent / "rm27-arm-mirror" / "packages" / "armview" / "src"
        if not sibling.is_dir():
            print("没有 armview，跳过 3D 视图", file=sys.stderr)
            return None, None
        sys.path.insert(0, str(sibling))
        import armview

    model = armview.ArmModel()
    session = armview.PoseSession(model)
    viewer = armview.PoseViewer(session, port=port).start()
    print(f"3D 视图: {viewer.url}")
    return viewer, session

# ---- firmware constants -------------------------------------------------
# User/2-MWL(Middleware Layer)/src/motor_protect.c
TORQUE_LIMIT = [0.8, 2.9, 2.3, 1.2, 1.2, 0.6]
# User/2-MWL(Middleware Layer)/inc/motor_function.h
LOCK_KP_MIN = 5.0
LOCK_KP_PER_TORQUE = 0.35
LOCK_KP_MAX = 12.0
LOCK_KP_SMOOTHING = 0.30
LOCK_KD = 0.01
# fsm_geforce_off(): free-drag damping
FREE_KD = 0.07

AXIS_NAMES = [f"J{i}" for i in range(6)]


def parse_fixed(text: str) -> dict:
    """Parse "5=-1.5455" / "4=0.03,5=-1.5455" into {axis_index: angle}."""
    fixed = {}
    if not text:
        return fixed
    for chunk in text.split(","):
        chunk = chunk.strip()
        if not chunk:
            continue
        axis_text, value_text = chunk.split("=")
        axis, value = int(axis_text), float(value_text)
        if not 0 <= axis <= 5:
            raise ValueError(f"axis {axis} out of range 0..5")
        fixed[axis] = value
    return fixed


def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description="Compute and send gravity compensation (firmware control laws).",
    )
    p.add_argument("--viewer", action="store_true",
                   help="同时开 3D 网页视图（同进程，共用一个适配器）")
    p.add_argument("--viewer-port", type=int, default=8009, help="3D 视图端口（默认 8009）")
    p.add_argument("--map", default=str(ROOT / "config" / "joints.yaml"),
                   help="主从映射配置（默认 config/joints.yaml）")
    p.add_argument("--mode", choices=("free", "lock"), default="free",
                   help="free: kp=0,kd=0.07 (light but drifts); "
                        "lock: hold the pose captured at start (default free)")
    p.add_argument("--enable", action="store_true",
                   help="actually drive the motors; without this it is a dry run")
    p.add_argument("--scale", type=float, default=1.0,
                   help="gravity torque scale 0..1 (start with 0.5), default 1.0")
    p.add_argument("--kd", type=float, default=FREE_KD,
                   help=f"damping for free mode, firmware uses {FREE_KD}")
    p.add_argument("--hz", type=float, default=100.0, help="control rate (default 100)")
    p.add_argument("--model", default="4310")
    p.add_argument("--device", default="usb2canfd")
    p.add_argument("--channel", default="0")
    p.add_argument("--duration", type=float, default=0.0, help="stop after N seconds")
    p.add_argument("--print-hz", type=float, default=2.0, help="status lines per second")
    p.add_argument("--invert", default="",
                   help="comma separated axis indices (0..5) whose torque sign is flipped")
    p.add_argument("--no-home", dest="home", action="store_false",
                   help="skip the power-on homing phase (firmware motor_pos_init)")
    p.add_argument("--home-speed", type=float, default=0.6,
                   help="homing speed in rad/s (firmware: 0.006 rad/cycle at 100 Hz = 0.6), "
                        "default 0.6")
    p.add_argument("--home-kp", type=float, default=15.0, help="homing P gain (firmware 15)")
    p.add_argument("--home-kd", type=float, default=1.0, help="homing D gain (firmware 1.0)")
    p.add_argument("--lock-kp-min", type=float, default=LOCK_KP_MIN,
                   help=f"minimum holding kp (firmware {LOCK_KP_MIN})")
    p.add_argument("--lock-kp-max", type=float, default=LOCK_KP_MAX,
                   help=f"maximum holding kp (firmware {LOCK_KP_MAX})")
    p.add_argument("--lock-kp-per-torque", type=float, default=LOCK_KP_PER_TORQUE,
                   help=f"kp added per N.m of gravity torque (firmware {LOCK_KP_PER_TORQUE})")
    p.add_argument("--lock-kd", type=float, default=LOCK_KD,
                   help=f"holding damping (firmware {LOCK_KD})")
    p.add_argument("--home-timeout", type=float, default=30.0,
                   help="give up homing after N seconds (default 30)")
    p.add_argument("--fixed", default="",
                   help="axes with no hardware, frozen at an angle: "
                        '"5=-1.5455" or "4=0.03,5=-1.5455"')
    p.add_argument("--gravity-lib", default=None,
                   help="path to a gravity model .so "
                        "(default gravity/build/libgravity.so = gravity/model)")
    p.add_argument("--test", default=None, metavar="AXIS:NM",
                   help="sign test: bypass gravity, apply a constant torque to one axis, "
                        "e.g. --test 2:+0.3")
    return p.parse_args(argv)


def clamp_torque(index: int, value: float) -> float:
    """Same clamp as motor_protect.c motor_tor_protect(): +-max +-0.01."""
    limit = TORQUE_LIMIT[index]
    if value > limit:
        return limit - 0.01
    if value < -limit:
        return -limit + 0.01
    return value


def main(argv=None) -> int:
    args = parse_args(argv)

    if not 0.0 < args.scale <= 1.0:
        print("--scale must be in (0, 1]", file=sys.stderr)
        return 1

    try:
        fixed = parse_fixed(args.fixed)
        invert = {int(v) for v in args.invert.split(",") if v.strip()}
    except ValueError as exc:
        print(f"bad argument: {exc}", file=sys.stderr)
        return 1

    test_axis = test_torque = None
    if args.test:
        try:
            axis_text, value_text = args.test.split(":")
            test_axis, test_torque = int(axis_text), float(value_text)
        except ValueError:
            print("--test expects AXIS:NM, e.g. --test 2:+0.3", file=sys.stderr)
            return 1
        if not 0 <= test_axis <= 5:
            print("--test axis must be 0..5", file=sys.stderr)
            return 1
        if test_axis in fixed:
            print(f"--test axis {test_axis} is frozen by --fixed; pick another", file=sys.stderr)
            return 1

    try:
        from motorbridge import CallError, Controller
    except Exception as exc:
        print(f"cannot import motorbridge: {exc}", file=sys.stderr)
        return 2

    try:
        model = GravityModel(args.gravity_lib) if args.gravity_lib else GravityModel()
    except FileNotFoundError as exc:
        print(exc, file=sys.stderr)
        return 2
    if not model.model_valid():
        print("gravity model reports inconsistent parameters (robot_parameters.h)", file=sys.stderr)
        return 2
    period = 1.0 / args.hz

    print("=" * 78)
    if args.test:
        print(f"TEST MODE - constant torque on axis {args.test}, gravity model bypassed")
    elif args.mode == "lock":
        print("gravity compensation - LOCK mode (fsm_lock / motor_lock)")
        print(f"  kp = {LOCK_KP_MIN}..{LOCK_KP_MAX}, +{LOCK_KP_PER_TORQUE}/N.m, "
              f"smoothing {LOCK_KP_SMOOTHING}, kd {LOCK_KD}")
    else:
        print("gravity compensation - FREE DRAG mode (fsm_geforce_off)")
        print(f"  kp=0, kd={args.kd}")
    print(f"  scale={args.scale:.2f}  rate={args.hz:.0f} Hz  "
          f"mode={'ENABLED - MOTORS WILL BE DRIVEN' if args.enable else 'DRY RUN'}")
    if args.home and test_axis is None:
        print(f"  power-on homing: -> encoder 0 at {args.home_speed:.2f} rad/s, kp={args.home_kp}")
    if fixed:
        print("  frozen axes (no query, no enable, no command): " + ", ".join(
            f"J{axis}(0x{axis + 1:02X})={value:+.4f}" for axis, value in sorted(fixed.items())))
    print("=" * 78)
    if not args.enable:
        print("dry run: nothing is enabled, no frame is sent. add --enable to drive.")

    try:
        ctrl = Controller.from_dm_device(args.device, args.channel)
    except Exception as exc:
        print(f"cannot open adapter: {exc}", file=sys.stderr)
        return 2

    motors = {}
    for axis in range(6):
        if axis in fixed:
            continue
        motors[axis] = ctrl.add_damiao_motor(axis + 1, 0x11 + axis, args.model)

    if not motors:
        print("every axis is frozen, nothing to do", file=sys.stderr)
        ctrl.close()
        return 1

    # ---- collect one full pose before doing anything --------------------
    print("collecting initial pose ...")
    for motor in motors.values():
        motor.request_feedback()
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        ctrl.poll_feedback_once()
        time.sleep(0.01)

    enc = [0.0] * 6
    missing = []
    for axis, motor in motors.items():
        state = motor.get_state()
        if state is None:
            missing.append(AXIS_NAMES[axis])
        else:
            enc[axis] = state.pos
    for axis, value in fixed.items():
        enc[axis] = value

    if missing:
        print(f"no feedback from {missing}; refusing to run", file=sys.stderr)
        print("if that axis has no hardware, freeze it: --fixed \"{i}=<angle>\"",
              file=sys.stderr)
        ctrl.close()
        return 3

    print("pose: " + " ".join(
        f"{AXIS_NAMES[i]}={enc[i]:+.4f}{'*' if i in fixed else ''}" for i in range(6)))
    print("      (* = frozen by --fixed)")

    # ---- enable ---------------------------------------------------------
    if args.enable:
        print("enabling motors ...")
        for motor in motors.values():
            try:
                motor.enable()
            except CallError as exc:
                print(f"enable failed: {exc}", file=sys.stderr)
                ctrl.close()
                return 4
        time.sleep(0.1)

    lock_target = None      # set after homing, or from the current pose
    kp_state = [args.lock_kp_min] * 6

    t0 = time.monotonic()
    deadline = t0 + args.duration if args.duration > 0 else None
    last_print = 0.0
    cycles = 0
    fault_frames = 0
    stale_warned = False
    last_good = list(enc)
    tau = [0.0] * 6
    states = {}

    def send_frame(axis, torque, kp, kd, pos=None):
        if not args.enable:
            return
        motor = motors.get(axis)
        if motor is None:
            return
        if pos is None:
            pos = lock_target[axis] if lock_target is not None else 0.0
        motor.send_mit(pos, 0.0, kp, kd, torque)

    # ---- homing: firmware motor_pos_init() ------------------------------
    # Power-on routine: every axis is ramped to encoder 0 at constant speed
    # with a stiff P gain, gravity feedforward still applied.
    if args.home and test_axis is None:
        target = [0.0] * 6
        step = args.home_speed * period
        p_des = list(enc)
        span = max((abs(enc[a] - target[a]) for a in motors), default=0.0)
        print(f"homing: -> encoder 0 at {args.home_speed:.2f} rad/s, "
              f"kp={args.home_kp}, kd={args.home_kd}, travel {span:.2f} rad, "
              f"~{span / max(args.home_speed, 1e-6):.1f}s")
        if not args.enable:
            print(f"  dry run: would home before entering {args.mode} mode")
        elif span > 0.01:
            home_t0 = time.monotonic()
            while True:
                ctrl.poll_feedback_once()
                frame_states = {}
                for axis, motor in motors.items():
                    state = motor.get_state()
                    if state is not None:
                        frame_states[axis] = state
                if len(frame_states) != len(motors):
                    time.sleep(period)
                    continue

                for axis, state in frame_states.items():
                    if state.status_code >= 8:
                        fault_frames += 1
                        enc[axis] = last_good[axis]
                    else:
                        last_good[axis] = state.pos
                        enc[axis] = state.pos

                tau_model = model(enc)
                moving = False
                for axis in motors:
                    error = target[axis] - p_des[axis]
                    if abs(error) <= step:
                        p_des[axis] = target[axis]
                    else:
                        p_des[axis] += step if error > 0 else -step
                        moving = True
                    send_frame(axis, clamp_torque(axis, tau_model[axis] * args.scale),
                               args.home_kp, args.home_kd, pos=p_des[axis])

                now = time.monotonic()
                if now - last_print >= 0.5:
                    last_print = now
                    print("  homing " + "  ".join(
                        f"{AXIS_NAMES[a]}={frame_states[a].pos:+.3f}->{p_des[a]:+.3f}"
                        for a in motors), flush=True)

                if not moving:
                    worst = max(abs(frame_states[a].pos - target[a]) for a in motors)
                    if worst < 0.05:
                        break
                if time.monotonic() - home_t0 > args.home_timeout:
                    print("homing timeout, continuing with the current pose", file=sys.stderr)
                    break
                delay = period - (time.monotonic() - now)
                if delay > 0:
                    time.sleep(delay)
            print("homing done")

    # lock mode holds the pose we are in when the main loop starts
    if args.mode == "lock" and test_axis is None:
        lock_target = list(enc)

    viewer = viewer_session = None
    mapping = JointMap.identity()
    if args.viewer:
        mapping = load_joint_map(args.map)
        print(f"映射: {mapping.describe()}")
        viewer, viewer_session = start_viewer(args.viewer_port)

    try:
        while deadline is None or time.monotonic() < deadline:
            loop_start = time.monotonic()
            ctrl.poll_feedback_once()

            states = {}
            degraded = False
            for axis, motor in motors.items():
                state = motor.get_state()
                if state is None:
                    degraded = True
                    break
                states[axis] = state
            if degraded:
                time.sleep(period)
                continue

            # A motor in protection reports garbage (pos like +7.7 rad, tor = full
            # scale). Feeding that into the model yields a wrong command, so keep
            # the last good angle for that axis.
            snapshots = [motor.get_state_snapshot() for motor in motors.values()]
            oldest = max((sn.feedback_age_s for sn in snapshots if sn), default=0.0)
            for axis, state in states.items():
                if state.status_code >= 8 or oldest > 0.2:
                    fault_frames += 1
                    enc[axis] = last_good[axis]
                else:
                    last_good[axis] = state.pos
                    enc[axis] = state.pos

            if oldest > 0.2:
                if not stale_warned:
                    print(f"warning: feedback is {oldest * 1000:.0f} ms old, "
                          f"holding last pose", file=sys.stderr)
                    stale_warned = True
            else:
                stale_warned = False

            if not args.enable:
                for motor in motors.values():
                    motor.request_feedback()

            if test_axis is not None:
                tau = [0.0] * 6
                tau[test_axis] = test_torque
                for axis in motors:
                    send_frame(axis, tau[axis], 0.0, args.kd)
            else:
                tau_model = model(enc)
                for i in range(6):
                    value = tau_model[i] * args.scale
                    if i in invert:
                        value = -value
                    tau[i] = clamp_torque(i, value)
                if args.mode == "lock":
                    for axis in motors:
                        target_kp = (args.lock_kp_min
                                     + args.lock_kp_per_torque * abs(tau_model[axis]))
                        if target_kp > args.lock_kp_max:
                            target_kp = args.lock_kp_max
                        kp_state[axis] += LOCK_KP_SMOOTHING * (target_kp - kp_state[axis])
                        send_frame(axis, tau[axis], kp_state[axis], args.lock_kd)
                else:
                    for axis in motors:
                        send_frame(axis, tau[axis], 0.0, args.kd)

            if viewer_session is not None:
                q_raw = model.model_q(enc)
                viewer_session.feed(mapping.apply(q_raw), tau=tau,
                                    raw=q_raw, source="can")

            cycles += 1
            now = time.monotonic()
            if now - last_print >= 1.0 / args.print_hz:
                last_print = now
                for axis in range(6):
                    state = states.get(axis)
                    kp_text = (f" kp={kp_state[axis]:5.2f}"
                               if args.mode == "lock" and test_axis is None else "")
                    if state is None:
                        print(f"[{now - t0:6.2f}s] {AXIS_NAMES[axis]} "
                              f"tau={tau[axis]:+.3f} | FROZEN at {enc[axis]:+.4f}",
                              flush=True)
                        continue
                    fault = " FAULT" if state.status_code >= 8 else ""
                    print(f"[{now - t0:6.2f}s] {AXIS_NAMES[axis]} "
                          f"tau={tau[axis]:+.3f}{kp_text} | pos={state.pos:+.4f} "
                          f"vel={state.vel:+.3f} tor={state.torq:+.3f} "
                          f"st={state.status_code}{fault}", flush=True)

            sleep = period - (time.monotonic() - loop_start)
            if sleep > 0:
                time.sleep(sleep)
    except KeyboardInterrupt:
        print("\nstopping ...")
    finally:
        if viewer is not None:
            viewer.stop()
        # ramp down instead of dropping the torque in one step
        try:
            steps = 15
            for step in range(steps):
                factor = 1.0 - (step + 1) / steps
                for axis in motors:
                    kp = kp_state[axis] * factor if args.mode == "lock" else 0.0
                    send_frame(axis, tau[axis] * factor, kp,
                               args.kd if args.mode == "free" else LOCK_KD)
                time.sleep(0.02)
        except Exception:
            pass
        for motor in motors.values():
            try:
                motor.disable()
            except Exception:
                pass
        try:
            ctrl.close()
        except Exception:
            pass

    print(f"\n--- summary ---\ncycles={cycles}  duration={time.monotonic() - t0:.1f}s  "
          f"protection-frames-seen={fault_frames}")
    if args.enable:
        print("motors disabled; the arm is now free - keep holding it if it can fall.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
