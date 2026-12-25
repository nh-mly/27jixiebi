#!/usr/bin/env python3
"""J0..J6 readout: only --query/--scan permits parameter/state read requests.

No enable, disable, mode/parameter writes, zeroing or motion commands.
Passive decoding uses unverified configured model scales.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import struct
import sys
import time
from dataclasses import replace
from pathlib import Path

from hardware.motor_config import DEFAULT_CONFIG, MODEL_LIMITS, load_config

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
RAD2DEG = 180.0 / math.pi


def parse_fixed(text):
    fixed = {}
    for chunk in str(text or "").split(","):
        if not chunk.strip():
            continue
        axis_text, value_text = chunk.split("=")
        axis, value = int(axis_text), float(value_text)
        if not 0 <= axis <= 6 or not math.isfinite(value):
            raise ValueError("--fixed requires axes 0..6 and finite angles")
        fixed[axis] = value
    return fixed


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be finite and > 0")
    return number


def nonnegative(value):
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise argparse.ArgumentTypeError("must be finite and >= 0")
    return number


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="Read J0..J6 Damiao motors; no motion commands.")
    p.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    p.add_argument("--print-config", action="store_true", help="offline: display selected configuration")
    p.add_argument("--list", action="store_true", help="open/close adapter only; no motor queries")
    selection = p.add_mutually_exclusive_group()
    selection.add_argument("--motor", type=int, help="joint index 0..6 (default 0)")
    selection.add_argument("--id", type=lambda v: int(v, 0), help="configured command CAN ID")
    selection.add_argument("--all", action="store_true", help="read all configured joints")
    p.add_argument("--model", type=str.upper, choices=MODEL_LIMITS,
                   help="override model for a single motor only")
    p.add_argument("--device", choices=("usb2canfd", "usb2canfd-dual"))
    p.add_argument("--channel", choices=("0", "1"))
    add_transport_args(p)
    p.add_argument("--query", action="store_true", help="send parameter/state read requests")
    p.add_argument("--scan", action="store_true", help="query configured IDs; default duration 3s")
    p.add_argument("--scan-max", type=lambda v: int(v, 0), help="scan configured IDs up to this ID")
    p.add_argument("--query-hz", type=positive, default=10.0)
    p.add_argument("--rate", type=positive, default=5.0, help="display lines/s per motor")
    p.add_argument("--duration", type=nonnegative, default=0.0, help="seconds; 0 = until Ctrl+C")
    p.add_argument("--stale-after", type=positive, default=1.0, help="feedback timeout seconds")
    p.add_argument("--verify-timeout-ms", type=int, default=500)
    p.add_argument("--csv", type=Path, help="append every fresh sample")
    p.add_argument("--fixed", default="", help='skip axes, e.g. "5=-1.5455,6=0"')
    p.add_argument("--gravity", action="store_true", help="unavailable for the new motor profile")
    return p.parse_args(argv)


def select_motors(args, motors):
    fixed = parse_fixed(args.fixed)
    if args.scan:
        selected = [m for m in motors if args.scan_max is None or m.can_id <= args.scan_max]
    elif args.id is not None:
        selected = [m for m in motors if m.can_id == args.id]
    elif args.all:
        selected = list(motors)
    else:
        selected = [m for m in motors if m.axis == (args.motor if args.motor is not None else 0)]
    selected = [m for m in selected if m.axis not in fixed]
    if not selected:
        raise ValueError("no configured motors selected (check ID, joint or --fixed)")
    if args.model:
        if args.all or args.scan or len(selected) != 1:
            raise ValueError("--model requires a single motor; edit --config for mixed models")
        selected = [replace(selected[0], model=args.model, mit_profile=None)]
    return selected


def add_transport_args(parser):
    parser.add_argument("--transport", choices=("dm-device", "dm-serial"), default="dm-device")
    parser.add_argument("--serial-port", help="serial adapter port, e.g. COM13 (dm-serial only)")
    parser.add_argument("--serial-baud", type=int, default=921600,
                        help="serial baud; must match adapter, default 921600; not CAN bitrate")


def validate_transport(args):
    if args.serial_baud <= 0:
        raise ValueError("--serial-baud must be > 0")
    if args.transport == "dm-serial" and not (args.serial_port or "").strip():
        raise ValueError("--transport dm-serial requires --serial-port, e.g. COM13")
    if args.transport == "dm-device" and args.serial_port:
        raise ValueError("--serial-port requires --transport dm-serial")


def backend_factory(args):
    backend = import_backend(args.transport)
    if args.transport == "dm-serial":
        return lambda device, channel: backend.from_dm_serial(args.serial_port, args.serial_baud)
    return backend.from_dm_device


def import_backend(transport="dm-device"):
    """Delay native loading until offline validation has passed."""
    require_supported_python()
    sys.path.insert(0, str(ROOT / "vendor"))
    if transport == "dm-serial":
        # COM adapters do not use DM_Device/libusb. Opening the serial backend
        # neither probes USB SDK devices nor configures CAN bit timing.
        from motorbridge import Controller
        return Controller
    libdir = HERE / "lib"
    lib = libdir / ("dm_device.dll" if sys.platform.startswith("win") else "libdm_device.so")
    if sys.platform.startswith("win"):
        from hardware.sdk_runtime import prepare_windows_sdk
        source = Path(os.environ.get("MOTOR_DM_DEVICE_LIB") or lib)
        lib = prepare_windows_sdk(source)
        if lib != source.resolve():
            print(f"SDK runtime (ASCII path): {lib}")
        # Native backend uses LoadLibraryA for this SDK. Passing a UTF-8 path
        # with Chinese characters fails even though ctypes.WinDLL can load it.
        os.environ["MOTOR_DM_DEVICE_LIB"] = str(lib)
        global _dll_directories
        _dll_directories = [os.add_dll_directory(str(directory)) for directory in
                            dict.fromkeys((lib.parent, libdir)) if directory.is_dir()]
        os.environ["PATH"] = str(lib.parent) + os.pathsep + str(libdir) + os.pathsep + os.environ.get("PATH", "")
    elif lib.exists():
        os.environ.setdefault("MOTOR_DM_DEVICE_LIB", str(lib))
    from motorbridge import Controller
    return Controller


def require_supported_python():
    """The vendored motorbridge package requires >=3.10 and a 64-bit runtime."""
    if sys.version_info < (3, 10) or struct.calcsize("P") != 8:
        raise RuntimeError(
            "motorbridge requires Python >=3.10 (64-bit); "
            f"current={sys.version.split()[0]} ({struct.calcsize('P') * 8}-bit), "
            f"executable={sys.executable}. "
            "Use a compatible python.exe or run can/read_angle.ps1 to select one."
        )


def verify_limits(motor, config, timeout_ms, *, attempts=1):
    """Retry timeouts only. A completed but mismatched range check is final."""
    for attempt in range(1, attempts + 1):
        try:
            actual = tuple(motor.get_register_f32(rid, timeout_ms) for rid in (21, 22, 23))
            break
        except RuntimeError as exc:
            msg = str(exc).lower()
            if attempt == attempts or "register" not in msg or not ("timeout" in msg or "not received" in msg):
                raise
            print(f"READ RETRY {config.joint}: {exc}", file=sys.stderr)
    else:
        raise ValueError("expected at least one range check attempt")
    expected = config.mapping_limits
    if any(not math.isfinite(v) or not math.isclose(v, e, rel_tol=1e-4, abs_tol=0.001)
           for v, e in zip(actual, expected)):
        raise ValueError(f"PMAX/VMAX/TMAX mismatch: actual={actual} expected={expected}")
    return actual


CSV_HEADER = ["time_s", "joint", "model", "can_id", "feedback_id", "scale_source",
              "pos_rad", "vel_rad_s", "tor_nm", "t_mos_c", "t_rotor_c",
              "status", "fault", "age_s", "valid"]


def open_csv(path):
    if path.exists() and path.stat().st_size:
        with path.open(newline="", encoding="utf-8") as existing:
            if next(csv.reader(existing), None) != CSV_HEADER:
                raise ValueError("CSV header differs; choose a new CSV file")
    handle = path.open("a", newline="", encoding="utf-8")
    writer = csv.writer(handle)
    if handle.tell() == 0:
        writer.writerow(CSV_HEADER)
    return handle, writer


def collect(ctrl, configs, args, writer=None):
    active, blocked = [], []
    query = args.query or args.scan
    for config in configs:
        motor = ctrl.add_damiao_motor(config.can_id, config.feedback_id, config.sdk_model)
        args._handles.append(motor)
        if query:
            try:
                limits = verify_limits(motor, config, args.verify_timeout_ms)
                print(f"VERIFIED {config.describe()} PMAX/VMAX/TMAX={limits}")
            except (RuntimeError, ValueError) as exc:
                print(f"BLOCKED {config.describe()}: {exc}", file=sys.stderr)
                blocked.append(config.joint)
                continue
        active.append((config, motor))
    if not active:
        print("no motors passed parameter verification", file=sys.stderr)
        print("A register timeout does not establish whether state feedback is available. "
              "If IDs are unknown, run read-only discovery:", file=sys.stderr)
        transport_args = (f" --transport dm-serial --serial-port '{args.serial_port}' "
                          f"--serial-baud {args.serial_baud}" if args.transport == "dm-serial" else "")
        print(f'  & \'{sys.executable}\' \'{ROOT / "can/discover_motors.py"}\'{transport_args}', file=sys.stderr)
        return 3
    scale_source = "verified-registers" if query else "config-unverified"
    print(f"mode={'read-queries' if query else 'passive-no-TX'} scales={scale_source}")
    start = time.monotonic()
    duration = args.duration or (3.0 if args.scan else 0.0)
    counts = {c.joint: 0 for c, _ in active}
    valid_counts = dict(counts)
    wrong_ids = dict(counts)
    latest_valid = {j: False for j in counts}
    stale = dict(latest_valid)
    last_seq, last_print, last_query = {}, {}, {}
    interrupted = False
    try:
        while not duration or time.monotonic() - start < duration:
            now = time.monotonic()
            if query:
                for config, motor in active:
                    if now - last_query.get(config.joint, -math.inf) >= 1.0 / args.query_hz:
                        motor.request_feedback()
                        last_query[config.joint] = now
            ctrl.poll_feedback_once()
            now = time.monotonic()
            for config, motor in active:
                joint = config.joint
                snapshot = motor.get_state_snapshot()
                timed_out = (snapshot is None and now - start > args.stale_after) or (
                    snapshot is not None and snapshot.feedback_age_s > args.stale_after)
                if timed_out and not stale[joint]:
                    print(f"TIMEOUT {config.describe()}: no fresh feedback", file=sys.stderr)
                elif stale[joint] and not timed_out:
                    print(f"RECOVERED {config.describe()}")
                stale[joint] = timed_out
                if snapshot is None or last_seq.get(joint) == snapshot.feedback_sequence:
                    continue
                last_seq[joint] = snapshot.feedback_sequence
                counts[joint] += 1
                state = snapshot.state
                actual_fid = getattr(state, "arbitration_id", None)
                if actual_fid != config.feedback_id:
                    wrong_ids[joint] += 1
                    latest_valid[joint] = False
                    actual = "missing" if actual_fid is None else hex(actual_fid)
                    if wrong_ids[joint] == 1 or wrong_ids[joint] % 100 == 0:
                        print(f"[{now-start:7.3f}s] {config.describe()} actual_feedback={actual} "
                              f"INVALID wrong_id={wrong_ids[joint]}")
                    continue
                valid = (state.status_code in (0, 1) and state.fault_code == 0 and not timed_out
                         and math.isfinite(snapshot.feedback_age_s) and snapshot.feedback_age_s >= 0
                         and all(math.isfinite(v) for v in
                                 (state.pos, state.vel, state.torq, state.t_mos, state.t_rotor)))
                latest_valid[joint] = valid
                valid_counts[joint] += int(valid)
                if writer:
                    writer.writerow([f"{now-start:.6f}", joint, config.model,
                                     f"0x{config.can_id:02X}", f"0x{config.feedback_id:02X}", scale_source,
                                     state.pos if valid else "", state.vel if valid else "",
                                     state.torq if valid else "", state.t_mos, state.t_rotor,
                                     state.status_code, state.fault_code, snapshot.feedback_age_s, int(valid)])
                if now - last_print.get(joint, -math.inf) < 1.0 / args.rate:
                    continue
                last_print[joint] = now
                values = (f"pos={state.pos:+.5f}rad ({state.pos*RAD2DEG:+.2f}deg) "
                          f"vel={state.vel:+.3f}rad/s tor={state.torq:+.3f}N.m") if valid else "INVALID"
                actual_text = f" actual_feedback=0x{actual_fid:02X}" if actual_fid is not None else ""
                print(f"[{now-start:7.3f}s] {config.describe()}{actual_text} {values} "
                      f"T={state.t_mos:.0f}/{state.t_rotor:.0f}C status={state.status_code} "
                      f"fault={state.fault_code} age={snapshot.feedback_age_s*1000:.0f}ms", flush=True)
            time.sleep(0.005)
    except KeyboardInterrupt:
        interrupted = True
    print("\n--- readout summary ---")
    for config, _ in active:
        joint = config.joint
        print(f"{config.describe()} updates={counts[joint]} valid={valid_counts[joint]} wrong_id={wrong_ids[joint]} "
              f"{'TIMEOUT' if stale[joint] else 'ID MISMATCH' if wrong_ids[joint] else 'OK' if latest_valid[joint] else 'NO VALID DATA'}")
    if blocked:
        print("blocked: " + ", ".join(blocked))
    failed = blocked or any(wrong_ids.values()) or any(not latest_valid[j] or stale[j] for j in counts)
    return 130 if interrupted else 3 if failed else 0


def main(argv=None, *, controller_factory=None):
    args = parse_args(argv)
    try:
        device, channel, motors = load_config(args.config)
        validate_transport(args)
        device, channel = args.device or device, args.channel or channel
        if device == "usb2canfd" and channel != "0":
            raise ValueError("single-channel adapter requires channel 0")
        if args.gravity:
            raise ValueError("use can/check_gravity.py --live to compute gravity")
        if args.verify_timeout_ms <= 0:
            raise ValueError("--verify-timeout-ms must be > 0")
        if args.scan and (args.id is not None or args.motor is not None):
            raise ValueError("--scan cannot be combined with --id/--motor")
        if args.scan_max is not None and (not args.scan or not 0 <= args.scan_max <= 0x7F):
            raise ValueError("--scan-max requires --scan and an ID in 0..0x7F")
        configs = motors if args.list else select_motors(args, motors)
        print(f"config={args.config} adapter={device} channel={channel}")
        print(f"transport={args.transport}" + (
            f" serial_port={args.serial_port} serial_baud={args.serial_baud}" if args.transport == "dm-serial" else ""))
        for config in configs:
            print(config.describe())
        if args.print_config:
            return 0
    except (OSError, ValueError) as exc:
        print(f"configuration error: {exc}", file=sys.stderr)
        return 1

    ctrl, csv_handle = None, None
    args._handles = []
    result = 2
    try:
        writer = None
        if args.csv and not args.list:
            csv_handle, writer = open_csv(args.csv)
        backend = controller_factory or backend_factory(args)
        ctrl = backend(device, channel)
        if args.list:
            print("adapter opened (no motor query); transport=" + args.transport)
            result = 0
        else:
            result = collect(ctrl, configs, args, writer)
    except KeyboardInterrupt:
        result = 130
    except (OSError, RuntimeError, ValueError, ImportError) as exc:
        print(f"readout error: {exc}", file=sys.stderr)
        result = 2
    finally:
        if ctrl is not None:
            # __exit__ calls shutdown(), which can disable motors. Close the
            # transport before releasing handles; never invoke shutdown here.
            try:
                ctrl.close_bus()
            except Exception as exc:
                print(f"close_bus failed: {exc}; handles left to process exit", file=sys.stderr)
                result = 2
            else:
                try:
                    for motor in args._handles:
                        motor.close()
                    ctrl.close()
                except Exception as exc:
                    print(f"resource cleanup failed: {exc}", file=sys.stderr)
                    result = 2
        if csv_handle is not None:
            csv_handle.close()
    return result


if __name__ == "__main__":
    raise SystemExit(main())
