#!/usr/bin/env python3
"""Read-only arm_v7 pose verification; compute six torques, expose selected joints.

No enable/disable, zeroing, mode writes, MIT control or automatic homing.
Offline paths never import motorbridge. Live mode queries all J0..J5, never J6.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time

from motor_config import DEFAULT_CONFIG, load_config
from read_angle import backend_factory, positive, nonnegative, validate_transport, verify_limits
from urdf_gravity import (ArmModel, DEFAULT_CALIBRATION, DEFAULT_URDF,
                          encoder_to_q, load_calibration, parse_output_joints, validate_model, vector)


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--zero", action="store_true", help="offline URDF zero pose")
    mode.add_argument("--q", help="offline: six URDF angles in radians; use --q=... for negatives")
    mode.add_argument("--enc", help="offline: six encoder readings; use --enc=... for negatives")
    mode.add_argument("--validate", action="store_true", help="offline six-axis physics checks")
    mode.add_argument("--live", action="store_true", help="query J0..J5; never send control")
    p.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    p.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION)
    p.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    p.add_argument("--transport", choices=("dm-serial", "dm-device"), default="dm-serial")
    p.add_argument("--serial-port", default="COM13")
    p.add_argument("--serial-baud", type=int, default=921600)
    p.add_argument("--query-hz", type=positive, default=10.0)
    p.add_argument("--rate", type=positive, default=5.0)
    p.add_argument("--stale-after", type=positive, default=0.5)
    p.add_argument("--max-skew", type=positive, default=0.15,
                   help="maximum six-axis feedback timestamp spread, seconds")
    p.add_argument("--verify-timeout-ms", type=int, default=500)
    p.add_argument("--duration", type=nonnegative, default=0.0)
    p.add_argument("--viewer", action="store_true", help="serve localhost pose viewer")
    p.add_argument("--port", type=int, default=8010)
    p.add_argument("--csv", type=Path, help="live pose CSV; torque columns for selected joints only")
    p.add_argument("--report", type=Path, help="--validate: write offline validation JSON")
    p.add_argument("joints", nargs="*", metavar="JOINT",
                   help="output joints, e.g. j5 j4; default j5; always read/compute all six")
    args = p.parse_args(argv)
    try:
        args.axes = parse_output_joints(args.joints)
    except ValueError as exc:
        p.error(str(exc))
    if args.transport == "dm-device":
        # Unlike read_angle, this tool defaults to COM13; SDK opt-in has no serial port.
        args.serial_port = None
    validate_transport(args)
    if not 1 <= args.port <= 65535 or args.verify_timeout_ms <= 0:
        p.error("invalid port or register timeout")
    if args.report and not args.validate:
        p.error("--report requires --validate")
    if args.csv and not args.live:
        p.error("--csv requires --live")
    if args.viewer and args.validate:
        p.error("--viewer requires a pose or --live")
    return args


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


def invalid_state(reason, source, axes=(5,)):
    # Explicit nulls ensure a dropped axis never retains a plausible old torque.
    return dict(valid=False, reason=reason, source=source,
                **{f"j{i}_hold_nm": None for i in axes},
                q_rad=None, q_deg=None, encoder_rad=None, transforms=None,
                pivots=None, coms=None, limit_warnings=[])


def emit(state, axes=(5,)):
    if not state["valid"]:
        print("WAIT / NO TORQUE: " + state["reason"], flush=True)
        return
    q = " ".join(f"J{i}={v:+.2f}deg" for i, v in enumerate(state["q_deg"]))
    torques = " | ".join(f"J{i} model_hold={state[f'j{i}_hold_nm']:+.8f} N.m" for i in axes)
    print(f"{q} | {torques} (calculated, NOT sent)", flush=True)


def csv_header(axes=(5,)):
    return (["time_s", "valid", "reason"] + [f"enc{i}_rad" for i in range(6)] +
            [f"q{i}_rad" for i in range(6)] +
            [f"j{i}_model_hold_nm" for i in axes] + ["max_age_s", "skew_s"])


def open_csv(path, axes=(5,)):
    header = csv_header(axes)
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists() and path.stat().st_size:
        with path.open(encoding="utf-8", newline="") as source:
            if next(csv.reader(source), None) != header:
                raise ValueError("CSV header differs (including output joint order); choose a new CSV filename")
    handle = path.open("a", encoding="utf-8", newline="")
    writer = csv.writer(handle)
    if handle.tell() == 0:
        writer.writerow(header)
    return handle, writer


def record_csv(writer, elapsed, state, axes=(5,)):
    ages = state.get("ages_s")
    writer.writerow([f"{elapsed:.6f}", int(state["valid"]), state.get("reason", "")] +
                     (state.get("encoder_rad") or [""]*6) + (state.get("q_rad") or [""]*6) +
                     [state[f"j{i}_hold_nm"] if state["valid"] else "" for i in axes] +
                     [max(ages) if ages else "", max(ages)-min(ages) if ages else ""])


def run_live(args, model, calibration, view=None, *, controller_factory=None):
    device, channel, configs = load_config(args.config)
    configs = check_mapping(configs, calibration)
    ctrl, handles, handle = None, [], None
    result, ever_valid, final_valid = 2, False, False
    print("READ ONLY: register/state queries for J0..J5. J6 excluded. No motor control.")
    print("Output joints: " + ", ".join(f"J{i}" for i in args.axes) +
          ". URDF coordinates; motor torque direction is NOT tested.")
    try:
        writer = None
        if args.csv:
            handle, writer = open_csv(args.csv, args.axes)
        factory = controller_factory or backend_factory(args)
        ctrl = factory(device, channel)
        for config in configs:
            motor = ctrl.add_damiao_motor(config.can_id, config.feedback_id, config.sdk_model)
            handles.append(motor)
            verify_limits(motor, config, args.verify_timeout_ms)
            print("VERIFIED " + config.describe())
        start = time.monotonic()
        last_query, last_print, last_sequence, last_reason = -math.inf, -math.inf, None, None
        while not args.duration or time.monotonic()-start < args.duration:
            now = time.monotonic()
            if now-last_query >= 1/args.query_hz:
                for motor in handles:
                    motor.request_feedback()
                last_query = now
            ctrl.poll_feedback_once()
            sample, reason = coherent_sample([m.get_state_snapshot() for m in handles], configs, args)
            now = time.monotonic()
            final_valid = sample is not None
            if sample is None:
                state = invalid_state(reason, "live", args.axes)
                if view:
                    view.publish(state)
                if reason != last_reason or now-last_print >= 1/args.rate:
                    emit(state, args.axes)
                    if writer:
                        record_csv(writer, now-start, state, args.axes)
                        handle.flush()
                    last_print = now
                last_reason = reason
                last_sequence = None
            elif sample["sequence"] != last_sequence:
                # Selection affects output only; all six joints are still required/computed.
                state = dict(model.public_pose(encoder_to_q(sample["encoder_rad"], calibration), args.axes),
                             valid=True, reason="", source="live", **sample)
                if view:
                    view.publish(state, expires_in=args.stale_after-max(sample["ages_s"]))
                ever_valid = True
                last_sequence, last_reason = sample["sequence"], None
                if now-last_print >= 1/args.rate:
                    emit(state, args.axes)
                    if writer:
                        record_csv(writer, now-start, state, args.axes)
                        handle.flush()
                    last_print = now
            time.sleep(0.005)
        result = 0 if ever_valid and final_valid else 3
    except KeyboardInterrupt:
        result = 130
    except (OSError, RuntimeError, ValueError, ImportError) as exc:
        print(f"read-only gravity error: {exc}", file=sys.stderr)
        result = 2
    finally:
        if view:
            view.publish(invalid_state("reader stopped", "live", args.axes))
        if ctrl is not None:
            # No Controller context manager: __exit__/shutdown may disable motors.
            try:
                ctrl.close_bus()
            except Exception as exc:
                print(f"close_bus failed: {exc}; handles left to process exit", file=sys.stderr)
                result = 2
            else:
                try:
                    for motor in handles:
                        motor.close()
                    ctrl.close()
                except Exception as exc:
                    print(f"resource cleanup failed: {exc}", file=sys.stderr)
                    result = 2
        if handle:
            handle.close()
    return result


def main(argv=None, *, controller_factory=None):
    args = parse_args(argv)
    view = None
    try:
        model = ArmModel(args.urdf)
        calibration = load_calibration(args.calibration)
        if args.validate:
            report = validate_model(model, args.axes)
            reference = encoder_to_q(calibration["encoder_zero_rad"], calibration)
            if reference != [0]*6:
                raise ValueError("calibration reference does not map to zero")
            report["reference_maps_to_zero"] = True
            if args.report:
                args.report.parent.mkdir(parents=True, exist_ok=True)
                args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
            print(json.dumps(report, ensure_ascii=False, indent=2))
            return 0
        if args.viewer:
            from gravity_view_server import PoseViewer
            view = PoseViewer(model, calibration, args.live, args.port, args.axes)
            print(f"Pose viewer: http://127.0.0.1:{view.port}")
        if args.live:
            return run_live(args, model, calibration, view, controller_factory=controller_factory)
        encoder = vector(args.enc.split(","), 6) if args.enc is not None else None
        q = encoder_to_q(encoder, calibration) if encoder is not None else (
            vector(args.q.split(","), 6) if args.q is not None else [0]*6)
        state = dict(model.public_pose(q, args.axes), valid=True, reason="", source="offline", encoder_rad=encoder)
        emit(state, args.axes)
        if view:
            view.publish(state)
            print("OFFLINE preview. Sliders change only the displayed model. Ctrl+C to stop.")
            start = time.monotonic()
            while not args.duration or time.monotonic()-start < args.duration:
                time.sleep(0.05)
        return 0
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"configuration/model error: {exc}", file=sys.stderr)
        return 1
    finally:
        if view:
            view.close()


if __name__ == "__main__":
    raise SystemExit(main())
