#!/usr/bin/env python3
"""Discover Damiao ID pairs using state requests only; no model-scaled values.

Never enables/disables motors, writes parameters, sets modes or sends motion.
A hit identifies a replying address pair, not a physical joint or motor model.
"""
from __future__ import annotations

if __package__ in (None, ""):
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import argparse
import sys
import time

from hardware.motor_reader import add_transport_args, backend_factory, positive, validate_transport


def feedback_modes(text):
    modes = []
    for token in text.split(","):
        token = token.strip().lower()
        if token in ("offset", "same"):
            value = token
        else:
            try:
                value = int(token, 0)
            except ValueError:
                raise ValueError("feedback modes must be offset, same or numeric IDs") from None
            if not 0 <= value <= 0x7FF:
                raise ValueError("feedback IDs must be 0..0x7FF")
        if value not in modes:
            modes.append(value)
    if not modes:
        raise ValueError("at least one feedback mode is required")
    return modes


def probe(ctrl, motor, timeout, retries):
    """Poll repeatedly so silence is distinct from an old cached snapshot."""
    before = motor.get_state_snapshot()
    previous_seq = before.feedback_sequence if before is not None else None
    started = time.monotonic()
    sent = 0
    while time.monotonic() - started < timeout:
        elapsed = time.monotonic() - started
        if sent < retries and elapsed >= sent * timeout / retries:
            motor.request_feedback()
            sent += 1
        ctrl.poll_feedback_once()
        snapshot = motor.get_state_snapshot()
        if (snapshot is not None and snapshot.feedback_sequence != previous_seq
                and 0 <= snapshot.feedback_age_s <= timeout):
            return snapshot
        time.sleep(0.005)
    return None


def discover(args, factory):
    hits = []
    for mode in feedback_modes(args.feedback_modes):
        print(f"\nfeedback mode={mode}; command IDs {args.start_id}..{args.end_id}", flush=True)
        ctrl, handles = None, []
        try:
            ctrl = factory(args.device, args.channel)
            for mid in range(args.start_id, args.end_id + 1):
                fid = mid + 0x10 if mode == "offset" else mid if mode == "same" else mode
                # Model is required by the backend parser. Never display its
                # decoded position/velocity/torque: the actual model is unknown.
                motor = ctrl.add_damiao_motor(mid, fid, "4310")
                handles.append(motor)
                snapshot = probe(ctrl, motor, args.timeout, args.retries)
                if snapshot is None:
                    print(f"[none] command=0x{mid:02X} feedback=0x{fid:02X}", flush=True)
                    continue
                state = snapshot.state
                actual_fid = getattr(state, "arbitration_id", None)
                hits.append((mid, fid, actual_fid, state.status_code, state.fault_code))
                actual_text = f" actual_feedback=0x{actual_fid:02X}" if actual_fid is not None else ""
                print(f"[HIT] command=0x{mid:02X} feedback=0x{fid:02X} (candidate){actual_text} "
                      f"status={state.status_code} fault={state.fault_code} "
                      f"age={snapshot.feedback_age_s * 1000:.0f}ms", flush=True)
        finally:
            if ctrl is not None:
                # As with the reader: close transport before releasing handles,
                # and do not use Controller.__exit__ / shutdown / disable_all.
                ctrl.close_bus()
                for motor in handles:
                    motor.close()
                ctrl.close()
    print("\n--- discovery summary (address pairs only; joints/models unknown) ---")
    for mid, fid, actual_fid, status, fault in hits:
        actual_text = f" actual_feedback=0x{actual_fid:02X}" if actual_fid is not None else ""
        print(f"command=0x{mid:02X} candidate_feedback=0x{fid:02X}{actual_text} status={status} fault={fault}")
    if not hits:
        print("No state replies in the tested ID/feedback ranges. This does not exclude other IDs.")
        print("Check motor power, CAN wiring/termination, adapter channel and matching CAN bitrate.")
    else:
        print("Do not infer joint names from these IDs. Motors sharing an ID need individual identification.")
    return 0 if hits else 3


def main(argv=None, *, controller_factory=None):
    p = argparse.ArgumentParser(description="Read-only Damiao ID discovery; no motion commands.")
    p.add_argument("--device", choices=("usb2canfd", "usb2canfd-dual"), default="usb2canfd")
    p.add_argument("--channel", choices=("0", "1"), default="0")
    add_transport_args(p)
    p.add_argument("--start-id", type=lambda v: int(v, 0), default=0)
    p.add_argument("--end-id", type=lambda v: int(v, 0), default=16)
    p.add_argument("--feedback-modes", default="0,1,same,offset",
                   help="comma-separated reply IDs or same/offset (=command+0x10)")
    p.add_argument("--timeout", type=positive, default=0.2, help="seconds per address pair")
    p.add_argument("--retries", type=int, default=2, help="state requests per address pair")
    args = p.parse_args(argv)
    try:
        validate_transport(args)
        if not 0 <= args.start_id <= args.end_id <= 0x7F:
            raise ValueError("command ID range must be within 0..0x7F")
        if args.device == "usb2canfd" and args.channel != "0":
            raise ValueError("single-channel adapter requires channel 0")
        if not 1 <= args.retries <= 10:
            raise ValueError("--retries must be 1..10")
        feedback_modes(args.feedback_modes)
        print("READ-ONLY DISCOVERY: state requests; no parameter writes or motor enable/disable.")
        print(f"transport={args.transport}" + (
            f" serial_port={args.serial_port} serial_baud={args.serial_baud}" if args.transport == "dm-serial" else ""))
        factory = controller_factory or backend_factory(args)
        return discover(args, factory)
    except KeyboardInterrupt:
        print("Discovery interrupted.")
        return 130
    except (OSError, RuntimeError, ValueError, ImportError) as exc:
        print(f"discovery error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
