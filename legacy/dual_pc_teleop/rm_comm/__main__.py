"""Run a live monitor, replay a recording, or interact with a custom terminal."""

import argparse
from contextlib import ExitStack
from dataclasses import replace
import json
import logging
import math
from pathlib import Path
import struct
import sys

from .config import DEFAULT_CONFIG, ROOT, load_config, port_key
from .protocol.arm import ArmCommand, decode_command, encode_command
from .service import CommunicationService, run_live


def number(text, *, maximum=None, allow_zero=False):
    value = float(text)
    if (not math.isfinite(value) or value < 0 or (not allow_zero and value == 0)
            or (maximum is not None and value > maximum)):
        raise argparse.ArgumentTypeError("frequency or duration is outside its allowed range")
    return value


def joint_targets(text):
    targets = [0.0] * 7
    mask = 0
    try:
        for item in text.split(","):
            name, value = item.split("=", 1)
            axis = ("j0", "j1", "j2", "j3", "j4", "j5").index(name.strip().lower())
            if mask & (1 << axis):
                raise ValueError("duplicate joint")
            targets[axis] = float(value)
            mask |= 1 << axis
        encode_command(ArmCommand(0, 0, mask, True, tuple(targets)))
    except (ValueError, struct.error) as exc:
        raise argparse.ArgumentTypeError("use finite J0..J5 targets, e.g. J0=0.1,J3=-0.2") from exc
    return mask, tuple(targets)


def parser():
    cli = argparse.ArgumentParser(description=__doc__)
    sub = cli.add_subparsers(dest="action", required=True)
    monitor = sub.add_parser("monitor", help="monitor one or both RM2027 UARTs")
    monitor.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    monitor.add_argument("--referee-port")
    monitor.add_argument("--video-port")
    monitor.add_argument("--duration", type=lambda s: number(s, allow_zero=True), default=0.0)
    monitor.add_argument("--record", type=Path, help="write a new JSONL recording")
    monitor.add_argument("--send-feedback", action="store_true", help="write 0x0310 to the video UART")
    monitor.add_argument("--read-arm", action="store_true", help="include feedback from the existing CAN adapter")
    monitor.add_argument("--transport", choices=("dm-device", "dm-serial"), default="dm-device")
    monitor.add_argument("--serial-port", help="Damiao adapter port for dm-serial")
    monitor.add_argument("--serial-baud", type=int, default=921600)
    monitor.add_argument("--motor-config", type=Path, default=ROOT / "config/motors.json")
    monitor.add_argument("--calibration", type=Path, default=ROOT / "config/arm_v7_calibration.json")
    monitor.add_argument("--query-hz", type=lambda s: number(s, maximum=20, allow_zero=True), default=0.0,
                         help="optional read-only queries, in Hz per configured motor")

    replay = sub.add_parser("replay", help="decode a monitor JSONL recording without hardware")
    replay.add_argument("recording", type=Path)
    replay.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    replay.add_argument("--expire-after", type=lambda s: number(s, allow_zero=True), default=0.0)

    terminal = sub.add_parser("terminal", help="connect to the custom terminal MQTT interface")
    terminal.add_argument("--robot-id", type=int, required=True)
    terminal.add_argument("--host", default="192.168.12.1")
    terminal.add_argument("--port", type=int, default=3333)
    terminal.add_argument("--duration", type=lambda s: number(s, allow_zero=True), default=0.0)
    terminal.add_argument("--target", type=joint_targets, help="preview J0..J5 positions in radians")
    terminal.add_argument("--hz", type=lambda s: number(s, maximum=75), default=20.0)
    return cli


def emit(snapshot):
    print(json.dumps(snapshot, ensure_ascii=False, allow_nan=False), flush=True)


def open_arm(args):
    # Existing CAN scripts use flat imports from this directory.
    sys.path.insert(0, str(ROOT / "can"))
    from motor_config import load_config as load_motors
    from read_angle import backend_factory, validate_transport, verify_limits
    from urdf_gravity import load_calibration
    from .arm_bridge import ArmFeedbackSource

    validate_transport(args)
    device, channel, motors = load_motors(args.motor_config)
    calibration = load_calibration(args.calibration)
    records = calibration["joints"]
    for motor in motors:
        if motor.axis < 6:
            record = records[motor.axis]
            if (motor.model, motor.can_id, motor.feedback_id) != (
                    record["model"], int(record["can_id"], 0), int(record["feedback_id"], 0)):
                raise ValueError(f"{motor.joint}: CAN configuration differs from calibration")
    ctrl = backend_factory(args)(device, channel)
    source = ArmFeedbackSource(ctrl, motors, calibration, stale_after_s=0.5, query_hz=args.query_hz)
    if args.query_hz:
        try:
            for config, motor in source.handles:
                try:
                    verify_limits(motor, config, 500)
                except (RuntimeError, ValueError) as exc:
                    logging.warning("%s will be marked invalid: %s", config.joint, exc)
                    source.invalid_axes.add(config.axis)
        except BaseException:
            source.close()
            raise
    return source


def monitor(args):
    from .transport.serial import SerialLink

    config = load_config(args.config)
    config = replace(config, referee_port=args.referee_port or config.referee_port,
                     video_port=args.video_port or config.video_port).validate()
    ports = {name: path for name, path in (("referee", config.referee_port), ("video", config.video_port)) if path}
    if not ports:
        raise ValueError("configure at least one RM UART via --referee-port or --video-port")
    if (args.read_arm and not args.send_feedback) or (args.query_hz and not args.read_arm):
        raise ValueError("use --send-feedback with --read-arm and --read-arm with --query-hz")
    if args.send_feedback and "video" not in ports:
        raise ValueError("--send-feedback requires a video UART")
    if args.read_arm and args.serial_port and port_key(args.serial_port) in {port_key(p) for p in ports.values()}:
        raise ValueError("the Damiao adapter and RM UARTs must use distinct ports")

    with ExitStack() as resources:
        handle = resources.enter_context(args.record.open("x", encoding="utf-8")) if args.record else None
        links = {}
        for name, path in ports.items():
            link = SerialLink(path, 115200 if name == "referee" else 921600,
                              read_only=name != "video" or not args.send_feedback)
            resources.callback(link.close)
            links[name] = link
        source = open_arm(args) if args.read_arm else None
        if source:
            resources.callback(source.close)

        def record(elapsed, link, data):
            if handle:
                handle.write(json.dumps({"t": elapsed, "link": link,
                                         "hex": data.hex() if data is not None else None}) + "\n")

        run_live(CommunicationService(config), links, duration=args.duration,
                 feedback_hz=config.feedback_hz if args.send_feedback else 0.0,
                 source=source, emit=emit, record=record)


def replay(args):
    service = CommunicationService(load_config(args.config))
    now = 0.0
    with args.recording.open(encoding="utf-8-sig") as handle:
        for line_number, line in enumerate(handle, 1):
            try:
                row = json.loads(line)
                timestamp, link, data = row["t"], row["link"], row["hex"]
                if type(timestamp) not in (float, int) or not math.isfinite(timestamp) or timestamp < now:
                    raise ValueError("timestamps must be finite and nondecreasing")
                if link not in service.decoders:
                    raise ValueError("recording link must be referee or video")
                if data is None:
                    service.disconnect(link)
                else:
                    service.feed(link, bytes.fromhex(data), timestamp)
                now = timestamp
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(f"invalid recording line {line_number}: {exc}") from exc
    emit(service.snapshot(now + args.expire_after))


def terminal(args):
    from .terminal.client import send, watch

    if args.robot_id not in (1, 3, 4, 5, 6, 7, 8, 9, 101, 103, 104, 105, 106, 107, 108, 109):
        raise ValueError("use the assigned RM2027 robot ID as the MQTT client ID")
    if not 0 < args.port <= 65535:
        raise ValueError("invalid MQTT port")
    if args.target is None:
        watch(args.robot_id, args.host, args.port, args.duration)
        return
    if not args.duration:
        raise ValueError("--target requires a positive --duration")
    mask, target = args.target
    send(args.robot_id, args.host, args.port, mask=mask, target=target,
         hz=args.hz, duration=args.duration, on_feedback=lambda line: print(line, flush=True))


def main():
    args = parser().parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
    try:
        {"monitor": monitor, "replay": replay, "terminal": terminal}[args.action](args)
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, ValueError, ImportError) as exc:
        print(f"rm_comm: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
