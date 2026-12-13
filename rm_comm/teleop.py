"""Small-arm read-only publisher and large-arm LAN preview."""

import argparse
import json
import math
from pathlib import Path
import sys
import time

from .arm_bridge import ArmFeedbackSource
from .protocol.arm import AXES
from .transport.teleop_udp import DatagramLink, TargetReceiver, TargetSender, endpoint, load_key

ROOT = Path(__file__).resolve().parents[1]
ZERO = (0.0,) * AXES


def joint_mask(axes):
    return sum(1 << axis for axis in set(axes))


def axis_number(name):
    name = name.lower()
    if name not in ("j0", "j1", "j2", "j3", "j4", "j5"):
        raise argparse.ArgumentTypeError("use a joint name from J0 to J5")
    return int(name[1])


def add_link_arguments(parser, *, sender, required=True):
    parser.add_argument("--bind-ip", required=required, help="local IPv4 address")
    parser.add_argument("--peer-ip", required=required, help="other computer's IPv4 address")
    parser.add_argument("--port", type=int, default=50051 if sender else 50050)
    parser.add_argument("--peer-port", type=int, default=50050 if sender else 50051)
    if not sender:
        parser.add_argument("--timeout-ms", type=int, default=250, help="remote target lifetime (100..500 ms)")


def open_link(args):
    return DatagramLink(endpoint(args.bind_ip, args.port), endpoint(args.peer_ip, args.peer_port), load_key())


def open_receiver(args, link, axes, *, require_release=False):
    if not 100 <= args.timeout_ms <= 500:
        raise ValueError("--timeout-ms must be 100..500")
    return TargetReceiver(link, args.timeout_ms / 1000, joint_mask(axes), require_release=require_release)


def load_master_calibration(path):
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    signs = tuple(float(value) for value in data["position_sign"])
    zeros = tuple(float(value) for value in data["encoder_zero_rad"])
    if data["joint_order"] != [f"J{i}" for i in range(6)] or len(signs) != 6 or len(zeros) != 6:
        raise ValueError("small-arm calibration requires J0..J5 in order")
    if any(sign not in (-1, 1) for sign in signs) or not all(map(math.isfinite, zeros)):
        raise ValueError("small-arm calibration requires +/-1 signs and finite encoder zeros")
    return {"position_sign": signs, "encoder_zero_rad": zeros}


def show_sender(source, mapping, sender, axes, hz):
    import tkinter as tk

    mask = joint_mask(axes)
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        raise RuntimeError(f"opening the small-arm operator window requires a graphical desktop: {exc}") from exc
    root.title("小臂遥控")
    root.configure(padx=20, pady=16)
    status = tk.StringVar(value="正在读取小臂反馈")
    tk.Label(root, textvariable=status, justify="left", anchor="w", width=54).pack(fill="x")
    button = tk.Button(root, text="按住发送目标，松开停止", padx=14, pady=8, state="disabled")
    button.pack(fill="x", pady=(12, 0))
    held, valid, failure = False, False, None

    def press(_event):
        nonlocal held
        held = valid

    def release(_event=None):
        nonlocal held
        held = False
        sender.send(0, ZERO)

    def tick():
        nonlocal valid, held, failure
        try:
            feedback = source.read(0, None)
            valid = feedback.model_mask & mask == mask
            if not valid:
                held = False
            target = (*mapping.apply(feedback.model_rad[:6]), 0.0) if valid else ZERO
            sender.send(mask if held else 0, target)
            button.configure(state="normal" if valid else "disabled")
            if valid:
                label = "发送目标" if held else "就绪，等待按住发送"
                lines = [f"J{i} 小臂 {feedback.model_rad[i]:+.3f} → 大臂目标 {target[i]:+.3f} rad"
                         for i in sorted(set(axes))]
                status.set("\n".join([label, *lines]))
            else:
                status.set("所选轴缺少新鲜反馈，已释放控制")
            root.after(round(1000 / hz), tick)
        except (OSError, RuntimeError, ValueError) as exc:
            failure = exc
            root.quit()

    button.bind("<ButtonPress-1>", press)
    root.bind("<ButtonRelease-1>", release)
    root.bind("<FocusOut>", release)
    root.bind("<Unmap>", release)
    root.protocol("WM_DELETE_WINDOW", root.quit)
    try:
        root.after(0, tick)
        root.mainloop()
    finally:
        try:
            release()
        finally:
            root.destroy()
    if failure is not None:
        raise failure


def run_sender(args, link):
    sys.path.insert(0, str(ROOT / "can"))
    from motor_config import load_config
    from read_angle import backend_factory, validate_transport, verify_limits
    from slave_map import load as load_joint_map

    if not 10 <= args.hz <= 30:
        raise ValueError("--hz must be 10..30")
    validate_transport(args)
    device, channel, configs = load_config(args.motor_config)
    motors = [motor for motor in configs if motor.axis in args.axes]
    if {motor.axis for motor in motors} != set(args.axes):
        raise ValueError("selected small-arm axis is missing from motor config")
    calibration = load_master_calibration(args.calibration)
    mapping = load_joint_map(args.map, strict=True)
    ctrl = backend_factory(args)(device, channel)
    source = ArmFeedbackSource(ctrl, motors, calibration, stale_after_s=0.12,
                               query_hz=2 * args.hz, poll_count=2 * len(motors))
    try:
        for config, motor in source.handles:
            verify_limits(motor, config, 1000)
            print(f"VERIFIED {config.describe()}", flush=True)
        show_sender(source, mapping, TargetSender(link), args.axes, args.hz)
    finally:
        source.close()


def run_preview(args, link):
    receiver = open_receiver(args, link, args.axes)
    end = time.monotonic() + args.duration if args.duration else math.inf
    last_print = -math.inf
    was_active = None
    while time.monotonic() < end:
        command = receiver.poll()
        now = time.monotonic()
        active = command is not None
        if active != was_active or active and now - last_print >= 0.2:
            print(json.dumps({"active": active, "target_rad": {
                f"J{i}": command.target_rad[i] for i in sorted(set(args.axes))
            } if active else {}}), flush=True)
            was_active, last_print = active, now
        time.sleep(0.01)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    send = modes.add_parser("send", help="read the small arm and publish while the button is held")
    preview = modes.add_parser("preview", help="display incoming targets without opening a CAN adapter")
    for command in (send, preview):
        command.add_argument("--axes", type=axis_number, nargs="+", default=[4])
        add_link_arguments(command, sender=command is send)
    send.add_argument("--transport", choices=("dm-device", "dm-serial"), default="dm-device")
    send.add_argument("--serial-port")
    send.add_argument("--serial-baud", type=int, default=921600)
    send.add_argument("--motor-config", type=Path, default=ROOT / "config/teleop_master_motors.json")
    send.add_argument("--calibration", type=Path, default=ROOT / "config/teleop_master_calibration.json")
    send.add_argument("--map", type=Path, default=ROOT / "config/joints.yaml")
    send.add_argument("--hz", type=int, default=20)
    preview.add_argument("--duration", type=float, default=0, help="seconds, 0 runs until interrupted")
    args = parser.parse_args(argv)
    try:
        if args.mode == "preview" and (not math.isfinite(args.duration) or args.duration < 0):
            raise ValueError("--duration must be finite and nonnegative")
        with open_link(args) as link:
            if args.mode == "send":
                run_sender(args, link)
            else:
                run_preview(args, link)
    except KeyboardInterrupt:
        return 130
    except (ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as exc:
        print(f"STOP: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
