"""Read the small arm and publish while the operator holds the button."""

import argparse
from contextlib import closing
from pathlib import Path
import sys

from communication.factory import add_link_arguments, axis_number, open_sender
from configs.roles import JOINT_MAPPING, MASTER_CALIBRATION, MASTER_MOTORS
from .control.master_controller import MasterController
from .hardware.small_arm_reader import open_reader
from .mapping.joint_mapper import load as load_joint_map


def add_arguments(parser, *, legacy=False):
    parser.add_argument("--axes", type=axis_number, nargs="+", default=[4])
    add_link_arguments(parser, sender=True, legacy=legacy)
    parser.add_argument("--transport", choices=("dm-device", "dm-serial"), default="dm-device")
    parser.add_argument("--serial-port")
    parser.add_argument("--serial-baud", type=int, default=921600)
    parser.add_argument("--motor-config", type=Path, default=MASTER_MOTORS)
    parser.add_argument("--calibration", type=Path, default=MASTER_CALIBRATION)
    parser.add_argument("--map", type=Path, default=JOINT_MAPPING)
    parser.add_argument("--hz", type=int, default=20)


def show_sender(reader, controller, axes, hz):
    import tkinter as tk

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
        controller.release()

    def tick():
        nonlocal valid, held, failure
        try:
            state = reader.read()
            valid, target, connected = controller.publish(state, held)
            if not valid or not connected:
                held = False
            button.configure(state="normal" if valid and connected else "disabled")
            if not connected:
                failure_detail = controller.transport.failure
                status.set("等待 gRPC 连接，已释放控制"
                           + (f"\n{failure_detail}" if failure_detail else ""))
            elif valid:
                label = "发送目标" if held else "就绪，等待按住发送"
                lines = [f"J{i} 小臂 {state.position_rad[i]:+.3f} → 大臂目标 {target[i]:+.3f} rad"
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


def run_sender(args):
    if not 10 <= args.hz <= 30:
        raise ValueError("--hz must be 10..30")
    mapping = load_joint_map(args.map, strict=True)
    with closing(open_sender(args)) as transport, open_reader(args) as reader:
        controller = MasterController(mapping, transport, args.axes)
        show_sender(reader, controller, args.axes, args.hz)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    add_arguments(parser)
    args = parser.parse_args(argv)
    try:
        run_sender(args)
    except KeyboardInterrupt:
        return 130
    except (ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as exc:
        print(f"STOP: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
