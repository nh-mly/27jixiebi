#!/usr/bin/env python3
"""用 CAN 读到的电机角度驱动 armview 的网页 3D 视图（只读，不发控制指令）。

复用 rm27-arm-mirror 里抽出的 armview 包：

    can/read_angle.py   读角度      →  本脚本  →  armview（MuJoCo + 网页）
                        gravity.so  模型角/力矩

用法：

    # 没有硬件先看页面动起来（正弦假数据）
    python3 can/viewer.py --demo

    # 真机：只被动收总线上已有的反馈（CtrBoard 在发指令时）
    python3 can/viewer.py --all

    # 总线上没人发指令时，主动查询状态（不控制运动）
    python3 can/viewer.py --all --query --fixed "5=-1.5455"

浏览器打开 http://127.0.0.1:8008 。

依赖：`pip install -e ../rm27-arm-mirror/packages/armview`（或设 PYTHONPATH）。
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent

# motorbridge / DM_Device SDK 是 vendored 的，和 can/read_angle.py 一致
VENDOR = ROOT / "vendor"
if VENDOR.is_dir():
    sys.path.insert(0, str(VENDOR))
_LIB_NAME = "dm_device.dll" if sys.platform.startswith("win") else "libdm_device.so"
LIB = HERE / "lib" / _LIB_NAME
if LIB.exists() and "MOTOR_DM_DEVICE_LIB" not in os.environ:
    os.environ["MOTOR_DM_DEVICE_LIB"] = str(LIB)

if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
from slave_map import JointMap, load as load_joint_map  # noqa: E402

RAD2DEG = 180.0 / math.pi


def import_armview():
    """导入 armview；没装时尝试用同级的 rm27-arm-mirror 源码目录。"""
    try:
        import armview  # noqa: F401
        return armview
    except ImportError:
        pass
    local = ROOT / "third_party" / "armview" / "src"
    if local.is_dir():
        sys.path.insert(0, str(local))
        import armview  # noqa: F401
        return armview
    sibling = ROOT.parent / "rm27-arm-mirror" / "packages" / "armview" / "src"
    if sibling.is_dir():
        sys.path.insert(0, str(sibling))
        import armview  # noqa: F401
        return armview
    print("找不到 armview，先安装：", file=sys.stderr)
    print("  .venv/bin/pip install -e third_party/armview", file=sys.stderr)
    raise SystemExit(2)


def parse_fixed(text: str) -> dict[int, float]:
    fixed: dict[int, float] = {}
    for chunk in str(text or "").split(","):
        chunk = chunk.strip()
        if not chunk:
            continue
        axis_text, value_text = chunk.split("=")
        axis = int(axis_text)
        if not 0 <= axis <= 5:
            raise ValueError(f"axis {axis} out of range 0..5")
        fixed[axis] = float(value_text)
    return fixed


def axis_name(motor_id: int) -> str:
    return f"J{motor_id - 1}" if 1 <= motor_id <= 6 else "?"


def run_demo(session, mapping: JointMap, hz: float = 60.0) -> None:
    """没有硬件时用正弦假数据驱动，验证页面链路。"""
    session.set_status(True, f"演示模式（假数据）· {mapping.describe()}", port="", source="demo")
    t0 = time.monotonic()
    last_print = 0.0
    while True:
        t = time.monotonic() - t0
        q = [0.35 * math.sin(2 * math.pi * 0.15 * t),
             0.40 * math.sin(2 * math.pi * 0.11 * t + 0.6),
             0.45 * math.sin(2 * math.pi * 0.09 * t + 1.2),
             0.25 * math.sin(2 * math.pi * 0.13 * t + 0.3),
             0.30 * math.sin(2 * math.pi * 0.17 * t + 2.0),
             0.50 * math.sin(2 * math.pi * 0.07 * t)]
        sim_q = mapping.apply(q)
        session.feed(sim_q, tau=[0.0] * 6, raw=q, source="demo")
        now = time.monotonic()
        if now - last_print >= 2.0:
            last_print = now
            print("map raw=" + " ".join(f"{v:+.2f}" for v in q)
                  + "  sim=" + " ".join(f"{v:+.2f}" for v in sim_q), flush=True)
        time.sleep(1.0 / hz)


def open_can(args):
    """Open the adapter and register motors.

    Returns (ctrl, motors, fixed, fill, gravity). Raises RuntimeError with a
    user-facing message; nothing is started server-side in that case.
    """
    from motorbridge import CallError, Controller

    fixed = parse_fixed(args.fixed)

    try:
        fill = [float(v) for v in args.fill.split(",")]
    except ValueError:
        raise ValueError(f"--fill 解析失败：{args.fill}")
    if len(fill) != 6:
        raise ValueError(
            f"--fill 需要 6 个逗号分隔的角度，收到 {len(fill)} 个：{args.fill}")

    gravity = None
    if not args.no_gravity:
        try:
            from gravity_bridge import GravityModel
            gravity = GravityModel(args.gravity_lib) if args.gravity_lib else GravityModel()
        except Exception as exc:
            print(f"没有重力模型（{exc}），退回编码器角直连，姿态可能有零位偏差",
                  file=sys.stderr)

    targets = list(range(1, 7)) if args.motor is None else [args.motor + 1]
    try:
        ctrl = Controller.from_dm_device(args.device, args.channel)
    except CallError as exc:
        raise RuntimeError(
            f"打不开适配器：{exc}\n"
            "检查 USB、udev 规则（见 can/README.md）；没有硬件可先用 --demo")

    motors = []
    try:
        for motor_id in targets:
            motors.append((motor_id,
                           ctrl.add_damiao_motor(motor_id, 0x10 + motor_id, args.dm_model)))
    except Exception:
        ctrl.close()
        raise
    return ctrl, motors, fixed, fill, gravity


def run_can(args, session, ctrl, motors, fixed, fill, gravity, mapping) -> int:
    from motorbridge import CallError

    session.set_status(True, f"CAN 已连接 {args.device}", port=args.device, source="can")

    latest: dict[int, float] = dict(fixed)
    last_seq = {mid: None for mid, _ in motors}
    last_query = {mid: 0.0 for mid, _ in motors}
    query_period = 1.0 / args.query_hz if (args.query and args.query_hz > 0) else 0.0

    last_map_print = 0.0
    try:
        while True:
            now = time.monotonic()
            if args.query:
                for motor_id, motor in motors:
                    if (motor_id - 1) in fixed or not query_period:
                        continue
                    if now - last_query[motor_id] < query_period:
                        continue
                    last_query[motor_id] = now
                    try:
                        motor.request_feedback()
                    except CallError:
                        pass
            try:
                ctrl.poll_feedback_once()
            except CallError as exc:
                session.set_status(False, f"CAN 断开：{exc}", port=args.device, source="can")
                time.sleep(0.5)
                continue

            changed = False
            for motor_id, motor in motors:
                snapshot = motor.get_state_snapshot()
                if snapshot is None or last_seq[motor_id] == snapshot.feedback_sequence:
                    continue
                last_seq[motor_id] = snapshot.feedback_sequence
                latest[motor_id - 1] = snapshot.state.pos
                changed = True

            if changed:
                encoder = list(fill)
                for axis, angle in latest.items():
                    encoder[axis] = angle
                if gravity is not None:
                    q_raw = gravity.model_q(encoder)  # 编码器角 → 主手模型角
                    tau = gravity(encoder)
                else:
                    q_raw = encoder
                    tau = [0.0] * 6
                q_sim = mapping.apply(q_raw)          # 主手 → 从手，不截断
                session.feed(q_sim, tau=tau, raw=q_raw, source="can")
                if now - last_map_print >= 2.0:
                    last_map_print = now
                    print("map raw=" + " ".join(f"{v:+.2f}" for v in q_raw)
                          + "  sim=" + " ".join(f"{v:+.2f}" for v in q_sim), flush=True)
            time.sleep(0.002)
    except KeyboardInterrupt:
        return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="CAN 角度 → armview 网页 3D（只读）")
    p.add_argument("--port", type=int, default=8008, help="网页端口（默认 8008）")
    p.add_argument("--title", default="arm-pc-sim · CAN 主从仿真",
                   help="页面标题（默认 arm-pc-sim · CAN 主从仿真）")
    p.add_argument("--model", default=None, help="MJCF（默认 armview 自带 arm_v7_scene.xml）")
    p.add_argument("--demo", action="store_true", help="不接硬件，用正弦假数据")
    p.add_argument("--all", action="store_true", help="六轴全部读（不写 --motor 时的默认）")
    p.add_argument("--motor", type=int, default=None, help="只读某一轴 0..5（默认六轴）")
    p.add_argument("--device", default="usb2canfd", help="usb2canfd 或 usb2canfd-dual")
    p.add_argument("--channel", default="0", help="适配器通道")
    p.add_argument("--dm-model", dest="dm_model", default="4310", help="达妙电机型号")
    p.add_argument("--query", action="store_true", help="主动查询状态（总线上没人发指令时）")
    p.add_argument("--query-hz", type=float, default=50.0)
    p.add_argument("--fixed", default="", help='没有反馈的轴固定角度："5=-1.5455"')
    p.add_argument("--fill", default="0,0,0,0,0,0", help="从没上报过的轴的编码器角")
    p.add_argument("--map", default=str(ROOT / "config" / "joints.yaml"),
                   help="主从映射配置（默认 config/joints.yaml）")
    p.add_argument("--no-map", action="store_true", help="不做主从映射，直接用主手模型角")
    p.add_argument("--no-gravity", action="store_true", help="不用固件模型换算模型角")
    p.add_argument("--gravity-lib", default=None, help="libgravity.so 路径")
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if args.motor is not None and not 0 <= args.motor <= 5:
        print("--motor 必须是 0..5", file=sys.stderr)
        return 1

    armview = import_armview()
    try:
        model = armview.ArmModel(args.model) if args.model else armview.ArmModel()
    except ModuleNotFoundError as exc:
        if "mujoco" in str(exc):
            print("缺少 mujoco（armview 的依赖）。装到本仓库的 vendor/：", file=sys.stderr)
            print("  python3 -m pip install --target vendor mujoco", file=sys.stderr)
            print("装好后直接用 python3 运行即可，不需要其它虚拟环境。", file=sys.stderr)
            return 2
        raise

    session = armview.PoseSession(model)

    mapping = JointMap.identity() if args.no_map else load_joint_map(args.map)
    source = "恒等映射（--no-map）" if args.no_map else args.map
    print(f"映射: {mapping.describe()}   来源: {source}")

    if args.demo:
        viewer = armview.PoseViewer(session, port=args.port, title=args.title).start()
        print(f"网页: {viewer.url}")
        print(f"模型: {model.path}")
        print("只读：不使能、不控制电机，只显示姿态")
        try:
            run_demo(session, mapping)
        except KeyboardInterrupt:
            pass
        finally:
            viewer.stop()
        return 0

    # 先连设备，连不上就直接退出，不留下一个空白网页
    try:
        ctrl, motors, fixed, fill, gravity = open_can(args)
    except ValueError as exc:          # bad arguments: usage error
        print(exc, file=sys.stderr)
        return 1
    except RuntimeError as exc:        # cannot open the adapter
        print(exc, file=sys.stderr)
        return 2

    viewer = armview.PoseViewer(session, port=args.port, title=args.title).start()
    print(f"网页: {viewer.url}")
    print(f"模型: {model.path}")
    print("只读：不使能、不控制电机，只显示姿态")
    try:
        return run_can(args, session, ctrl, motors, fixed, fill, gravity, mapping)
    finally:
        try:
            ctrl.close()
        except Exception:
            pass
        viewer.stop()


if __name__ == "__main__":
    raise SystemExit(main())
