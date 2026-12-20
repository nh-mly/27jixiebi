"""Master-follower bench tool: read small arm via USB-CAN, read big arm telemetry
via wireless DAP COM9, map small arm angles to big arm targets, and optionally
send 0x0302 position targets.

Default requires explicit --preview (no 0x0302 writes) or --send. The mapping
is in config/teleop_mapping.json (sign/zero per joint).
"""
import argparse
import json
import math
import sys
import time
from contextlib import closing
from pathlib import Path
from types import SimpleNamespace

from communication.daplink_serial import HorcoStream, frame_0302, select_port
from communication.protocol import FeedbackDecoder
from control.joint_mapper import load as load_joint_map
from hardware.feedback import coherent_sample
from hardware.motor_config import DEFAULT_CONFIG, load_config
from hardware.motor_reader import backend_factory

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MAPPING = ROOT / "config" / "teleop_mapping.json"
MAGIC_BUTTON = 0xA5
MAX_SMALL_AGE = 0.20
MAX_BIG_AGE = 0.50
SAFE_WINDOW_RAD = 0.20
FOLLOW_WINDOW_RAD = 0.80  # Current firmware window; start-error check stays unchanged.


def parse_joints(text):
    joints = [int(part.strip()) for part in text.split(",") if part.strip()]
    if not joints or len(set(joints)) != len(joints):
        raise ValueError("--joints must be a non-empty list of unique CAN indices")
    if any(not 0 <= j <= 5 for j in joints):
        raise ValueError("--joints allows CAN0..CAN5 only")
    return tuple(sorted(joints))


def pump_big(stream, decoder):
    """Read all available bytes from COM9; return (latest_feedback, timestamp)."""
    latest = None
    when = None
    while True:
        chunk = stream.read_available()
        if not chunk:
            break
        now = time.monotonic()
        for msg in decoder.feed(chunk, now):
            latest = msg
            when = now
    return latest, when


def read_small(ctrl, motors, configs):
    for motor in motors:
        motor.request_feedback()
    for _ in range(2 * len(motors)):
        ctrl.poll_feedback_once()
    snapshots = [motor.get_state_snapshot() for motor in motors]
    sample, reason = coherent_sample(snapshots, configs, SimpleNamespace(
        stale_after=MAX_SMALL_AGE, max_skew=0.08))
    if sample is None:
        raise OSError("小臂反馈无效: " + reason)
    return sample["encoder_rad"]


def open_small_arm(config_path):
    device, channel, all_configs = load_config(config_path)
    configs = [c for c in all_configs if c.axis < 6]
    if [c.joint for c in configs] != [f"J{i}" for i in range(6)]:
        raise ValueError("小臂配置必须包含 J0..J5 六轴")
    backend = backend_factory(SimpleNamespace(
        transport="dm-device", serial_port=None, serial_baud=921600))
    ctrl = backend(device, channel)
    motors = []
    for config in configs:
        motors.append(ctrl.add_damiao_motor(config.can_id, config.feedback_id, config.sdk_model))
    return ctrl, motors, configs


def close_small_arm(ctrl, motors):
    errors = []
    try:
        if ctrl is not None:
            ctrl.close_bus()
    except Exception as exc:
        errors.append(f"close_bus failed: {exc}")
    else:
        try:
            for motor in motors:
                motor.close()
            if ctrl is not None:
                ctrl.close()
        except Exception as exc:
            errors.append(f"resource cleanup failed: {exc}")
    return errors


def main(argv=None):
    defaults = json.loads((ROOT / "config" / "daplink.yaml").read_text(encoding="utf-8-sig"))
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--preview", action="store_true", help="read both arms and print mapped targets, never writes 0x0302")
    mode.add_argument("--send", action="store_true", help="send mapped targets to the selected big-arm axes")
    parser.add_argument("--joints", help="CAN indices for --send (or preview subset), e.g. 3 or 0,1,3; default all for preview")
    parser.add_argument("--mapping", type=Path, default=DEFAULT_MAPPING)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="small-arm motors.json")
    parser.add_argument("--port", default=defaults["port"], help="default: the only Horco CDC port")
    parser.add_argument("--duration", type=float, default=0.0, help="seconds, 0 = until Ctrl+C")
    parser.add_argument("--rate", type=float, default=30.0, help="loop/send rate Hz, 10..30")
    parser.add_argument("--max-start-error", type=float, default=0.05,
                        help="send requires mapped target near current big-arm angle (rad), default 0.05")
    parser.add_argument("--relative", action="store_true",
                        help="增量模式：target = big_start + sign*(small - small_start)，忽略 mapping 的 zero")
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error("--duration must be finite and >= 0")
    if not 10 <= args.rate <= 30:
        parser.error("--rate must be 10..30 Hz")
    if not 0 < args.max_start_error <= SAFE_WINDOW_RAD:
        parser.error("--max-start-error must be >0 and <=0.20 rad")
    try:
        joints = parse_joints(args.joints) if args.joints else ((0, 1, 2, 3, 4, 5) if args.preview else None)
        if args.send and not joints:
            parser.error("--send requires --joints, e.g. --joints 3")
        mapping = load_joint_map(args.mapping, strict=True)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))

    baud = int(defaults["baud"])
    mask = sum(1 << j for j in joints) if joints else 0
    print(f"mapping: {mapping.describe()}" + ("（--relative 只用 sign，忽略 zero）" if args.relative else ""), flush=True)
    if args.send:
        print(f"SEND mode: joints={joints} mask=0x{mask:02X} "
              f"max_start_error={args.max_start_error:g}rad relative={int(args.relative)} "
              f"（big arm 固件仍限制在初始位置 ±{FOLLOW_WINDOW_RAD:g} rad）", flush=True)
    else:
        print(f"PREVIEW mode: 只读，不发送任何 0x0302；显示 joints={joints} relative={int(args.relative)}", flush=True)

    try:
        from serial.tools.list_ports import comports
        port = select_port(comports(), args.port)
    except ImportError:
        print("请安装 pyserial==3.5", file=sys.stderr)
        return 2
    except OSError as exc:
        print(f"FAIL {exc}", file=sys.stderr)
        return 2

    decoder = FeedbackDecoder()
    ctrl = motors = None
    stream = None
    result = 2
    try:
        try:
            ctrl, motors, configs = open_small_arm(args.config)
        except Exception as exc:
            raise OSError(f"小臂 USB-CAN 打开失败（请关闭 gravity_comp/viewer/DMTool 等占用适配器的程序）: {exc}") from exc
        stream = HorcoStream(port, baud)
        print(f"opened: small=USB-CAN, big={port} {baud} 8N1", flush=True)

        latest_big = None
        big_time = 0.0
        big_initial = None
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            new_big, when = pump_big(stream, decoder)
            if new_big is not None:
                latest_big, big_time = new_big, when
            try:
                small = read_small(ctrl, motors, configs)
            except OSError:
                small = None
            if (small is not None and latest_big is not None
                    and latest_big.valid_mask == 0x3F
                    and latest_big.feedback.state in ("wait_release", "ready", "expired")):
                break
            time.sleep(.01)
        if small is None:
            raise OSError("小臂六轴没有全部有效反馈")
        if latest_big is None:
            raise OSError("未收到大臂遥测，检查 COM9/固件/调试占用")
        if latest_big.valid_mask != 0x3F:
            raise OSError(f"大臂遥测 valid_mask=0x{latest_big.valid_mask:02X}，六轴未全部有效")
        big_initial = list(latest_big.feedback.actual_rad)
        small_initial = list(small)

        def map_targets(small_now):
            if args.relative:
                return [big_initial[i] + mapping.sign[i] * (small_now[i] - small_initial[i])
                        for i in range(6)]
            return mapping.apply(small_now)

        target_now = map_targets(small)
        print("起始 BIG " + " ".join(f"CAN{i}/J{i + 1}={big_initial[i]:+.4f}" for i in range(6)), flush=True)
        print("起始 SMALL " + " ".join(f"J{i}={small_initial[i]:+.4f}" for i in range(6)), flush=True)
        print("映射目标 " + " ".join(f"CAN{i}/J{i + 1}={target_now[i]:+.4f}" for i in range(6)), flush=True)

        if args.send:
            bad = [(j, target_now[j], big_initial[j])
                   for j in joints if abs(target_now[j] - big_initial[j]) > args.max_start_error]
            if bad:
                detail = "; ".join(f"CAN{j}: target={t:+.4f} big={b:+.4f} diff={t-b:+.4f}"
                                   for j, t, b in bad)
                raise OSError(f"初始目标与大臂当前角差超过 {args.max_start_error:g}rad，未发送任何 0x0302：{detail}。"
                              "请先把两臂摆到对应姿态或校正 mapping 的 zero/sign。")
            print("START CHECK OK，开始发送 0x0302。Ctrl+C 停止；停止后固件 150ms 超时保持。", flush=True)

        t0 = time.monotonic()
        next_send = t0
        next_print = t0
        seq = 0
        sent = 0
        warning_axes = set()
        while not args.duration or time.monotonic() - t0 < args.duration:
            now = time.monotonic()
            new_big, when = pump_big(stream, decoder)
            if new_big is not None:
                latest_big, big_time = new_big, when
            if latest_big is None or now - big_time > MAX_BIG_AGE:
                raise OSError("大臂遥测中断超过 0.5 秒，已停止发送")
            if latest_big.valid_mask != 0x3F:
                raise OSError(f"大臂遥测 valid_mask=0x{latest_big.valid_mask:02X}，已停止发送")
            small = read_small(ctrl, motors, configs)
            mapped = map_targets(small)
            big_actual = latest_big.feedback.actual_rad

            if args.send and now >= next_send:
                targets = list(big_actual)
                for joint in joints:
                    targets[joint] = mapped[joint]
                seq = (seq + 1) & 0xFF
                packet = frame_0302(seq, targets, (0, 0, 0, 0, mask, MAGIC_BUTTON))
                if stream.write(packet) != len(packet):
                    raise OSError("0x0302 帧写入不完整")
                sent += 1
                next_send += 1.0 / args.rate
                if next_send < now:
                    next_send = now + 1.0 / args.rate

            if now >= next_print:
                parts = []
                for joint in joints:
                    tgt = mapped[joint]
                    act = big_actual[joint]
                    flag = ""
                    if abs(tgt - big_initial[joint]) > FOLLOW_WINDOW_RAD:
                        flag = f" [超出±{FOLLOW_WINDOW_RAD:g}窗口,固件将截断]"
                        if joint not in warning_axes:
                            warning_axes.add(joint)
                    parts.append(f"CAN{joint}/J{joint + 1} 小臂={small[joint]:+.4f} 目标={tgt:+.4f} "
                                 f"大臂={act:+.4f} 差={tgt - act:+.4f}{flag}")
                print(f"[{now - t0:5.2f}s] " + " | ".join(parts), flush=True)
                next_print = now + 0.25
            time.sleep(max(0.0, min(0.002, next_send - time.monotonic())))
        print(f"DONE mode={'send' if args.send else 'preview'} sent={sent}", flush=True)
        result = 0
    except OSError as exc:
        print(f"FAIL {exc}", file=sys.stderr)
    except KeyboardInterrupt:
        print("\nSTOP 已停止发送，固件将在 150ms 超时后保持当前位置。", file=sys.stderr)
        result = 130
    finally:
        if stream is not None:
            try:
                stream.close()
            except Exception as exc:
                print(f"串口关闭失败: {exc}", file=sys.stderr)
                result = 2
        for error in close_small_arm(ctrl, motors or []):
            print(error, file=sys.stderr)
            result = 2
    return result


if __name__ == "__main__":
    raise SystemExit(main())
