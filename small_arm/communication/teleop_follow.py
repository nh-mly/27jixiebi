"""Route B follow test for one or more CAN axes.

Reads joint telemetry from the manipulator firmware, then sends 0x0302 frames
at 20-50 Hz. button[4] carries the CAN-axis mask, button[5]=0xA5 is the safety
magic. The firmware follows only the selected axes in pure position mode within
+/-0.20 rad of each axis's start pose and holds all other axes at their measured
positions. Stops sending on exit; the firmware's 150 ms timeout holds the pose.
"""
import argparse
import json
import math
import sys
import time
from contextlib import closing
from pathlib import Path

from communication.daplink_serial import HorcoStream, frame_0302, select_port
from communication.protocol import FeedbackDecoder

MAGIC_BUTTON = 0xA5
ALLOWED_JOINTS = (0, 1, 2, 3, 4, 5)  # CAN0..CAN5 (gripper CAN6 is not in this protocol)


def parse_joints(text):
    try:
        joints = [int(part.strip()) for part in text.split(",") if part.strip()]
    except ValueError as exc:
        raise ValueError("--joints must be comma-separated CAN indices, e.g. 3 or 0,1,3") from exc
    if not joints or len(set(joints)) != len(joints):
        raise ValueError("--joints must be a non-empty list of unique CAN indices")
    for joint in joints:
        if joint not in ALLOWED_JOINTS:
            raise ValueError(f"CAN{joint} is not allowed (allowed: {ALLOWED_JOINTS})")
    return tuple(sorted(joints))


def main(argv=None):
    defaults = json.loads((Path(__file__).resolve().parents[1] / "config/daplink.yaml").read_text(encoding="utf-8-sig"))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--joints", required=True, help="CAN indices, e.g. 3 or 0,1,3 (CAN0..CAN4)")
    parser.add_argument("--port", default=defaults["port"], help="default: the only Horco CDC port")
    parser.add_argument("--duration", type=float, default=10.0, help="seconds, default 10")
    parser.add_argument("--amplitude", type=float, default=0.08, help="rad, default 0.08 (max 0.20)")
    parser.add_argument("--freq", type=float, default=0.2, help="Hz, default 0.2")
    parser.add_argument("--rate", type=float, default=30.0, help="send rate Hz, default 30")
    args = parser.parse_args(argv)
    try:
        joints = parse_joints(args.joints)
    except ValueError as exc:
        parser.error(str(exc))
    if not (2.0 <= args.duration <= 60.0):
        parser.error("--duration must be 2..60 seconds")
    if not (0.0 < args.amplitude <= 0.20):
        parser.error("--amplitude must be >0 and <=0.20 rad")
    if not (0.05 <= args.freq <= 0.5):
        parser.error("--freq must be 0.05..0.5 Hz")
    if not (10.0 <= args.rate <= 50.0):
        parser.error("--rate must be 10..50 Hz")
    mask = sum(1 << joint for joint in joints)

    try:
        from serial.tools.list_ports import comports
        port = select_port(comports(), args.port)
    except ImportError:
        print("请安装 pyserial==3.5", file=sys.stderr)
        return 2
    except OSError as exc:
        print(f"FAIL {exc}", file=sys.stderr)
        return 2

    baud = int(defaults["baud"])
    labels = ",".join(f"CAN{j}(打印J{j + 1})" for j in joints)
    print(f"{port} {baud} 8N1 | {labels} 跟随 mask=0x{mask:02X} amplitude={args.amplitude:g}rad "
          f"freq={args.freq:g}Hz rate={args.rate:g}Hz duration={args.duration:g}s", flush=True)
    decoder = FeedbackDecoder()
    try:
        with closing(HorcoStream(port, baud)) as stream:
            latest = None
            latest_time = 0.0
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                chunk = stream.read_available()
                if chunk:
                    now = time.monotonic()
                    for msg in decoder.feed(chunk, now):
                        latest = msg
                        latest_time = now
                if (latest is not None and latest.valid_mask == 0x3F
                        and latest.feedback.state in ("wait_release", "ready", "expired")):
                    break
                time.sleep(.005)
            if latest is None:
                raise OSError("未收到关节角遥测，未发送任何 0x0302 帧。")
            if latest.valid_mask != 0x3F:
                raise OSError(f"遥测 valid_mask=0x{latest.valid_mask:02X}，六轴未全部有效，未发送 0x0302 帧。")
            start = tuple(latest.feedback.actual_rad)
            print("START " + " ".join(f"CAN{i}/J{i + 1}={start[i]:+.4f}rad" for i in range(6)), flush=True)
            print("仅选中轴在各自初始位置 ±%.3f rad 内做小幅正弦跟随；其他轴由固件保持在当前实测位置。"
                  % args.amplitude, flush=True)

            t0 = time.monotonic()
            next_send = t0
            next_print = t0
            seq = 0
            sent = 0
            while time.monotonic() - t0 < args.duration:
                chunk = stream.read_available()
                now = time.monotonic()
                if chunk:
                    for msg in decoder.feed(chunk, now):
                        latest = msg
                        latest_time = now
                if latest is None or now - latest_time > 0.5:
                    raise OSError("遥测中断超过 0.5 秒，已停止发送 0x0302。")
                if any((latest.valid_mask & (1 << j)) == 0 for j in joints):
                    raise OSError(f"选中轴遥测无效 valid_mask=0x{latest.valid_mask:02X}，已停止发送 0x0302。")
                elapsed = now - t0
                offset = args.amplitude * math.sin(2.0 * math.pi * args.freq * elapsed)
                targets = list(latest.feedback.actual_rad)
                for joint in joints:
                    targets[joint] = start[joint] + offset
                if now >= next_send:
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
                        target = targets[joint]
                        actual = latest.feedback.actual_rad[joint]
                        parts.append(f"CAN{joint}/J{joint + 1} tgt={target:+.4f} act={actual:+.4f} "
                                     f"err={actual - target:+.4f}")
                    print(f"[{elapsed:5.2f}s] " + " | ".join(parts) + f" | valid=0x{latest.valid_mask:02X}",
                          flush=True)
                    next_print = now + 0.25
                time.sleep(max(0.0, min(0.002, next_send - time.monotonic())))
            print(f"DONE sent={sent} invalid_telemetry_frames={decoder.invalid_frames}；"
                  "已停止发送，固件将在 150ms 超时后保持当前位置。", flush=True)
        return 0
    except OSError as exc:
        print(f"FAIL {exc}", file=sys.stderr)
    except KeyboardInterrupt:
        print("\nSTOP 已停止发送，固件将在 150ms 超时后保持当前位置。", file=sys.stderr)
        return 130
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
