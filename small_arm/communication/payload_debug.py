"""Large-arm payload tuning over UART7; never opens the small-arm CAN adapter."""
import argparse
import contextlib
import csv
import math
import sys
import time

from communication.daplink_serial import HorcoStream, select_port
from communication.payload import PayloadClient, FIELDS, GET, SET, FREE, HOLD, SAMPLE
from communication.protocol import FeedbackDecoder


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", help="auto-detect Horco CDC by default")
    p.add_argument("--payload", choices=("empty", "2kg"), default="empty")
    p.add_argument("--joint", type=int, choices=range(6), required=True, help="big-arm J0..J5; excludes gripper J6")
    p.add_argument("--enable", action="store_true", help="apply payload selection and tuning; otherwise read-only")
    p.add_argument("--free", action="store_true", help="selected joint uses gravity torque only; other joints hold position")
    p.add_argument("--duration", type=float, default=0, help="seconds, 0 until Ctrl+C")
    p.add_argument("--csv", help="write selected-joint telemetry to a new CSV file")
    for field in FIELDS:
        p.add_argument("--" + field.replace("_", "-"), type=float)
    p.add_argument("--direction", type=int, choices=(-1, 1))
    args = p.parse_args(argv)
    if not math.isfinite(args.duration) or args.duration < 0:
        p.error("duration must be finite and >=0")
    changed = any(getattr(args, f) is not None for f in (*FIELDS, "direction"))
    if (changed or args.free) and (not args.enable or args.payload != "2kg"):
        p.error("tuning/free requires --enable --payload 2kg")
    for field in FIELDS:
        value = getattr(args, field)
        if value is not None and (not math.isfinite(value) or value < 0 or (field == "deadband" and value == 0)):
            p.error(f"invalid {field}")
    return args


def main(argv=None):
    args = parse_args(argv)
    result = 0
    client = None
    free_attempted = False
    stream = None
    try:
        from serial.tools.list_ports import comports
        port = select_port(comports(), args.port)
        stream = HorcoStream(port, 115200)
        decoder = FeedbackDecoder()
        latest = [None, 0.0]
        def receive(data):
            now = time.monotonic()
            for msg in decoder.feed(data, now):
                latest[:] = msg, now
        client = PayloadClient(stream, args.payload, receive)
        if args.enable:
            client.select()
        reply = client.transact(GET, args.joint)
        values = list(reply["values"])
        direction = reply["direction"] if args.direction is None else args.direction
        for i, field in enumerate(FIELDS):
            if getattr(args, field) is not None:
                values[i] = getattr(args, field)
        if args.enable and args.payload == "2kg":
            reply = client.transact(SET, args.joint, values, direction)
        print(f"PAYLOAD {'APPLY' if args.enable else 'READ ONLY'} {args.payload} J{args.joint}: " +
              " ".join(f"{f}={v:g}" for f, v in zip(FIELDS, reply["values"])) +
              f" direction={reply['direction']:+d}", flush=True)
        deadline = time.monotonic() + 2.0
        while latest[0] is None and time.monotonic() < deadline:
            client.transact(SAMPLE, args.joint, timeout=.1)
            time.sleep(.02)
        if (latest[0] is None or latest[0].valid_mask != 0x3F or
                latest[0].feedback.state == "fault"):
            raise OSError("大臂六轴反馈尚未就绪，未开始自由调试")
        initial_boot = latest[0].boot_id
        print("自由补偿：仅选中轴撤掉位置Kp/Kd，其余关节保持；Ctrl+C恢复选中轴当前位置保持。" if args.free else
              "位置保持观察：所有关节继续原位置环，不主动移动目标；Ctrl+C退出。", flush=True)
        with contextlib.ExitStack() as stack:
            writer = None
            if args.csv:
                handle = stack.enter_context(open(args.csv, "x", newline="", encoding="utf-8-sig"))
                writer = csv.writer(handle)
                writer.writerow(("elapsed_s", "joint", "position_rad", "velocity_rad_s", "gravity_nm",
                                 "friction_nm", "feedforward_nm", "limit_nm"))
            start = time.monotonic()
            boot = initial_boot
            next_print = 0.0
            while not args.duration or time.monotonic() - start < args.duration:
                tick = time.monotonic()
                if args.free:
                    free_attempted = True
                    free_reply = client.transact(FREE, args.joint, timeout=.1)
                    if free_reply["debug_axis"] != args.joint:
                        raise OSError("自由补偿轴未确认")
                reply = client.transact(SAMPLE, args.joint, timeout=.1)
                now = time.monotonic()
                msg = latest[0]
                if msg is None or now - latest[1] > .5 or msg.valid_mask != 0x3F or msg.feedback.state == "fault":
                    raise OSError("大臂角度反馈中断/无效/故障，停止调试")
                if boot != msg.boot_id:
                    raise OSError("大臂重启，调试已停止")
                if reply["direction"] != 3:
                    raise OSError("当前不是mode3，调试程序不改变其他控制模式")
                if args.free and reply["debug_axis"] != args.joint:
                    raise OSError("自由补偿已退出")
                row = (now-start, args.joint, *reply["values"])
                if writer:
                    writer.writerow(row)
                if now >= next_print:
                    q, v, gravity, friction, out, limit = reply["values"]
                    print(f"J{args.joint} q={q:+.4f}rad v={v:+.4f}rad/s gravity={gravity:+.3f} "
                          f"friction={friction:+.3f} ff={out:+.3f} limit={limit:.3f}N.m "
                          f"{'[接近前馈限幅]' if abs(out) >= max(0, limit-.15) else ''}", flush=True)
                    next_print = now + .25
                time.sleep(max(0, .04 - (time.monotonic()-tick)))
    except KeyboardInterrupt:
        result = 130
    except (OSError, ValueError, RuntimeError, ImportError) as exc:
        print(f"PAYLOAD STOP: {exc}", file=sys.stderr)
        result = 2
    finally:
        if client is not None and free_attempted:
            try:
                client.transact(HOLD, args.joint, timeout=.1)
                print("已请求恢复位置保持；负载模式与调参值保留。", flush=True)
            except (OSError, ValueError) as exc:
                print(f"退出回执失败：{exc}；板端150ms调试超时恢复位置保持。", file=sys.stderr)
                result = 2
        if stream is not None:
            stream.close()
    return result


if __name__ == "__main__":
    raise SystemExit(main())
