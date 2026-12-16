"""Horco CDC stream and a release-only H723 UART8 bench check."""
import argparse
import json
from pathlib import Path
from contextlib import closing
import math
import secrets
import statistics
import sys
import time

from communication.daplink_transport import DaplinkTransport
from communication.messages.joint_command import JointCommand
from communication.messages.joint_state import ZERO_RAD
from communication.protocol import FRAME_SIZE
from communication.crc import crc16

HORCO = (0xFAED, 0x4873)
TEST_ANGLES = (0.125, -0.25, 0.375, -0.5, 0.625, -0.75)


def select_port(ports, requested=None):
    candidates = [p.device for p in ports if (p.vid, p.pid) == HORCO
                  and (not requested or p.device.casefold() == requested.casefold())]
    if len(candidates) != 1:
        raise OSError(f"需要唯一的 Horco CDC (FAED:4873)，匹配结果 {candidates}。请用 --list 检查端口。")
    return candidates[0]


class HorcoStream:
    def __init__(self, port, baud=115200):
        import serial

        self.port = serial.Serial(port=None, baudrate=baud, timeout=0, write_timeout=0.1)
        self.port.dtr = self.port.rts = False
        self.port.port = port
        self.port.open()

    def read_available(self):
        return self.port.read(min(4096, self.port.in_waiting))

    def write(self, data):
        return self.port.write(data)

    def close(self):
        self.port.close()


def loopback(stream, duration, *, clock=time.monotonic, sleep=time.sleep):
    """Only with the slave disconnected from the MCU and its TTL TX wired to RX."""
    nonce = secrets.token_bytes(8)
    sent = 0
    delays = []
    end = clock() + duration
    while clock() + .25 <= end:
        start = clock()
        sent += 1
        body = b"LB" + nonce + sent.to_bytes(4, "little") + bytes(range(56)) + b"\x80\xff"
        packet = body + crc16(body).to_bytes(2, "little")
        if len(packet) != FRAME_SIZE or stream.write(packet) != FRAME_SIZE:
            raise OSError("回环帧写入不完整")
        pending = b""
        while clock() - start < .25:
            pending = (pending + stream.read_available())[-4096:]
            if packet in pending:
                delays.append(1000 * (clock() - start))
                break
            sleep(.002)
        sleep(max(0, .05 - (clock() - start)))
    print(f"loopback sent={sent}  matched={len(delays)}  timeout={sent-len(delays)}")
    if len(delays) < 3:
        raise OSError("回环有效帧不足，请核对从机电源、配对及 TX/RX 短接。")
    print(f"RTT ms  min={min(delays):.1f}  median={statistics.median(delays):.1f}  max={max(delays):.1f}")
    if sent != len(delays):
        raise OSError("存在未按时完整返回的帧。")
    print("PASS 74 字节回环测试通过。")
    return sent


def check_link(stream, duration, *, clock=time.monotonic, sleep=time.sleep):
    """Answer at most once per received batch. Never request a motor target."""
    link = DaplinkTransport(stream.write, clock=clock)
    start = clock()
    count = sent = gaps = received_bytes = 0
    previous = None
    pending = {}
    delays = []
    last_ack = None
    while clock() - start < duration:
        chunk = stream.read_available()
        if not chunk:
            sleep(.002)
            continue
        received_bytes += len(chunk)
        replies = link.feed(chunk)
        for msg in replies:
            if (msg.feedback.actual_rad != TEST_ANGLES or msg.valid_mask != 0x3f
                    or msg.feedback.state not in ("wait_release", "ready", "expired")):
                raise OSError("反馈与独立 UART8 测试固件不符，已停止。")
            if previous:
                if msg.boot_id != previous.boot_id:
                    raise OSError("测试期间主控重启，请检查供电。")
                gaps += ((msg.ticket - previous.ticket) & 0xffffffff) - 1
            previous = msg
            count += 1
            if msg.session_id == link.session_id and msg.feedback.state == "ready":
                when = pending.pop(msg.acknowledged, None)
                if when is not None:
                    last_ack = clock()
                    delays.append((last_ack - when) * 1000)
        if replies and clock() - start < duration - .1:
            seq = sent + 1
            now = clock()
            if not link.send(JointCommand(seq, None, ZERO_RAD, 0, False)):
                raise OSError(link.failure)
            pending[seq] = now
            sent += 1
    # All writes above are releases. Do not append an unmeasured frame after the test.
    print(f"RX={received_bytes} bytes  feedback={count}  gaps={gaps}  "
          f"invalid={link.decoder.invalid_frames}  sent={sent}  ACK={len(delays)}")
    if not count:
        raise OSError("未收到有效测试帧。检查测试固件、配对、波特率和 PE1 → 从机 RX。")
    if not delays:
        raise OSError("只收到板端反馈。检查从机 TX → PE0 和无线回传。")
    print(f"ACK ms  min={min(delays):.1f}  median={statistics.median(delays):.1f}  max={max(delays):.1f}")
    if len(delays) < 3 or clock() - last_ack >= .25:
        raise OSError("有效回执不足或末尾通信已中断。")
    print("PASS 双向通信已确认，未发送运动目标。")
    return len(delays)


def main(argv=None):
    defaults = json.loads((Path(__file__).resolve().parents[1] / "config/daplink.yaml").read_text(encoding="utf-8-sig"))
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--list", action="store_true", help="list serial devices without opening them")
    mode.add_argument("--loopback", action="store_true", help="slave TTL TX-RX jumper ONLY, disconnect MCU first")
    parser.add_argument("--port", default=defaults["port"], help="default: the only Horco CDC port")
    parser.add_argument("--duration", type=float, default=defaults["duration"])
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration) or not 1 <= args.duration <= 300:
        parser.error("--duration must be 1..300 seconds")
    try:
        from serial.tools.list_ports import comports
        ports = comports()
        if args.list:
            for p in ports:
                print(p.device, "Horco CDC" if (p.vid, p.pid) == HORCO else p.description)
            return 0
        port = select_port(ports, args.port)
        label = "从机 TX-RX 回环，仅限从机与主控断开时" if args.loopback else "UART8 自检，仅应答测试帧"
        baud = int(defaults["baud"])
        print(f"{port} {baud} 8N1 | {label} | {args.duration:g}s", flush=True)
        with closing(HorcoStream(port, baud)) as stream:
            (loopback if args.loopback else check_link)(stream, args.duration)
        return 0
    except ImportError:
        print("请安装 pyserial==3.5", file=sys.stderr)
    except (OSError, ValueError) as exc:
        print(f"FAIL {exc}", file=sys.stderr)
    except KeyboardInterrupt:
        return 130
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
