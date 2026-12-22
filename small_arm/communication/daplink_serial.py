"""Horco CDC stream and a release-only H723 UART7 bench check."""
import argparse
import json
from pathlib import Path
from contextlib import closing
import math
import secrets
import statistics
import struct
import sys
import time

from communication.daplink_transport import DaplinkTransport
from communication.messages.joint_command import JointCommand
from communication.messages.joint_state import ZERO_RAD
from communication.protocol import FRAME_SIZE, FeedbackDecoder
from communication.crc import crc8, crc16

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


def check_echo(stream, duration, *, clock=time.monotonic, sleep=time.sleep):
    """UART7 echo firmware: board sends heartbeat while idle and echoes every byte."""
    nonce = secrets.token_bytes(8)
    start = clock()
    received = bytearray()
    beats_seen = 0
    last_beat = None
    last_send = None
    sent = echoed = 0
    pending = None
    delays = []
    while clock() - start < duration:
        chunk = stream.read_available()
        if chunk:
            received.extend(chunk)
            if len(received) > 65536:
                del received[:-32768]
            beats = received.count(b"ECHO_OK")
            if beats > beats_seen:
                beats_seen = beats
                last_beat = clock()
        else:
            sleep(.002)
        if pending is not None:
            packet, written_at = pending
            if packet in received:
                delays.append(1000 * (clock() - written_at))
                pending = None
                echoed += 1
            elif clock() - written_at >= .3:
                pending = None
        if (pending is None and clock() - start < duration - .15
                and (last_send is None or clock() - last_send >= .5)):
            seq = sent + 1
            packet = (b"E7\x01" + nonce + seq.to_bytes(4, "little")
                      + bytes(range(64)) + b"\x80\xff")
            if stream.write(packet) != len(packet):
                raise OSError("回显测试帧写入不完整")
            pending = (packet, clock())
            last_send = clock()
            sent += 1
    print(f"echo rx={len(received)} bytes  heartbeat={beats_seen}  sent={sent}  echoed={echoed}")
    if not beats_seen:
        raise OSError("未收到 UART7 心跳（板端→PC 不通）。检查是否烧录 uart7_echo_test.hex 并复位，"
                      "从机 RX 是否接 PE8 (UART7_TX)，是否共地，以及 UART7 是否为 3.3V TTL。")
    if not echoed:
        raise OSError("收到心跳但未收到回显（PC→板端不通）。检查从机 TX 是否接 PE7 (UART7_RX)，"
                      "串口是否被其他程序占用。")
    print(f"ECHO ms  min={min(delays):.1f}  median={statistics.median(delays):.1f}  max={max(delays):.1f}")
    if echoed < 3 or sent != echoed or last_beat is None or clock() - last_beat >= 1.0:
        raise OSError("有效回显不足、存在超时或末尾通信已中断。")
    print("PASS UART7 串口回显测试通过。")
    return echoed


def show_angles(stream, duration, *, clock=time.monotonic, sleep=time.sleep):
    """Read-only joint telemetry from the manipulator firmware. Never transmits."""
    decoder = FeedbackDecoder()
    start = clock()
    last_print = -math.inf
    last_seen = start
    frames = 0
    last = None
    print("大臂角度：J0～J5对应CAN0～CAN5；J6为夹爪，当前协议未回传其角度。", flush=True)
    while clock() - start < duration:
        chunk = stream.read_available()
        if not chunk:
            sleep(.002)
            continue
        now = clock()
        for msg in decoder.feed(chunk, now):
            frames += 1
            last = msg
            last_seen = now
            if now - last_print >= 0.2:
                angles = msg.feedback.actual_rad
                values = " ".join(
                    (f"J{i}={angles[i]:+.4f}rad({math.degrees(angles[i]):+.1f}deg)"
                     if msg.valid_mask & (1 << i) else f"J{i}=无效")
                    for i in range(6))
                print(f"[{now - start:6.2f}s] state={msg.feedback.state} "
                      f"fault={msg.feedback.fault_code} valid=0x{msg.valid_mask:02X} "
                      f"ticket={msg.ticket} {values}", flush=True)
                last_print = now
    if not frames:
        raise OSError("未收到下位机关节角帧。确认已烧录带遥测的正式固件（UART7 115200），"
                      "并退出调试/烧录/串口助手。")
    print(f"angles frames={frames} invalid={decoder.invalid_frames} "
          f"last_state={last.feedback.state} valid=0x{last.valid_mask:02X} "
          f"rate={frames / max(clock() - start, 1e-6):.1f}Hz")
    if frames < 3 or clock() - last_seen >= .25:
        raise OSError("关节角遥测帧不足或已中断。")
    if last.valid_mask == 0x3F and last.feedback.state != "fault":
        print("PASS 大臂J0～J5角度有效（只读，未发送任何控制帧）。")
    else:
        print("注意：已收到遥测报文，但末帧角度无效或处于故障状态，不能据此判断电机位置。")
    return frames


def frame_0302(seq, joints, buttons=(0, 0, 0, 0, 0, 0)):
    """Build a 39-byte 0x0302 custom-controller frame (CRC8/CRC16 match crc_ref.c)."""
    if len(joints) != 6 or len(buttons) != 6:
        raise ValueError("0x0302 requires six joints and six buttons")
    payload = struct.pack("<6f6B", *joints, *buttons)
    head = bytes([0xA5]) + struct.pack("<H", 30) + bytes([seq & 0xFF])
    head += bytes([crc8(head)])
    body = head + struct.pack("<H", 0x0302) + payload
    return body + struct.pack("<H", crc16(body))


def cmdtest(stream, duration, *, clock=time.monotonic, sleep=time.sleep):
    """Route B receive test: send 0x0302 frames and expect CMD7_OK acks from UART7."""
    start = clock()
    next_send = start
    sent_seqs = {}
    acks = {}
    data = bytearray()
    last_ack = None
    count = 0
    while clock() - start < duration:
        now = clock()
        chunk = stream.read_available()
        if chunk:
            data.extend(chunk)
            while True:
                i = data.find(b"CMD7_OK seq=")
                if i < 0:
                    if len(data) > 64:
                        del data[:-64]
                    break
                j = data.find(b"\r\n", i)
                if j < 0:
                    if len(data) > 4096:
                        del data[:]
                    break
                line = bytes(data[i:j]).decode("ascii", "ignore")
                del data[:j + 2]
                try:
                    fields = dict(part.split("=", 1) for part in line.split()[1:])
                    seq = int(fields["seq"]) & 0xFF
                    acks[seq] = int(fields.get("count", "0"))
                    last_ack = clock()
                except (KeyError, ValueError):
                    pass
        if now >= next_send and clock() - start < duration - .15:
            count += 1
            seq = count & 0xFF
            packet = frame_0302(seq, (0.0,) * 6, (0,) * 6)
            if stream.write(packet) != len(packet):
                raise OSError("0x0302 测试帧写入不完整")
            sent_seqs[seq] = clock()
            next_send = now + .5
        sleep(.002)
    matched = sum(1 for seq in sent_seqs if seq in acks)
    print(f"cmd0302 sent={len(sent_seqs)} matched={matched} ack={len(acks)}")
    if not sent_seqs:
        raise OSError("没有发送任何 0x0302 帧。")
    if not acks:
        raise OSError("未收到 0x0302 接收回执 CMD7_OK。检查是否烧录路线B固件、UART7 RX 是否接 PE7、"
                      "无线 DAP 是否正常以及调试是否退出。")
    if matched < 3 or matched != len(sent_seqs) or last_ack is None or clock() - last_ack >= 1.0:
        raise OSError("0x0302 回执不足、存在丢帧或末尾中断。")
    print("PASS UART7 0x0302 接收测试通过（仅解析帧，未驱动电机）。")
    return matched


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
                raise OSError("反馈与独立 UART7 测试固件不符，已停止。")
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
        raise OSError("未收到有效测试帧。检查测试固件、配对、波特率和 PE8 → 从机 RX。")
    if not delays:
        raise OSError("只收到板端反馈。检查从机 TX → PE7 和无线回传。")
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
    mode.add_argument("--echo", action="store_true", help="UART7 echo test firmware: check heartbeat and byte echo")
    mode.add_argument("--angles", action="store_true", help="read-only: decode joint-angle telemetry from the manipulator firmware")
    mode.add_argument("--cmdtest", action="store_true", help="route B: send 0x0302 frames and verify UART7 receive-only ack")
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
        if args.loopback:
            label, action = "从机 TX-RX 回环，仅限从机与主控断开时", loopback
        elif args.echo:
            label, action = "UART7 回显测试，仅用于 uart7_echo_test 固件", check_echo
        elif args.angles:
            label, action = "关节角只读遥测（正式固件 UART7，不发送控制帧）", show_angles
        elif args.cmdtest:
            label, action = "0x0302 UART7 接收测试（仅验证收帧，不驱动电机）", cmdtest
        else:
            label, action = "UART7 自检，仅应答测试帧", check_link
        baud = int(defaults["baud"])
        print(f"{port} {baud} 8N1 | {label} | {args.duration:g}s", flush=True)
        with closing(HorcoStream(port, baud)) as stream:
            action(stream, args.duration)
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
