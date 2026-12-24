"""UART7 payload selection and per-joint tuning; one stream owner, no CAN access."""
import math
import struct
import time

from communication.crc import crc8, crc16

PROFILES = {"empty": 0, "2kg": 1}
FIELDS = ("scale", "limit", "damping", "friction_c", "friction_v", "deadband")
GET, SELECT, SET, FREE, HOLD, SAMPLE, SWITCH = range(7)


def frame(sequence, operation, profile, joint=0, values=(0,)*6, direction=1):
    if profile not in PROFILES or not 0 <= joint < 6 or operation not in range(7):
        raise ValueError("invalid payload operation/profile/joint")
    if len(values) != 6 or not all(math.isfinite(v) for v in values) or direction not in (-1, 1):
        raise ValueError("invalid payload values/direction")
    if operation == SET and (any(v < 0 for v in values) or values[-1] <= 0):
        raise ValueError("tuning values must be nonnegative and deadband > 0")
    header = b"\xa5\x1e\x00" + bytes([sequence & 255])
    header += bytes([crc8(header)])
    body = header + b"\x03\x03" + struct.pack("<6f6B", *values, operation,
            PROFILES[profile], joint, direction & 255, 0, 0xB2)
    return body + crc16(body).to_bytes(2, "little")


class ReplyDecoder:
    def __init__(self):
        self.pending = bytearray()

    def feed(self, data):
        self.pending.extend(data)
        replies = []
        while self.pending:
            start = self.pending.find(b"\xa5\x1e\x00")
            if start < 0:
                self.pending[:] = self.pending[-2:]
                break
            del self.pending[:start]
            if len(self.pending) < 39:
                break
            p = bytes(self.pending[:39])
            if (p[4] != crc8(p[:4]) or p[5:7] != b"\x04\x03" or
                    int.from_bytes(p[-2:], "little") != crc16(p[:-2])):
                del self.pending[0]
                continue
            del self.pending[:39]
            v = struct.unpack_from("<6f6B", p, 7)
            if v[-1] not in (0xB2, 0xB3) or not all(math.isfinite(x) for x in v[:6]):
                continue
            replies.append(dict(seq=p[3], values=v[:6], status=v[6], profile=v[7],
                                joint=v[8], direction=-1 if v[9] == 255 else v[9],
                                debug_axis=v[10], sample=v[11] == 0xB3))
        return replies


class PayloadClient:
    def __init__(self, stream, profile="empty", receive=None):
        if profile not in PROFILES:
            raise ValueError("payload must be empty or 2kg")
        self.stream, self.profile, self.receive = stream, profile, receive
        self.sequence = 0
        self.decoder = ReplyDecoder()

    def transact(self, operation, joint=0, values=(0,)*6, direction=1, timeout=1.0):
        self.sequence = (self.sequence + 1) & 255
        packet = frame(self.sequence, operation, self.profile, joint, values, direction)
        if self.stream.write(packet) != len(packet):
            raise OSError("负载设置帧写入不完整")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            data = self.stream.read_available()
            if self.receive:
                self.receive(data)
            for reply in self.decoder.feed(data):
                if reply["seq"] != self.sequence or reply["joint"] != joint:
                    continue
                if reply["status"]:
                    reason = {1: "参数非法或空载模式不允许修改负载参数", 2: "正在跟随/自由调试，或大臂尚未就绪", 3: "板端负载模式不匹配"}
                    raise OSError(f"负载命令被拒绝：{reason.get(reply['status'], reply['status'])}")
                if reply["profile"] != PROFILES[self.profile]:
                    raise OSError("负载回执模式不匹配")
                return reply
            time.sleep(.002)
        raise OSError("未收到负载功能回执；请确认双向通信和新版大臂固件，未开始跟随")

    def select(self):
        return self.transact(SELECT)
