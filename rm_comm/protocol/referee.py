"""RM2027 V1.0.0 referee UART framing and arm-relevant payloads."""

from dataclasses import dataclass
import math
import struct

SOF = 0xA5
HEADER_SIZE = 5
FRAME_OVERHEAD = 9
MAX_PAYLOAD = 300
ARM_FEEDBACK = 0x0310
ARM_COMMAND = 0x0311


def _reflected_crc(data, initial, polynomial):
    value = initial
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (polynomial if value & 1 else 0)
    return value


def crc8(data):
    return _reflected_crc(data, 0xFF, 0x8C)


def crc16(data):
    return _reflected_crc(data, 0xFFFF, 0x8408)


@dataclass(frozen=True)
class RefereeFrame:
    command_id: int
    sequence: int
    payload: bytes


def encode_frame(command_id, payload, sequence):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("referee payload exceeds 300 bytes")
    header = struct.pack("<BHB", SOF, len(payload), sequence)
    frame = header + bytes((crc8(header),)) + struct.pack("<H", command_id) + payload
    return frame + struct.pack("<H", crc16(frame))


def decode_frame(frame):
    if len(frame) < FRAME_OVERHEAD or frame[0] != SOF:
        raise ValueError("invalid referee header")
    size, sequence = struct.unpack_from("<HB", frame, 1)
    if size > MAX_PAYLOAD or len(frame) != size + FRAME_OVERHEAD:
        raise ValueError("invalid referee frame length")
    if crc8(frame[:4]) != frame[4] or crc16(frame[:-2]) != int.from_bytes(frame[-2:], "little"):
        raise ValueError("invalid referee CRC")
    return RefereeFrame(int.from_bytes(frame[5:7], "little"), sequence, bytes(frame[7:-2]))


# Field offsets and sizes from tables 1-6, 1-12 and 1-13.
_STATUS_MESSAGES = {
    0x0001: (struct.Struct("<BHQ"), ("mode", "remaining_s", "unix_time")),
    0x0201: (struct.Struct("<BB5HfB"), (
        "robot_id", "robot_level", "hp", "max_hp", "cooling_per_s",
        "heat_limit", "chassis_power_limit_w", "bullet_speed_limit", "power_outputs",
    )),
    0x0202: (struct.Struct("<8xHHH"), ("buffer_energy_j", "heat_17mm", "heat_42mm")),
}


def decode_status(frame):
    definition = _STATUS_MESSAGES.get(frame.command_id)
    if definition is None:
        return None
    layout, fields = definition
    if len(frame.payload) != layout.size:
        raise ValueError(f"unexpected payload length for 0x{frame.command_id:04X}")
    result = dict(zip(fields, layout.unpack(frame.payload)))
    if "bullet_speed_limit" in result and not math.isfinite(result["bullet_speed_limit"]):
        raise ValueError("nonfinite robot status field")
    if "mode" in result:
        mode = result.pop("mode")
        result.update(game_type=mode & 0xF, game_stage=mode >> 4)
    return result
