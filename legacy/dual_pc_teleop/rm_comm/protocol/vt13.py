"""VT03/VT13 21-byte remote-control frame from the transmitter UART."""

from binascii import crc_hqx
from dataclasses import dataclass
import struct

HEADER = b"\xA9\x53"
FRAME_SIZE = 21


@dataclass(frozen=True)
class RemoteInput:
    right_x: int
    right_y: int
    left_y: int
    left_x: int
    switch: int
    pause: bool
    left_key: bool
    right_key: bool
    dial: int
    trigger: bool
    mouse_x: int
    mouse_y: int
    mouse_z: int
    mouse_left: bool
    mouse_right: bool
    mouse_middle: bool
    keyboard: int


def decode_frame(frame, *, crc_byte_order="little"):
    if len(frame) != FRAME_SIZE or frame[:2] != HEADER:
        raise ValueError("invalid VT13 header or frame length")
    if crc_hqx(frame[:19], 0xFFFF) != int.from_bytes(frame[19:], crc_byte_order):
        raise ValueError("invalid VT13 CCITT-FALSE CRC")

    word = int.from_bytes(frame[:10], "little")
    channels = tuple((word >> offset) & 0x7FF for offset in (16, 27, 38, 49, 65))
    switch = (word >> 60) & 3
    mx, my, mz = struct.unpack_from("<hhh", frame, 10)
    buttons = tuple((frame[16] >> offset) & 3 for offset in (0, 2, 4))
    if switch > 2 or any(value not in range(364, 1685) for value in channels) or max(buttons) > 1:
        raise ValueError("VT13 field outside its documented range")

    rx, ry, ly, lx, dial = channels
    return RemoteInput(
        rx, ry, ly, lx, switch, bool(word & (1 << 62)), bool(word & (1 << 63)),
        bool(word & (1 << 64)), dial, bool(word & (1 << 76)), mx, my, mz,
        *(bool(button) for button in buttons), int.from_bytes(frame[17:19], "little"),
    )
