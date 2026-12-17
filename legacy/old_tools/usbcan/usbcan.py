#!/usr/bin/env python3
"""Damiao USB-CAN (USB2CAN) serial framing helpers.

Frame layout comes from the vendor's own document shipped with DM-Tools:
    USB转CAN/通讯协议/USB 转CAN 帧格式.xlsx
and the open-source C# example in the same folder.

TX (PC -> adapter):
    55 AA | total_len | cmd | times u32 | interval u32 | id_type | can_id u32 |
    frame_type | data_len | id_acc | data_acc | data[8] | crc8

RX (adapter -> PC), fixed 16 bytes:
    AA | cmd | (len:6 | ide:1 | rtr:1) | can_id u32 | data[8] | 55

cmd values: 0x00 heartbeat, 0x01 rx-fail, 0x11 rx-ok, 0x02 tx-fail,
            0x12 tx-ok, 0x03 baud-set-fail, 0x13 baud-set-ok, 0xEE error.
"""

from __future__ import annotations

import struct

TX_HEADER = bytes([0x55, 0xAA])
TX_CMD_FORWARD = 0x01
TX_CMD_RAW = 0x03

RX_HEADER = 0xAA
RX_TAIL = 0x55
RX_LEN = 16

CAN_CMD_RX_OK = 0x11
CAN_CMD_TX_OK = 0x12
CAN_CMD_BITRATE_OK = 0x13
CAN_CMD_ERROR = 0xEE

CAN_CMD_NAMES = {
    0x00: "heartbeat",
    0x01: "rx-fail",
    0x11: "rx-ok",
    0x02: "tx-fail",
    0x12: "tx-ok",
    0x03: "baud-set-fail",
    0x13: "baud-set-ok",
    0xEE: "error",
}

BITRATE_INDEX = {
    0: 1000000, 1: 800000, 2: 666000, 3: 500000, 4: 400000,
    5: 250000, 6: 200000, 7: 125000, 8: 100000, 9: 80000,
    10: 50000, 11: 40000, 12: 20000, 13: 10000, 14: 5000,
}


def crc8(data: bytes, init: int = 0) -> int:
    crc = init
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0x8C) if (crc & 1) else (crc >> 1)
    return crc & 0xFF


def build_tx(can_id: int, payload: bytes = b"", times: int = 1,
             interval_100us: int = 10, ext: bool = False,
             cmd: int = TX_CMD_FORWARD) -> bytes:
    """Build one PC -> adapter packet."""
    data_len = min(len(payload), 8)
    payload = payload[:8].ljust(8, b"\x00")
    body = struct.pack("<II", times, interval_100us)
    body += bytes([1 if ext else 0])
    body += struct.pack("<I", can_id & 0x1FFFFFFF)
    body += bytes([0])            # data frame (1 = remote)
    body += bytes([data_len])      # real DLC, not the padded length
    body += bytes([0, 0])         # id_acc, data_acc
    body += payload
    total_len = len(TX_HEADER) + 2 + len(body) + 1
    frame = TX_HEADER + bytes([total_len, cmd]) + body
    return frame + bytes([crc8(frame)])


def build_can_bitrate(index: int) -> bytes:
    """Set the adapter's CAN bitrate by index (0 = 1 Mbit/s)."""
    return bytes([0x55, 0x05, index & 0xFF, 0xAA, 0x55])


def parse_rx(buf: bytes, start: int = 0):
    """Parse one adapter -> PC frame.

    Returns (frame_or_None, next_index). When None is returned the caller
    should drop one byte and resynchronise.
    """
    if len(buf) - start < RX_LEN:
        return None, start
    if buf[start] != RX_HEADER or buf[start + RX_LEN - 1] != RX_TAIL:
        return None, start

    flags = buf[start + 2]
    return {
        "cmd": buf[start + 1],
        "len": flags & 0x3F,
        "ide": (flags >> 6) & 1,
        "rtr": (flags >> 7) & 1,
        "can_id": struct.unpack_from("<I", buf, start + 3)[0] & 0x1FFFFFFF,
        "data": bytes(buf[start + 7:start + 15]),
    }, start + RX_LEN


def encode_rx(cmd: int, can_id: int, data: bytes = b"", ext: bool = False,
              rtr: bool = False) -> bytes:
    """Build a synthetic adapter -> PC frame (tests and replay streams)."""
    data = data[:8].ljust(8, b"\x00")
    flags = (len(data) & 0x3F) | ((1 if ext else 0) << 6) | ((1 if rtr else 0) << 7)
    return (bytes([RX_HEADER, cmd, flags]) + struct.pack("<I", can_id & 0x1FFFFFFF)
            + data + bytes([RX_TAIL]))
