#!/usr/bin/env python3
"""Generate a synthetic CtrBoard telemetry stream for offline testing.

The CRC implementations here are written independently from the C ones
(reflected polynomial arithmetic) so that a bug in one side does not hide
itself in the other.

Frame types produced:
  - 58-byte gravity capture frames (A5 5A | seq | tick | q[6] | tau[6] | CRC16)
  - 39-byte 0x0302 angle frames  (A5 | len | seq | CRC8 | cmd | 6 floats | CRC16)
  - 8-byte J0 torque frames      (A5 5A | torque | CRC16)
  - stray garbage bytes, to exercise resynchronisation
"""

from __future__ import annotations

import argparse
import math
import struct
from pathlib import Path

CRC8_POLY = 0x8C  # reflected form of 0x31 (x8 + x5 + x4 + 1)
CRC16_POLY = 0x8408  # reflected form of 0x1021


def crc8(data: bytes) -> int:
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ CRC8_POLY
            else:
                crc >>= 1
    return crc & 0xFF


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ CRC16_POLY
            else:
                crc >>= 1
    return crc & 0xFFFF


def capture_frame(seq: int, tick: int, q, tau) -> bytes:
    body = b"\xA5\x5A" + struct.pack("<H", seq)
    body += struct.pack("<I", tick)
    body += struct.pack("<6f", *q)
    body += struct.pack("<6f", *tau)
    return body + struct.pack("<H", crc16(body))


def angle_frame(seq: int, enc) -> bytes:
    payload = struct.pack("<6f", *enc) + b"\x00" * 6  # 24 bytes of angles + 6 spare
    header = struct.pack("<BHB", 0xA5, len(payload), seq)
    header += bytes([crc8(header)])
    body = header + struct.pack("<H", 0x0302) + payload
    return body + struct.pack("<H", crc16(body))


def j0_frame(torque: float) -> bytes:
    body = b"\xA5\x5A" + struct.pack("<f", torque)
    return body + struct.pack("<H", crc16(body))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("tests/sample_frames.bin"))
    parser.add_argument("--count", type=int, default=12, help="frames per type")
    parser.add_argument("--seed", type=int, default=20261126)
    args = parser.parse_args()

    rng = __import__("random").Random(args.seed)
    chunks: list[bytes] = []

    chunks.append(b"\x00\x11\x22\xA5\x00")  # garbage that contains a stray 0xA5

    for index in range(args.count):
        q = [round(rng.uniform(-1.2, 1.2), 4) for _ in range(6)]
        tau = [round(rng.uniform(-1.0, 1.0), 3) for _ in range(6)]
        chunks.append(capture_frame(index, 100 * index, q, tau))
        chunks.append(angle_frame(index, q))
        chunks.append(j0_frame(round(rng.uniform(-0.5, 0.5), 3)))

    chunks.append(b"\xde\xad\xbe\xef")
    data = b"".join(chunks)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(data)
    print(f"wrote {len(data)} bytes to {args.out}")
    print(f"frame types: {args.count} capture + {args.count} 0x0302 + {args.count} J0")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
