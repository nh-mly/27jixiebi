#!/usr/bin/env python3
"""Probe the Damiao USB-CAN adapter with the documented USB2CAN framing.

Kept as a small diagnostic companion to read_usbcan.py:
  --self-test   parse the vendor's own example frames, no hardware
  (default)     listen passively for a few seconds
  --probe       set CAN bitrate to 1 Mbit/s and send one harmless frame
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from usbcan import (  # noqa: E402
    BITRATE_INDEX, CAN_CMD_NAMES, build_can_bitrate, build_tx, parse_rx,
)

VENDOR_EXAMPLE = bytes.fromhex(
    "AA 11 08 00 00 00 00 00 01 02 03 04 05 06 07 55")


def self_test() -> int:
    frame, nxt = parse_rx(VENDOR_EXAMPLE, 0)
    if frame is None or nxt != len(VENDOR_EXAMPLE):
        print("FAIL: vendor example frame not parsed")
        return 1
    print(f"PASS: vendor example -> cmd=0x{frame['cmd']:02X} "
          f"id=0x{frame['can_id']:03X} len={frame['len']}")

    tx = build_tx(0x01, bytes(8))
    print(f"TX sample ({len(tx)}B): " + " ".join(f"{b:02X}" for b in tx))
    if tx[2] != 30:
        print(f"FAIL: length byte {tx[2]}, expected 30")
        return 1
    print("PASS: TX length byte is 30 (0x1E), same as the vendor example")
    return 0


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="Damiao USB-CAN probe")
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--baud", type=int, default=921600)
    p.add_argument("--duration", type=float, default=5.0)
    p.add_argument("--probe", action="store_true")
    p.add_argument("--bitrate-index", type=int, default=0)
    p.add_argument("--can-id", type=lambda s: int(s, 0), default=0x7FF)
    p.add_argument("--self-test", action="store_true")
    args = p.parse_args(argv)

    if args.self_test:
        return self_test()

    try:
        import serial
    except ImportError:
        print("pyserial missing:  pip install pyserial", file=sys.stderr)
        return 2

    try:
        port = serial.Serial(args.port, args.baud, timeout=0.1, write_timeout=1)
    except Exception as exc:
        print(f"cannot open {args.port}: {exc}", file=sys.stderr)
        print("hint: sudo systemctl stop ModemManager", file=sys.stderr)
        return 2

    print(f"opened {args.port} @ {args.baud} 8N1")
    if args.probe:
        cmd = build_can_bitrate(args.bitrate_index)
        port.write(cmd)
        print(f"bitrate-set index={args.bitrate_index} "
              f"({BITRATE_INDEX.get(args.bitrate_index, '?')} bps): "
              + " ".join(f"{b:02X}" for b in cmd))
        time.sleep(0.5)
        frame = build_tx(args.can_id, b"")
        port.write(frame)
        print(f"probe frame id=0x{args.can_id:03X} dlc=0: "
              + " ".join(f"{b:02X}" for b in frame))
    else:
        print("passive: sending nothing")

    buf = bytearray()
    count = 0
    deadline = time.monotonic() + args.duration
    while time.monotonic() < deadline:
        chunk = port.read(4096)
        if not chunk:
            continue
        buf.extend(chunk)
        while True:
            frame, nxt = parse_rx(buf, 0)
            if frame is None:
                break
            count += 1
            name = CAN_CMD_NAMES.get(frame["cmd"], f"0x{frame['cmd']:02X}")
            data = frame["data"][:frame["len"]]
            print(f"RX {name:12s} id=0x{frame['can_id']:03X} dlc={frame['len']} "
                  + " ".join(f"{b:02X}" for b in data))
            del buf[:nxt]

    port.close()
    print(f"\n--- summary ---\nparsed {count} frames, {len(buf)} leftover bytes")
    if count == 0 and buf:
        print("raw bytes (first 64): " + " ".join(f"{b:02X}" for b in buf[:64]))
        print("-> streaming, but not USB2CAN framing")
    elif count == 0:
        print("-> nothing received")
    return 0 if count else 3


if __name__ == "__main__":
    raise SystemExit(main())
