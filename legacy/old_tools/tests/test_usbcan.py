#!/usr/bin/env python3
"""Tests for the USB2CAN framing and the read_usbcan reader. No hardware.

A synthetic adapter stream is built (six motor feedback frames plus noise) and
fed to the reader through --replay, so the whole path is exercised offline:
framing -> CAN id/data -> DM4310 decode -> printed angle.
"""

from __future__ import annotations

import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
USBCAN = REPO / "legacy" / "usbcan"
sys.path.insert(0, str(USBCAN))
sys.path.insert(0, str(REPO / "can"))     # dm4310 lives with the active tools

from dm4310 import P_MAX, P_MIN, T_MAX, T_MIN, V_MAX, V_MIN  # noqa: E402
from usbcan import build_tx, encode_rx, parse_rx  # noqa: E402

READER = USBCAN / "read_usbcan.py"


def payload(pos: float, vel: float, tor: float, state: int = 0,
            tmos: int = 30, tcoil: int = 35) -> bytes:
    p_int = max(0, min(65535, round((pos - P_MIN) / (P_MAX - P_MIN) * 65535)))
    v_int = max(0, min(4095, round((vel - V_MIN) / (V_MAX - V_MIN) * 4095)))
    t_int = max(0, min(4095, round((tor - T_MIN) / (T_MAX - T_MIN) * 4095)))
    return bytes([
        ((state & 0x0F) << 4) | 0,
        (p_int >> 8) & 0xFF, p_int & 0xFF,
        (v_int >> 4) & 0xFF,
        ((v_int & 0x0F) << 4) | ((t_int >> 8) & 0x0F),
        t_int & 0xFF, tmos, tcoil,
    ])


def test_tx_layout() -> bool:
    frame = build_tx(0x11, bytes(range(8)))
    assert frame[0] == 0x55 and frame[1] == 0xAA, frame[:2]
    assert frame[2] == 30, frame[2]                 # total length byte
    assert frame[3] == 0x01                         # forward command
    assert frame[13:17] == b"\x11\x00\x00\x00", frame[13:17]  # CAN id LE
    assert frame[18] == 8, frame[18]                # DLC
    print("PASS: TX layout matches the vendor document")
    return True


def test_rx_round_trip() -> bool:
    raw = encode_rx(0x11, 0x13, b"\x01\x02\x03\x04\x05\x06\x07\x08")
    frame, nxt = parse_rx(raw, 0)
    assert frame is not None and nxt == 16
    assert frame["cmd"] == 0x11 and frame["can_id"] == 0x13 and frame["len"] == 8
    assert frame["data"][:8] == b"\x01\x02\x03\x04\x05\x06\x07\x08"
    print("PASS: RX frame round trip")
    return True


def test_resync() -> bool:
    """A frame preceded by noise must still be found at its real offset."""
    good = encode_rx(0x11, 0x11, payload(0.5, 0.0, 0.0))
    stream = b"\x00\x11\xAA\x22" + good
    frame, nxt = parse_rx(stream, 4)
    if frame is None or nxt != 20:
        print("FAIL: frame not found at offset 4")
        return False
    print("PASS: frame parsed at its real offset")
    return True


def test_reader_replay() -> bool:
    expected = {0x11: 0.25, 0x12: -0.50, 0x13: 1.00, 0x14: -1.25, 0x15: 0.75, 0x16: -0.10}
    stream = bytearray()
    stream += encode_rx(0x12, 0x7FF, b"")                  # tx-ok noise
    stream += b"\xde\xad"                                   # junk
    for can_id, pos in expected.items():
        stream += encode_rx(0x11, can_id, payload(pos, 0.1, 0.02))
    stream += encode_rx(0x00, 0x000, b"")                   # heartbeat

    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "capture.bin"
        path.write_bytes(bytes(stream))
        result = subprocess.run(
            [sys.executable, str(READER), "--replay", str(path), "--all", "--rate", "1000"],
            capture_output=True, text=True)
        if result.returncode != 0:
            print("FAIL: reader exited", result.returncode, result.stderr)
            return False
        for can_id, pos in expected.items():
            motor = can_id - 0x11
            marker = f"motor[{motor}]"
            if marker not in result.stdout:
                print("FAIL: no output for", marker)
                print(result.stdout)
                return False
            # find the printed position for this motor and compare
            for line in result.stdout.splitlines():
                if marker in line and "pos=" in line:
                    value = float(line.split("pos=")[1].split()[0])
                    if abs(value - pos) > 0.001:
                        print(f"FAIL: motor[{motor}] pos {value} != {pos}")
                        return False
    print("PASS: reader decodes all six motors from a replayed stream")
    return True


def main() -> int:
    results = [test_tx_layout(), test_rx_round_trip(), test_resync(),
               test_reader_replay()]
    return 0 if all(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
