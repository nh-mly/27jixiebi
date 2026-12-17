#!/usr/bin/env python3
"""Unit tests for the DM4310 feedback decoder. No hardware needed.

The encoder below is the inverse of the firmware's uint_to_float mapping, so a
round trip checks the bit splitting (position 16-bit, velocity/torque 12-bit
sharing byte 4) against the real frame layout.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "can"))

from dm4310 import P_MAX, P_MIN, T_MAX, T_MIN, V_MAX, V_MIN, decode  # noqa: E402


def encode(can_id: int, pos: float, vel: float, tor: float,
           state: int = 0, tmos: int = 30, tcoil: int = 35) -> tuple[int, bytes]:
    p_int = round((pos - P_MIN) / (P_MAX - P_MIN) * 65535)
    v_int = round((vel - V_MIN) / (V_MAX - V_MIN) * 4095)
    t_int = round((tor - T_MIN) / (T_MAX - T_MIN) * 4095)
    p_int = max(0, min(65535, p_int))
    v_int = max(0, min(4095, v_int))
    t_int = max(0, min(4095, t_int))
    data = bytes([
        ((state & 0x0F) << 4) | (can_id & 0x0F),
        (p_int >> 8) & 0xFF, p_int & 0xFF,
        (v_int >> 4) & 0xFF,
        ((v_int & 0x0F) << 4) | ((t_int >> 8) & 0x0F),
        t_int & 0xFF,
        tmos, tcoil,
    ])
    return can_id, data


def test_round_trip() -> bool:
    cases = [
        (0x11, 0.0, 0.0, 0.0),
        (0x12, 1.2345, -2.5, 0.75),
        (0x13, -6.0, 12.0, -3.25),
        (0x16, 12.4, -29.0, 9.9),
    ]
    for can_id, pos, vel, tor in cases:
        can_id, data = encode(can_id, pos, vel, tor)
        fb = decode(can_id, data)
        assert fb is not None, can_id
        assert fb.motor == (can_id & 0x0F) - 1
        # one LSB of the 16-bit position field is 25/65535 rad
        assert abs(fb.pos - pos) < 25.0 / 65535, (pos, fb.pos)
        assert abs(fb.vel - vel) < 60.0 / 4095, (vel, fb.vel)
        assert abs(fb.tor - tor) < 20.0 / 4095, (tor, fb.tor)
    print("PASS: position/velocity/torque round trip")
    return True


def test_shared_byte() -> bool:
    """Velocity high nibble and torque high nibble both live in byte 4."""
    can_id, data = encode(0x11, 0.0, 30.0, -10.0)
    fb = decode(can_id, data)
    assert fb is not None
    assert abs(fb.vel - 30.0) < 60.0 / 4095, fb.vel
    assert abs(fb.tor - (-10.0)) < 20.0 / 4095, fb.tor
    print("PASS: velocity/torque nibble sharing")
    return True


def test_state_and_temperature() -> bool:
    can_id, data = encode(0x14, 0.5, 1.0, 0.2, state=8, tmos=41, tcoil=53)
    fb = decode(can_id, data)
    assert fb is not None
    assert fb.state == 8, fb.state
    assert fb.motor == 3, fb.motor
    assert (fb.tmos, fb.tcoil) == (41, 53)
    print("PASS: state nibble and temperatures")
    return True


def test_rejects_other_frames() -> bool:
    assert decode(0x11, b"\x00" * 7) is None           # too short
    assert decode(0x07, b"\x00" * 8) is None           # id out of 0x11..0x16
    assert decode(0x21, b"\x00" * 8) is None           # low nibble 1 but not a feedback id
    print("PASS: rejects short and unrelated frames")
    return True


def main() -> int:
    results = [test_round_trip(), test_shared_byte(), test_state_and_temperature(),
               test_rejects_other_frames()]
    return 0 if all(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
