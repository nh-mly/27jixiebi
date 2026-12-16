#!/usr/bin/env python3
"""DM4310 feedback frame decoding.

The bit layout and scale factors mirror the firmware decoder in
3-20-new-controller-arm/User/motor/dm4310_drv.c (dm4310_fbdata), so the
angle this tool prints is the same number the board computes.

Feedback frame (8 bytes, classic CAN, motor -> master):
    byte 0      state (high nibble) | motor id (low nibble)
    byte 1..2   position  (uint16, -12.5 .. +12.5 rad)
    byte 3..4   velocity  (uint12, -30.0 .. +30.0 rad/s)
    byte 4..5   torque    (uint12, -10.0 .. +10.0 N.m)
    byte 6      MOS temperature (degC)
    byte 7      coil temperature (degC)

Velocity and torque share byte 4: velocity keeps its high nibble there and
torque keeps its low nibble.
"""

from __future__ import annotations

from dataclasses import dataclass

P_MIN, P_MAX = -12.5, 12.5
V_MIN, V_MAX = -30.0, 30.0
T_MIN, T_MAX = -10.0, 10.0

RAD2DEG = 180.0 / 3.14159265358979323846


def uint_to_float(value: int, value_min: float, value_max: float, bits: int) -> float:
    span = (1 << bits) - 1
    return float(value) / span * (value_max - value_min) + value_min


@dataclass
class MotorFeedback:
    motor: int          # 0..5, index in the firmware motor[] array
    state: int          # 0 = enabled, other values are error codes
    pos: float          # rad
    vel: float          # rad/s
    tor: float          # N.m
    tmos: int           # degC
    tcoil: int          # degC


FEEDBACK_ID_FIRST = 0x11
FEEDBACK_ID_LAST = 0x16


def decode(can_id: int, data: bytes) -> MotorFeedback | None:
    """Decode a DM4310 MIT-mode feedback frame, or None if it is not one.

    The CtrBoard commands motors 0x01..0x06 and therefore receives feedback on
    0x11..0x16 (master id offset 0x10). Frames outside that range belong to
    some other configuration and are ignored on purpose.
    """
    if len(data) < 8:
        return None
    if can_id < FEEDBACK_ID_FIRST or can_id > FEEDBACK_ID_LAST:
        return None

    p_int = (data[1] << 8) | data[2]
    v_int = (data[3] << 4) | (data[4] >> 4)
    t_int = ((data[4] & 0x0F) << 8) | data[5]

    return MotorFeedback(
        motor=can_id - FEEDBACK_ID_FIRST,
        state=data[0] >> 4,
        pos=uint_to_float(p_int, P_MIN, P_MAX, 16),
        vel=uint_to_float(v_int, V_MIN, V_MAX, 12),
        tor=uint_to_float(t_int, T_MIN, T_MAX, 12),
        tmos=data[6],
        tcoil=data[7],
    )
