"""Bind follower limits and execution to the existing local CAN trial."""

import sys

from configs.roles import ROOT


def validate_encoder_limits(limits, calibration, configs):
    for axis, limit in limits.items():
        zero = calibration["encoder_zero_rad"][axis]
        sign = calibration["position_sign"][axis]
        endpoint_max = max(abs(zero + sign * angle) for angle in (limit.min_rad, limit.max_rad))
        if endpoint_max > configs[axis].mapping_limits[0]:
            raise ValueError(f"J{axis}: follow limits exceed the encoder position range")


def run_follow(argv, *, controller_factory=None):
    can_path = str(ROOT / "can")
    if can_path not in sys.path:
        sys.path.insert(0, can_path)
    from gravity_comp import main

    return main(argv, controller_factory=controller_factory, follower_only=True)
