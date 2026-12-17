"""Calibration reader for the current small arm."""

import json
import math


def load_master_calibration(path):
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    signs = tuple(float(value) for value in data["position_sign"])
    zeros = tuple(float(value) for value in data["encoder_zero_rad"])
    if data["joint_order"] != [f"J{i}" for i in range(6)] or len(signs) != 6 or len(zeros) != 6:
        raise ValueError("small-arm calibration requires J0..J5 in order")
    if any(sign not in (-1, 1) for sign in signs) or not all(map(math.isfinite, zeros)):
        raise ValueError("small-arm calibration requires +/-1 signs and finite encoder zeros")
    return {"position_sign": signs, "encoder_zero_rad": zeros}
