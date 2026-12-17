#!/usr/bin/env python3
"""Verify that the firmware gravity code, compiled for the PC, still matches
its documented reference values. No hardware needed.

Reference: models/hevrobot_firmware_conversion.json
    validation.zero_pose_compensation_Nm_before_gain
which is the URDF zero pose torque. The firmware applies GRAVITY_COMP_GAIN
(1.0f) and GRAVITY_JOINT_MAP torque_sign, so the expected encoder-space value
is that vector multiplied by the signs.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "can"))

from gravity_bridge import CAD_LIB, DEFAULT_LIB, V1_LIB, GravityModel  # noqa: E402

FIRMWARE = ROOT.parent / "3-20-new-controller-arm"
CONVERSION = FIRMWARE / "models" / "hevrobot_firmware_conversion.json"
# encoder_zero / torque_sign from GRAVITY_JOINT_MAP in gravity_config.h
ENCODER_ZERO = [0.0, -1.54, -1.66, 1.52, 0.0, 0.0]
TORQUE_SIGN = [1.0, -1.0, -1.0, -1.0, -1.0, 1.0]


def expected_zero_pose() -> list[float]:
    data = json.loads(CONVERSION.read_text(encoding="utf-8"))
    base = data["validation"]["zero_pose_compensation_Nm_before_gain"]
    return [b * s for b, s in zip(base, TORQUE_SIGN)]


def _skip_if_missing(*libs) -> bool:
    missing = [str(lib) for lib in libs if not Path(lib).exists()]
    if missing:
        print("SKIP: v1 libraries not built (3-20 sources not available):")
        for path in missing:
            print("      " + path)
        return True
    return False


def test_cad_matches_reference() -> bool:
    if _skip_if_missing(CAD_LIB):
        return True
    model = GravityModel(CAD_LIB)
    got = model(ENCODER_ZERO)
    want = expected_zero_pose()
    worst = max(abs(a - b) for a, b in zip(got, want))
    print(f"CAD model at zero pose: {[round(v, 5) for v in got]}")
    print(f"documented reference  : {[round(v, 5) for v in want]}")
    if worst > 1e-4:
        print(f"FAIL: max deviation {worst:.2e}")
        return False
    print(f"PASS: max deviation {worst:.2e} N.m")
    return True


def test_identified_only_touches_two_axes() -> bool:
    if _skip_if_missing(CAD_LIB, V1_LIB):
        return True
    cad = GravityModel(CAD_LIB)
    identified = GravityModel(V1_LIB)
    poses = [
        ENCODER_ZERO,
        [0.3, -1.2, -1.0, 1.0, 0.2, -0.1],
        [-0.4, -0.6, 1.2, 0.0, -0.5, 0.3],
    ]
    for pose in poses:
        a = cad(pose)
        b = identified(pose)
        # firmware applies the identified correction to motor[1] and motor[2]
        if abs(a[0] - b[0]) > 1e-6 or abs(a[3] - b[3]) > 1e-6 \
                or abs(a[4] - b[4]) > 1e-6 or abs(a[5] - b[5]) > 1e-6:
            print(f"FAIL: identified build changed an untouched axis at {pose}")
            return False
        # and the corrected axes must stay inside their documented limits
        if abs(b[1] - a[1]) > 0.40 + 1e-4 or abs(b[2] - a[2]) > 0.15 + 1e-4:
            print(f"FAIL: identified delta exceeded its limit at {pose}")
            return False
    print("PASS: identified correction only touches J2/J3 within its limits")
    return True


def test_v2_model() -> bool:
    """The 2.0 template: lumped motor mass, parameters in robot_parameters.h."""
    model = GravityModel(DEFAULT_LIB)
    if not model.model_valid():
        print("FAIL: v2 GravityComp_ModelValid() says the parameters are inconsistent")
        return False

    # zero pose from robot_parameters.h ENCODER_ZERO
    zero = [0.30, -1.50, -1.65, -0.20, 0.01, 0.00]
    tau = model(zero)
    if not all(isinstance(v, float) and abs(v) < 100 for v in tau):
        print(f"FAIL: v2 produced non-finite torque {tau}")
        return False

    # J0 is the vertical base rotation: no gravity moment, and rotating it
    # must not change any other axis.
    if abs(tau[0]) > 1e-5:
        print(f"FAIL: v2 J0 torque should be zero, got {tau[0]:.5f}")
        return False
    yawed = model([zero[0] + 0.5] + zero[1:])
    if max(abs(a - b) for a, b in zip(tau, yawed)) > 1e-5:
        print("FAIL: v2 rotating the vertical base changed a gravity torque")
        return False

    print(f"PASS: v2 model valid, zero pose {[round(v, 3) for v in tau]}")
    return True


def test_geometry_behaves() -> bool:
    if _skip_if_missing(CAD_LIB):
        return True
    """Sanity checks that only a correct model can pass.

    J1 is the vertical base rotation, so it carries no gravity moment and
    rotating it must not change any other axis. Bending J2 must change J2.
    """
    model = GravityModel(CAD_LIB)
    base = model([0.0, -1.0, -1.0, 1.0, 0.0, 0.0])
    yawed = model([0.5, -1.0, -1.0, 1.0, 0.0, 0.0])
    bent = model([0.0, -0.7, -1.0, 1.0, 0.0, 0.0])

    if abs(base[0]) > 1e-6:
        print(f"FAIL: J1 torque should be zero, got {base[0]:.4f}")
        return False
    if max(abs(a - b) for a, b in zip(base, yawed)) > 1e-6:
        print("FAIL: rotating the vertical base changed a gravity torque")
        return False
    if abs(bent[1] - base[1]) < 0.01:
        print("FAIL: J2 torque did not respond to bending J2")
        return False
    print("PASS: vertical-axis invariance and J2 load response")
    return True


def main() -> int:
    results = [test_cad_matches_reference(), test_identified_only_touches_two_axes(),
               test_v2_model(), test_geometry_behaves()]
    return 0 if all(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
