#!/usr/bin/env python3
"""ctypes bridge to the firmware's own gravity compensation.

The shared libraries are built from firmware sources without modification:

  v2 (default)  gravity/model/  (in this repository)
                Craig DH + lumped motor mass; every parameter lives in
                robot_parameters.h. No URDF, no identified correction.

  v1            ../3-20-new-controller-arm/User/gravity
                URDF-derived DH/link masses plus the J2/J3 identified fix.

Rebuild with:

    cmake -S gravity -B gravity/build && cmake --build gravity/build

Libraries:
    libgravity.so      v2, the default model
    libgravity_v1.so   v1, same configuration as the CtrBoard firmware
    libgravity_cad.so  v1 with GRAVITY_IDENTIFIED_ENABLE=0 (documented golden
                       reference only)
"""

from __future__ import annotations

import ctypes
import sys
from pathlib import Path

_BUILD = Path(__file__).resolve().parents[1] / "gravity" / "build"


def _find_library(stem: str) -> Path:
    """Locate a gravity library for any OS and any CMake generator.

    Linux/Makefiles -> build/libgravity.so
    macOS           -> build/libgravity.dylib
    Windows/MSVC    -> build/gravity.dll (or build/Release/gravity.dll)
    Windows/MinGW   -> build/libgravity.dll (the "lib" prefix MinGW adds)
    """
    names = (f"{stem}.dll", f"lib{stem}.dll",
             f"lib{stem}.so", f"lib{stem}.dylib")
    for directory in (_BUILD, _BUILD / "Release", _BUILD / "Debug",
                      _BUILD / "RelWithDebInfo", _BUILD / "MinSizeRel"):
        for name in names:
            candidate = directory / name
            if candidate.exists():
                return candidate
    default = f"{stem}.dll" if sys.platform.startswith("win") else f"lib{stem}.so"
    return _BUILD / default


DEFAULT_LIB = _find_library("gravity")       # v2
V1_LIB = _find_library("gravity_v1")         # v1
CAD_LIB = _find_library("gravity_cad")       # v1, identified off


class GravityModel:
    """Calls GravityComp_Calculate(encoder[6], torque[6])."""

    def __init__(self, lib_path: Path | str = DEFAULT_LIB):
        path = Path(lib_path)
        if not path.exists():
            raise FileNotFoundError(
                f"{path} not found; build it with:\n"
                f"  cmake -S gravity -B gravity/build && "
                f"cmake --build gravity/build"
            )
        self.lib = ctypes.CDLL(str(path))
        self.lib.GravityComp_Calculate.restype = None
        self.lib.GravityComp_Calculate.argtypes = [
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
        ]
        self.lib.GravityComp_EncoderToModelQ.restype = None
        self.lib.GravityComp_EncoderToModelQ.argtypes = [
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
        ]
        self._has_valid = hasattr(self.lib, "GravityComp_ModelValid")
        if self._has_valid:
            self.lib.GravityComp_ModelValid.restype = ctypes.c_int
        self._array = ctypes.c_float * 6

    def model_valid(self) -> bool:
        """v2 only: false when robot_parameters.h is inconsistent."""
        if not self._has_valid:
            return True
        return bool(self.lib.GravityComp_ModelValid())

    def __call__(self, encoder_angles) -> list[float]:
        if len(encoder_angles) != 6:
            raise ValueError("expected six encoder angles")
        enc = self._array(*[float(v) for v in encoder_angles])
        out = self._array()
        self.lib.GravityComp_Calculate(enc, out)
        return list(out)

    def model_q(self, encoder_angles) -> list[float]:
        """Encoder angles -> unified model angles (q = sign*(enc-zero)+offset)."""
        if len(encoder_angles) != 6:
            raise ValueError("expected six encoder angles")
        enc = self._array(*[float(v) for v in encoder_angles])
        out = self._array()
        self.lib.GravityComp_EncoderToModelQ(enc, out)
        return list(out)
