"""Validate a PC teaching JSON and optionally export the board C data file.

Without --output this is offline validation only. Does not open any device.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import struct
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def finite(value):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
        raise ValueError("trajectory requires finite numbers")
    return float(value)


def f32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def board_axes():
    text = (ROOT/"application/manipulator/manipulator_params.h").read_text(encoding="utf-8")
    blocks = re.findall(r"\{\s*\.model\s*=.*?\n\s*\}", text, re.S)
    result = []
    for block in blocks:
        result.append({key: float(re.search(r"\."+key+r"\s*=\s*(-?[\d.]+)f", block)[1])
                       for key in ("q_min", "q_max", "max_vel")})
    if len(result) != 6:
        raise ValueError("could not read six board joint limits")
    return result


def load(path, speed, window, pc_root):
    if not math.isfinite(speed) or not 0 < speed <= 1:
        raise ValueError("speed must be finite and in (0,1]")
    if window < 0 or (window > 1 and window % 2 == 0):
        raise ValueError("smooth must be 0, 1 or a positive odd integer")
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if (data.get("format") != "large-arm-teach-v1" or data.get("complete") is not True or
            data.get("controlled_axes") != list(range(6))):
        raise ValueError("require complete large-arm-teach-v1 recorded with all six axes")
    ident = data.get("identity", {})
    if (ident.get("robot") != "large_arm_pc" or ident.get("coordinate") != "raw_encoder_rad" or
            ident.get("axes") != [f"J{i}" for i in range(6)] or ident.get("payload") not in ("empty", "2kg")):
        raise ValueError("wrong arm/coordinate/payload identity")
    cal = json.loads((pc_root/"config/calibration.json").read_text(encoding="utf-8-sig"))
    if ident.get("calibration") != {k: cal[k] for k in ("encoder_zero_rad", "position_sign", "angle_scale")}:
        raise ValueError("PC calibration has changed since recording")
    # Board currently uses q=sign*(encoder-0). No per-axis angle scale.
    if (cal["encoder_zero_rad"] != [0]*6 or cal["angle_scale"] != [1]*6 or
            cal["position_sign"] != [-1, -1, -1, -1, 1, 1]):
        raise ValueError("calibration differs from the board model; review coordinates before exporting")
    motors = ident.get("motors", [])
    models = ["8009", "10010", "10010", "4340P", "4340P", "4310"]
    if len(motors) != 6 or any(m.get("joint") != f"J{i}" or m.get("can_id") != i or
                             m.get("feedback_id") != i+16 or m.get("model") != models[i]
                             for i, m in enumerate(motors)):
        raise ValueError("motor IDs/models differ from board mapping")
    model = pc_root/"model"/("arm_v7_empty.urdf" if ident["payload"] == "empty" else "arm_v7_payload_2kg.urdf")
    if ident.get("model_sha256") != hashlib.sha256(model.read_bytes()).hexdigest():
        raise ValueError("PC model has changed since recording")
    axes = board_axes()
    samples = data.get("samples")
    if not isinstance(samples, list) or not 2 <= len(samples) <= 20000:
        raise ValueError("require 2..20000 samples (flash data bound)")
    times, qs = [], []
    origin = finite(samples[0][0])
    previous = None
    for row in samples:
        if not isinstance(row, list) or len(row) != 7:
            raise ValueError("expected time + six encoder angles")
        t = finite(row[0])
        if t < 0 or (previous is not None and t <= previous):
            raise ValueError("timestamps must be nonnegative and strictly increasing")
        previous = t
        ms = round((t-origin)*1000)
        if times and ms <= times[-1]:
            raise ValueError("timestamps collide at 1ms resolution; resample recording first")
        pose = [f32(finite(v)) for v in row[1:]]
        for i, axis in enumerate(axes):
            if not f32(axis["q_min"]) <= pose[i] <= f32(axis["q_max"]):
                raise ValueError(f"J{i}={pose[i]:.6f} outside board limits at {ms}ms")
        times.append(ms)
        qs.append(pose)
    if times[-1]/speed > 3600000:
        raise ValueError("replay duration must be <=1 hour")
    if window > 1:
        sums = [[0.0]*6]
        for q in qs:
            sums.append([a+b for a,b in zip(sums[-1],q)])
        half = window//2
        smooth = []
        for n in range(len(qs)):
            lo, hi = max(0,n-half), min(len(qs),n+half+1)
            smooth.append([f32((sums[hi][i]-sums[lo][i])/(hi-lo)) for i in range(6)])
        smooth[0], smooth[-1] = qs[0], qs[-1]
        qs = smooth
    max_factor = math.inf
    for a,b,t0,t1 in zip(qs,qs[1:],times,times[1:]):
        for i in range(6):
            rate = abs(b[i]-a[i])*1000/(t1-t0)
            if rate:
                max_factor = min(max_factor, axes[i]["max_vel"]/rate)
    if speed > max_factor+1e-6:
        raise ValueError(f"trajectory too fast; --speed must be <= {max_factor:.6f} for --smooth {window}")
    return ident, times, qs


def render(ident, times, qs, *, speed, smooth):
    # Nine significant digits round-trip float32. Keep all values C float literals.
    def literal(v):
        text = format(v, ".9g")
        if "." not in text and "e" not in text:
            text += ".0"
        return text+"f"
    rows = ["#include \"teach_trajectory.h\"", "",
            "/* Generated offline by tools/export_teach.py. Raw CAN0..CAN5 encoder rad.",
            f" * Validated speed <= {speed:g}; smooth={smooth}; payload={ident['payload']}.",
            " * Runtime g_teach_speed is checked again before any playback. */",
            "static const TeachPoint s_teach_points[] = {"]
    for t,q in zip(times,qs):
        rows.append("    {"+str(t)+"U, {"+", ".join(literal(v) for v in q)+"}},")
    rows += ["};", "", "const TeachTrajectory kTeachTrajectory = {",
             "    .points = s_teach_points,",
             "    .count = sizeof(s_teach_points)/sizeof(s_teach_points[0]),",
             f"    .payload = {0 if ident['payload']=='empty' else 1}U,",
             "    .axis_mask = TEACH_ALL_AXES,", "};", ""]
    return "\n".join(rows)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trajectory", type=Path)
    p.add_argument("--output", type=Path, help="明确输出C文件；省略时只检查")
    p.add_argument("--speed", type=float, default=.4)
    p.add_argument("--smooth", type=int, default=3)
    p.add_argument("--pc-root", type=Path, default=ROOT.parent/"large_arm_pc_debug")
    a = p.parse_args(argv)
    try:
        ident,times,qs = load(a.trajectory,a.speed,a.smooth,a.pc_root)
        if a.output:
            if a.output.resolve() == a.trajectory.resolve() or a.output.suffix.lower() != ".c":
                raise ValueError("output must be a separate .c file")
            a.output.parent.mkdir(parents=True,exist_ok=True)
            temporary = None
            try:
                with tempfile.NamedTemporaryFile(mode="w",encoding="utf-8",dir=a.output.parent,
                                                  suffix=".tmp",delete=False) as fh:
                    temporary = Path(fh.name)
                    fh.write(render(ident,times,qs,speed=a.speed,smooth=a.smooth))
                os.replace(temporary,a.output)
            finally:
                if temporary:
                    temporary.unlink(missing_ok=True)
        print(f"PASS {len(times)} points, {times[-1]/1000:.3f}s recorded, "
              f"{times[-1]/1000/a.speed:.3f}s playback, payload={ident['payload']}")
        print(f"Wrote {a.output.resolve()}" if a.output else "Validation only; no file changed.")
        return 0
    except (OSError, ValueError, KeyError, TypeError, IndexError, OverflowError) as exc:
        print(f"ERROR: {exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
