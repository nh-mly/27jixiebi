"""Calibrated start-pose alignment; limits are read from this checkout's firmware."""
import json
import math
import re
from pathlib import Path

from control.joint_mapper import load

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ALIGNMENT = ROOT / "config/teleop_alignment.json"


def firmware_limits():
    folder = ROOT.parent / "large_arm/application/manipulator"
    text = (folder / "manipulator_params.h").read_text(encoding="utf-8-sig")
    records = re.findall(r"\.can_id\s*=\s*(\d+).*?\.q_min\s*=\s*([-\d.]+)f?\s*,\s*"
                         r"\.q_max\s*=\s*([-\d.]+)", text, re.S)
    limits = {int(i): (float(lo), float(hi)) for i, lo, hi in records}
    config = (folder / "manipulator_config.h").read_text(encoding="utf-8-sig")
    def number(name):
        match = re.search(r"^#define\s+" + name + r"\s+([\d.]+)f?", config, re.M)
        if match is None:
            raise ValueError(f"无法读取固件常量 {name}")
        return float(match[1])
    if set(limits) != set(range(6)) or any(lo >= hi for lo, hi in limits.values()):
        raise ValueError("无法读取固件六轴软限位")
    return tuple(limits[i] for i in range(6)), number("MANIP_U7_FOLLOW_MAX_OFFSET_RAD"), \
        number("MANIP_U7_ALIGN_SPEED_RAD_S"), number("MANIP_U7_ALIGN_TOL_RAD")


def load_alignment(path=DEFAULT_ALIGNMENT):
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if data.get("source_pose", {}).get("corresponding_pose_confirmed") is not True:
        raise ValueError("对齐映射需要已确认的对应姿态记录")
    return load(path, strict=True)


def validate_targets(start, target, joints, limits, window):
    errors = []
    for i in joints:
        lo, hi = limits[i]
        if not all(map(math.isfinite, (start[i], target[i]))):
            errors.append(f"CAN{i}: 非有限角度")
        elif not lo <= start[i] <= hi:
            errors.append(f"CAN{i}: 大臂起点={start[i]:+.4f} 超软限位[{lo:+.4f},{hi:+.4f}]")
        elif not lo <= target[i] <= hi:
            errors.append(f"CAN{i}: 映射目标={target[i]:+.4f} 超软限位[{lo:+.4f},{hi:+.4f}]")
        elif abs(target[i] - start[i]) > window:
            errors.append(f"CAN{i}: 目标与起点差={target[i]-start[i]:+.4f} 超±{window:g}rad会话窗口")
    return errors
