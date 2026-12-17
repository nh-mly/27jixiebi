#!/usr/bin/env python3
"""主从关节映射的单元测试。不需要硬件。

映射式：sim_q = sign * raw_q + zero，默认 sign = -1 / zero = 0，
并且**不做截断**（超出从手行程也原样返回）。
"""

from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "can"))

from slave_map import JointMap, load  # noqa: E402

CONFIG = ROOT / "config" / "joints.yaml"


def test_identity() -> bool:
    m = JointMap.identity()
    raw = [0.1, -0.2, 0.3, 1.2, 0.0, -0.5]
    if m.apply(raw) != raw:
        print(f"FAIL: identity changed {raw}")
        return False
    print("PASS: 恒等映射")
    return True


def test_flipped_sign() -> bool:
    m = JointMap.flipped()
    raw = [0.1, -0.2, 0.3, 1.2, 0.0, 0.0]
    want = [-0.1, 0.2, -0.3, -1.2, 0.0, 0.0]
    got = m.apply(raw)
    if any(abs(a - b) > 1e-12 for a, b in zip(got, want)):
        print(f"FAIL: 反向映射错误 {got}")
        return False
    print("PASS: 六轴反向")
    return True


def test_zero_offset() -> bool:
    m = JointMap(sign=(-1.0,) * 6, zero=(0.0, 1.54, 1.66, -1.52, 0.0, 0.0))
    got = m.apply([0.0] * 6)
    want = [0.0, 1.54, 1.66, -1.52, 0.0, 0.0]
    if any(abs(a - b) > 1e-12 for a, b in zip(got, want)):
        print(f"FAIL: 零位偏置错误 {got}")
        return False
    print("PASS: 零位偏置")
    return True


def test_no_clamping() -> bool:
    m = JointMap.flipped()
    raw = [5.0, -5.0, 3.5, -3.5, 9.0, -9.0]
    got = m.apply(raw)
    if got != [-5.0, 5.0, -3.5, 3.5, -9.0, 9.0]:
        print(f"FAIL: 越界值被改动了 {got}")
        return False
    print("PASS: 不截断")
    return True


def test_load_project_config() -> bool:
    if not CONFIG.is_file():
        print(f"FAIL: 缺少配置文件 {CONFIG}")
        return False
    m = load(CONFIG)
    if m.sign != (-1.0,) * 6 or m.zero != (0.0,) * 6:
        print(f"FAIL: 项目配置应为全 -1 / 全 0，实际 {m.sign} {m.zero}")
        return False
    print(f"PASS: 读取 {CONFIG.name} -> {m.describe()}")
    return True


def test_load_missing_is_identity() -> bool:
    m = load(Path(tempfile.gettempdir()) / "definitely-not-here.yaml")
    if m.sign != (1.0,) * 6:
        print("FAIL: 配置缺失时应退回恒等映射")
        return False
    print("PASS: 配置缺失 -> 恒等映射")
    return True


def test_load_json() -> bool:
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False,
                                     encoding="utf-8") as fh:
        json.dump({"sign": {"joint1": -1, "joint2": -1}, "zero": {"joint2": 0.5}}, fh)
        path = fh.name
    m = load(path)
    want_sign = (-1.0, -1.0, 1.0, 1.0, 1.0, 1.0)
    want_zero = (0.0, 0.5, 0.0, 0.0, 0.0, 0.0)
    Path(path).unlink()
    if m.sign != want_sign or m.zero != want_zero:
        print(f"FAIL: JSON 解析错误 {m.sign} {m.zero}")
        return False
    print("PASS: 读取 JSON（缺项按恒等/零）")
    return True


def test_rejects_wrong_length() -> bool:
    try:
        JointMap(sign=(1.0,) * 5)
    except ValueError:
        print("PASS: 长度不足会报错")
        return True
    print("FAIL: 长度不足没有报错")
    return False


def main() -> int:
    results = [test_identity(), test_flipped_sign(), test_zero_offset(),
               test_no_clamping(), test_load_project_config(),
               test_load_missing_is_identity(), test_load_json(),
               test_rejects_wrong_length()]
    return 0 if all(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
