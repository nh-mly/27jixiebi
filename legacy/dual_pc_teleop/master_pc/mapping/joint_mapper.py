"""主从关节映射：把小臂（主手）的模型角换算成 arm_v7（从手）的关节角。

映射式（和 `rm27-arm-mirror/config/joints.yaml` 一致）：

    sim_q[i] = sign[i] * raw_q[i] + zero[i]

* `raw_q` 是主手的模型角，即固件 `GravityComp_EncoderToModelQ()` 的输出；
* 默认 `sign = -1`（六轴整体反向）、`zero = 0`，来自 rm27-arm-mirror 的实测标定；
* **不做截断**：超出从手行程也照原样送去显示，由 MuJoCo 的关节范围决定视觉表现。

标定方法见 `config/joints.yaml` 里的说明，或 rm27-arm-mirror 的 `docs/calibration.md`。
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
IDENTITY = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
ZERO = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


@dataclass(frozen=True)
class JointMap:
    """`sim_q = sign * raw_q + zero`，两个序列都必须正好 6 项。"""

    sign: tuple[float, ...] = IDENTITY
    zero: tuple[float, ...] = ZERO

    def __post_init__(self) -> None:
        if len(self.sign) != 6 or len(self.zero) != 6:
            raise ValueError("sign / zero 必须是 6 个值")

    @classmethod
    def identity(cls) -> "JointMap":
        return cls()

    @classmethod
    def flipped(cls, zero: tuple[float, ...] = ZERO) -> "JointMap":
        """rm27-arm-mirror 的实测标定：六轴整体反向，零位全 0。"""
        return cls(sign=(-1.0,) * 6, zero=zero)

    def apply(self, raw) -> list[float]:
        return [s * float(v) + z for s, v, z in zip(self.sign, raw, self.zero)]

    def describe(self) -> str:
        sign = ",".join(f"{v:+.0f}" for v in self.sign)
        zero = ",".join(f"{v:+.3f}" for v in self.zero)
        return f"sign=[{sign}] zero=[{zero}]"


def _parse_yaml(text: str) -> dict[str, dict[str, float]]:
    """只解析本项目用到的那种两层 YAML，避免引入 PyYAML 依赖。"""
    out: dict[str, dict[str, float]] = {}
    section: str | None = None
    for line in text.splitlines():
        line = line.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        if not line.startswith((" ", "\t")):
            key = line.split(":", 1)[0].strip()
            section = key if line.strip().endswith(":") else None
            if section:
                out.setdefault(section, {})
            continue
        if section is None or ":" not in line:
            continue
        name, value = line.split(":", 1)
        out[section][name.strip()] = float(value.strip())
    return out


def load(path: str | Path | None, *, strict=False) -> JointMap:
    """Load a display map or require all six finite, signed axes for control."""
    file = Path(path).expanduser() if path is not None else None
    if file is None or not file.is_file():
        if strict:
            raise ValueError(f"teleoperation requires a joint map file: {path}")
        return JointMap.identity()

    text = file.read_text(encoding="utf-8")
    if text.startswith("include: "):
        file = file.parent / text.strip().removeprefix("include: ")
        text = file.read_text(encoding="utf-8")
    if file.suffix.lower() == ".json":
        data = json.loads(text)
    else:
        data = _parse_yaml(text)

    sign_cfg = data.get("sign", {})
    zero_cfg = data.get("zero", {})
    if strict and (set(sign_cfg) != set(JOINT_NAMES) or set(zero_cfg) != set(JOINT_NAMES)):
        raise ValueError("teleoperation requires sign and zero for joint1..joint6")
    sign = tuple(float(sign_cfg.get(name, 1.0)) for name in JOINT_NAMES)
    zero = tuple(float(zero_cfg.get(name, 0.0)) for name in JOINT_NAMES)
    if strict and (any(s not in (-1, 1) for s in sign) or not all(map(math.isfinite, zero))):
        raise ValueError("teleoperation joint signs must be +/-1 and offsets must be finite")
    return JointMap(sign=sign, zero=zero)
