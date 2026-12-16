"""Validated per-joint readout configuration; no hardware imports."""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "config" / "motors.json"
# Expected MIT feedback mapping ranges, not safe command/torque limits.
MODEL_LIMITS = {
    "8009": (12.5, 45.0, 54.0),
    "10010": (12.5, 20.0, 200.0),
    "10010L": (12.5, 25.0, 200.0),
    "4340P": (12.5, 10.0, 28.0),
    "4340": (12.5, 10.0, 28.0),
    "3507": (12.566, 50.0, 5.0),
    "4310P": (12.5, 50.0, 10.0),
    "4310": (12.5, 30.0, 10.0),
}


@dataclass(frozen=True)
class MotorConfig:
    joint: str
    model: str
    can_id: int
    feedback_id: int
    mit_profile: str | None = None

    @property
    def axis(self):
        return int(self.joint[1:])

    @property
    def sdk_model(self) -> str:
        return self.mit_profile or self.model

    @property
    def mapping_limits(self) -> tuple[float, float, float]:
        return MODEL_LIMITS[self.sdk_model]

    def describe(self):
        description = (f"{self.joint} model={self.model} id=0x{self.can_id:02X} "
                       f"feedback=0x{self.feedback_id:02X}")
        if self.sdk_model != self.model:
            description += f" mit_profile={self.sdk_model}"
        return description


def _can_id(value):
    if isinstance(value, bool) or not isinstance(value, (int, str)):
        raise ValueError("CAN IDs must be integers or strings such as 0x01")
    result = int(value, 0) if isinstance(value, str) else value
    if not 0 <= result <= 0x7FF:
        raise ValueError("CAN IDs must be 0..0x7FF")
    return result


def load_config(path=DEFAULT_CONFIG):
    path = Path(path)
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    if isinstance(data, dict) and set(data) == {"motor_config"}:
        source = path.parent / data["motor_config"]
        data = json.loads(source.read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict) or not isinstance(data.get("motors"), list):
        raise ValueError("config needs a motors array")
    motors = []
    for item in data["motors"]:
        if not isinstance(item, dict):
            raise ValueError("each motor must be an object")
        joint, model = item.get("joint"), str(item.get("model", "")).upper()
        if not isinstance(joint, str) or joint not in {f"J{i}" for i in range(7)}:
            raise ValueError(f"invalid joint: {joint}; expected J0..J6")
        if model not in MODEL_LIMITS:
            raise ValueError(f"unsupported model: {model}; supported: {', '.join(MODEL_LIMITS)}")
        profile = item.get("mit_profile")
        if profile is not None:
            profile = str(profile).upper()
            if profile not in MODEL_LIMITS:
                raise ValueError(f"{joint}: unsupported MIT profile: {profile}")
        motors.append(MotorConfig(joint, model, _can_id(item.get("can_id")),
                                  _can_id(item.get("feedback_id")), profile))
        # The current motorbridge state ABI stores motor CAN ID in uint8.
        # Include ID zero, but do not claim arbitrary 11-bit command IDs
        # can be represented by the current state ABI.
        if motors[-1].can_id > 0x7F:
            raise ValueError("command CAN IDs must be 0..0x7F for this reader/backend")
    if not motors:
        raise ValueError("motors array is empty")
    for attr in ("joint", "can_id", "feedback_id"):
        values = [getattr(m, attr) for m in motors]
        if len(set(values)) != len(values):
            raise ValueError(f"duplicate {attr}")
    if {m.can_id for m in motors} & {m.feedback_id for m in motors}:
        raise ValueError("command IDs overlap feedback IDs")
    device, channel = data.get("device", "usb2canfd"), str(data.get("channel", "0"))
    if device not in ("usb2canfd", "usb2canfd-dual") or channel not in ("0", "1"):
        raise ValueError("invalid adapter device/channel")
    if device == "usb2canfd" and channel != "0":
        raise ValueError("single-channel adapter requires channel 0")
    return device, channel, sorted(motors, key=lambda m: m.axis)
