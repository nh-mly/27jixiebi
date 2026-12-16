"""Configuration shared by live monitor and offline replay."""

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = ROOT / "config/rm_comm.json"


def port_key(path):
    if os.name == "nt":
        return path.removeprefix("\\\\.\\").upper()
    return str(Path(path).resolve())


@dataclass(frozen=True)
class CommConfig:
    referee_port: str | None = None
    video_port: str | None = None
    referee_timeout_s: float = 1.5
    vt13_timeout_s: float = 0.15
    command_timeout_s: float = 0.25
    vt13_crc_byte_order: str = "little"
    command_joint_mask: int = 0x3F
    feedback_hz: float = 10.0

    def validate(self):
        for path in (self.referee_port, self.video_port):
            if path is not None and (not isinstance(path, str) or not path.strip()):
                raise ValueError("serial port must be a device name or null")
        if self.referee_port and self.video_port and port_key(self.referee_port) == port_key(self.video_port):
            raise ValueError("referee and video UARTs must use distinct ports")
        if self.vt13_crc_byte_order not in ("little", "big"):
            raise ValueError("VT13 CRC byte order must be little or big")
        if type(self.command_joint_mask) is not int or not 0 < self.command_joint_mask <= 0x3F:
            raise ValueError("command_joint_mask must select at least one axis within J0..J5")
        for name in ("referee_timeout_s", "vt13_timeout_s", "command_timeout_s", "feedback_hz"):
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive and finite")
        if self.feedback_hz > 50:
            raise ValueError("0x0310 feedback frequency must not exceed 50 Hz")
        return self


def load_config(path):
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict):
        raise ValueError("communication configuration must be a JSON object")
    try:
        return CommConfig(**data).validate()
    except TypeError as exc:
        raise ValueError(f"invalid communication configuration: {exc}") from exc
