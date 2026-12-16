"""armview：六轴臂位姿可视化（MuJoCo 会话 + 网页界面）。

只依赖 mujoco / numpy，不认识串口、帧协议和标定文件——任何数据源都能驱动它。

    from armview import ArmModel, PoseSession, PoseViewer

    session = PoseSession(ArmModel())
    viewer = PoseViewer(session, port=8008).start()
    viewer.feed([0, 0, 0, 0, 0, 0])
"""

from __future__ import annotations

from .model import DEFAULT_MODEL, JOINT_NAMES, MODEL_DIR, ArmModel, default_model
from .scene import export, export_json
from .server import PoseServer
from .session import PoseSession
from .viewer import PoseViewer

__version__ = "0.3.0"

__all__ = [
    "DEFAULT_MODEL",
    "JOINT_NAMES",
    "ArmModel",
    "PoseServer",
    "PoseSession",
    "PoseViewer",
    "__version__",
    "default_model",
    "export",
    "export_json",
]
