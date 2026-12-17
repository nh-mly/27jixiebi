"""对外门面：一个 `PoseViewer` = 会话循环 + HTTP 服务。

典型用法（arm-pc-sim / 任何数据源）：

    from armview import ArmModel, PoseSession, PoseViewer

    session = PoseSession(ArmModel())
    viewer = PoseViewer(session, port=8008).start()
    session.feed(q_model, tau=tau, source="can")
    ...
    viewer.stop()

注意：viewer 不打开串口、不读 CAN，它只负责显示；数据由调用方 `feed()`。
"""

from __future__ import annotations

from pathlib import Path

from .model import ArmModel
from .server import PoseServer
from .session import PoseSession


class PoseViewer:
    def __init__(self, session: PoseSession, host: str = "127.0.0.1",
                 port: int = 8007, static_dir: Path | str | None = None,
                 title: str = "armview"):
        self.session = session
        self.server = PoseServer(session, host=host, port=port,
                                 static_dir=static_dir, title=title)

    def start(self) -> PoseViewer:
        self.session.start()
        self.server.start()
        return self

    def stop(self) -> None:
        self.server.stop()
        self.session.stop()

    def __enter__(self) -> PoseViewer:
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    @property
    def url(self) -> str:
        return self.server.url

    @property
    def title(self) -> str:
        return self.server.title

    @property
    def model(self) -> ArmModel:
        return self.session.model

    # 便捷转发，省得调用方同时拿 session
    def feed(self, q, tau=None, raw=None, source: str | None = None) -> None:
        self.session.feed(q, tau=tau, raw=raw, source=source)

    def set_status(self, ok: bool, message: str | None = None,
                   port: str | None = None, source: str | None = None) -> None:
        self.session.set_status(ok, message=message, port=port, source=source)

    def snapshot(self) -> dict:
        return self.session.snapshot()
