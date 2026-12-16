"""HTTP 服务：把会话快照和场景描述暴露成网页能用的 JSON 接口。

端点（保持 rm27 原有页面兼容）：

    GET /                 静态页面（包内 static/index.html）
    GET /scene.json       模型几何（首次请求生成后缓存）
    GET /pose             每个 body 的世界位姿 [x, y, z, qw, qx, qy, qz]
    GET /state            关节角、力矩、数据源状态、帧率
    GET /gripper?open=0|1 夹爪（模型没有夹爪时返回 ok=false）

服务端**只读**会话，不写 MuJoCo 状态，也不会打开串口。
"""

from __future__ import annotations

import json
import threading
from collections.abc import Callable
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from .scene import export_json
from .session import PoseSession

STATIC_DIR = Path(__file__).resolve().parent / "static"

CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".mjs": "text/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".json": "application/json",
    ".svg": "image/svg+xml",
    ".png": "image/png",
    ".jpg": "image/jpeg",
    ".ico": "image/x-icon",
    ".woff2": "font/woff2",
    ".map": "application/json",
}


class PoseServer:
    """线程化的 HTTP 服务；`start()` 后即可访问 `url`。"""

    def __init__(self, session: PoseSession, host: str = "127.0.0.1",
                 port: int = 8007, static_dir: Path | str | None = None,
                 title: str = "armview"):
        self.session = session
        self.host = host
        self.port = int(port)
        self.title = str(title)
        self.static_dir = Path(static_dir) if static_dir else STATIC_DIR
        self._scene_cache: bytes | None = None
        self._scene_lock = threading.Lock()
        self._httpd: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    # ---------------- 生命周期 ----------------
    def start(self) -> PoseServer:
        if self._httpd is not None:
            return self
        handler = self._make_handler()
        self._httpd = ThreadingHTTPServer((self.host, self.port), handler)
        self._httpd.daemon_threads = True
        self.port = self._httpd.server_address[1]
        self._thread = threading.Thread(target=self._httpd.serve_forever,
                                        name="armview-http", daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        if self._httpd is not None:
            self._httpd.shutdown()
            self._httpd.server_close()
            self._httpd = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def __enter__(self) -> PoseServer:
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    @property
    def url(self) -> str:
        return f"http://{self.host}:{self.port}"

    # ---------------- 内部 ----------------
    def scene_json(self) -> bytes:
        with self._scene_lock:
            if self._scene_cache is None:
                self._scene_cache = export_json(self.session.model.path)
            return self._scene_cache

    def _resolve_static(self, path: str) -> Path | None:
        rel = path.lstrip("/") or "index.html"
        root = self.static_dir.resolve()
        target = (root / rel).resolve()
        if not target.is_relative_to(root) or not target.is_file():
            return None
        return target

    def _make_handler(self) -> Callable:
        server = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *args):    # 安静模式：不要每个请求刷一行
                pass

            def _send(self, code: int, ctype: str, body: bytes) -> None:
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def _json(self, obj, code: int = 200) -> None:
                self._send(code, "application/json", json.dumps(obj).encode("utf-8"))

            def do_GET(self) -> None:
                parsed = urlparse(self.path)
                path = parsed.path

                if path in ("/", "/index.html"):
                    self._serve_static("index.html")
                elif path == "/scene.json":
                    self._send(200, "application/json", server.scene_json())
                elif path == "/pose":
                    poses = server.session.poses()
                    self._json({"b": [[float(v) for v in row] for row in poses]})
                elif path == "/state":
                    payload = server.session.snapshot()
                    payload["title"] = server.title
                    payload["model"] = server.session.model.path.name
                    payload["model_path"] = str(server.session.model.path)
                    payload["bodies"] = int(server.session.model.model.nbody)
                    self._json(payload)
                elif path == "/gripper":
                    self._handle_gripper(parse_qs(parsed.query))
                else:
                    self._serve_static(path)

            def _handle_gripper(self, query: dict) -> None:
                session = server.session
                if not session.model.has_gripper:
                    self._json({"ok": False, "reason": "模型没有夹爪"})
                    return
                value = query.get("open", ["toggle"])[0]
                if value in ("1", "true", "open"):
                    session.set_gripper(True)
                elif value in ("0", "false", "close"):
                    session.set_gripper(False)
                else:
                    session.toggle_gripper()
                self._json({"ok": True, "grip_open": bool(session.snapshot()["grip_open"])})

            def _serve_static(self, path: str) -> None:
                target = server._resolve_static(path)
                if target is None:
                    self._send(404, "text/plain; charset=utf-8", b"not found")
                    return
                ctype = CONTENT_TYPES.get(target.suffix.lower(), "application/octet-stream")
                self._send(200, ctype, target.read_bytes())

        return Handler
