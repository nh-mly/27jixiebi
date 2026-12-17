"""Local read-only model viewer, backed by the same FK/gravity as the CLI."""
from __future__ import annotations

import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import threading
import time
from urllib.parse import parse_qs, urlsplit

from dynamics.urdf_gravity import GRAVITY, SMALL_ARM_MODEL_NAME, validate_output_axes, vector

STATIC = Path(__file__).resolve().parent / "gravity_view"


class PoseViewer:
    def __init__(self, model, calibration, live, port, axes=(5,)):
        self.model, self.live = model, live
        self.axes = validate_output_axes(axes)
        self.lock, self.deadline = threading.Lock(), None
        self.state = self.blank_state("waiting for all six axes")
        self.metadata = dict(robot=model.name, small_arm=model.name == SMALL_ARM_MODEL_NAME,
            live=live, output_joints=[f"J{i}" for i in self.axes], moving_mass_kg=model.moving_mass,
            gravity_base_m_s2=list(GRAVITY), links=[dict(name=link["name"], color=link["color"],
            scale=link["scale"], visual=link["visual"], mesh=f"/mesh/{i}" if link["mesh"] else None)
            for i, link in enumerate(model.links)])
        if calibration is not None:
            self.metadata.update(zero=calibration["encoder_zero_rad"], signs=calibration["position_sign"])
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def respond(self, data, mime, status=200):
                self.send_response(status)
                self.send_header("Content-Type", mime)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                try:
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def json_response(self, value, status=200):
                self.respond(json.dumps(value, ensure_ascii=False, allow_nan=False).encode("utf-8"),
                             "application/json; charset=utf-8", status)

            def do_GET(self):
                request = urlsplit(self.path)
                if request.path == "/":
                    self.respond((STATIC / "index.html").read_bytes(), "text/html; charset=utf-8")
                elif request.path == "/viewer.js":
                    self.respond((STATIC / "viewer.js").read_bytes(), "text/javascript; charset=utf-8")
                elif request.path == "/model":
                    self.json_response(owner.metadata)
                elif request.path == "/state":
                    self.json_response(owner.snapshot())
                elif request.path == "/preview":
                    if owner.live:
                        self.json_response({"error": "preview disabled in live mode"}, 403)
                        return
                    try:
                        q = vector(parse_qs(request.query)["q"][0].split(","), 6)
                        owner.publish(dict(owner.model.public_pose(q, owner.axes), valid=True, reason="",
                                           source="offline", encoder_rad=None))
                        self.json_response(owner.snapshot())
                    except (ValueError, KeyError):
                        self.json_response({"error": "six finite q angles required"}, 400)
                elif request.path.startswith("/mesh/"):
                    try:
                        index = int(request.path.removeprefix("/mesh/"))
                        if not 0 <= index < len(owner.model.links):
                            raise ValueError()
                        mesh = owner.model.links[index]["mesh"]
                        if mesh is None:
                            raise ValueError()
                        self.respond(mesh.read_bytes(), "application/octet-stream")
                    except (ValueError, OSError):
                        self.json_response({"error": "mesh unavailable"}, 404)
                else:
                    self.json_response({"error": "not found"}, 404)

        self.server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        self.port = self.server.server_address[1]
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def publish(self, state, expires_in=None):
        with self.lock:
            self.state = state
            self.deadline = None if expires_in is None else time.monotonic()+max(0.0, expires_in)

    def snapshot(self):
        with self.lock:
            if self.deadline is not None and time.monotonic() >= self.deadline:
                return self.blank_state("live sample expired")
            return self.state

    def blank_state(self, reason):
        return dict(valid=False, reason=reason, source="live" if self.live else "offline",
                    **{f"j{i}_hold_nm": None for i in self.axes},
                    q_rad=None, encoder_rad=None, transforms=None)

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
