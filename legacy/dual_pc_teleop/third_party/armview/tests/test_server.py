"""HTTP 服务单测：端点契约、404、静态页、夹爪降级。

这些用例是“页面别悄悄坏掉”的安全网：字段缺失、body 数量变化都会被抓到。
"""

from __future__ import annotations

import json
import urllib.error
import urllib.request

import pytest
from armview import DEFAULT_MODEL, ArmModel, PoseServer, PoseSession
from armview.server import STATIC_DIR


@pytest.fixture()
def server():
    session = PoseSession(ArmModel())
    session.feed([0.0, 0.1, -0.2, 0.3, 0.0, 0.0])
    session.step_once()
    srv = PoseServer(session, port=0).start()
    yield srv
    srv.stop()


def _get(url: str) -> bytes:
    with urllib.request.urlopen(url, timeout=30) as resp:
        return resp.read()


def _json(url: str) -> dict:
    return json.loads(_get(url))


def test_state_contract(server):
    state = _json(server.url + "/state")
    assert set(state) >= {
        "joints", "raw", "tau", "grip_open", "has_gripper", "grip_l", "grip_r",
        "serial_ok", "serial_msg", "port", "source", "frames", "rate",
    }
    assert len(state["joints"]) == 6
    assert len(state["tau"]) == 6


def test_state_carries_title(server):
    assert _json(server.url + "/state")["title"] == "armview"


def test_custom_title_is_served():
    session = PoseSession(ArmModel())
    srv = PoseServer(session, port=0, title="arm-pc-sim · CAN 主从仿真").start()
    try:
        assert _json(srv.url + "/state")["title"] == "arm-pc-sim · CAN 主从仿真"
    finally:
        srv.stop()


def test_pose_contract(server):
    poses = _json(server.url + "/pose")["b"]
    assert len(poses) == server.session.model.model.nbody
    assert all(len(row) == 7 for row in poses)


def test_scene_contract(server):
    scene = _json(server.url + "/scene.json")
    assert scene["nbody"] == len(scene["bodies"])
    assert len(scene["geoms"]) >= 1
    assert scene["nq"] >= 6


def test_index_served(server):
    if not (STATIC_DIR / "index.html").is_file():
        pytest.skip("前端未构建（先 npm run build）")
    body = _get(server.url + "/")
    assert b"<html" in body.lower()


def test_gripper_reports_absent(server):
    payload = _json(server.url + "/gripper?open=1")
    assert payload["ok"] is False


def test_gripper_toggles_with_gripper_model():
    srv = PoseServer(PoseSession(ArmModel(DEFAULT_MODEL.parent / "arm_v7_gripper.xml")),
                     port=0).start()
    try:
        assert _json(srv.url + "/gripper?open=0") == {"ok": True, "grip_open": False}
        assert _json(srv.url + "/gripper?open=1") == {"ok": True, "grip_open": True}
    finally:
        srv.stop()


def test_unknown_path_is_404(server):
    with pytest.raises(urllib.error.HTTPError) as exc:
        _get(server.url + "/nope")
    assert exc.value.code == 404


def test_static_path_traversal_blocked(server):
    with pytest.raises(urllib.error.HTTPError) as exc:
        _get(server.url + "/../pyproject.toml")
    assert exc.value.code == 404
