"""PoseSession 单测：feed 语义、状态、夹爪、快照形状。"""

from __future__ import annotations

import pytest
from armview import DEFAULT_MODEL, ArmModel, PoseSession


@pytest.fixture()
def session() -> PoseSession:
    return PoseSession(ArmModel(), hz=1000.0)   # 手动 step_once，不起线程


def test_feed_and_snapshot(session):
    session.feed([0.1, -0.2, 0.3, -0.4, 0.5, -0.6],
                 tau=[1, 2, 3, 4, 5, 6],
                 raw=[0.1] * 6,
                 source="can")
    session.step_once()
    snap = session.snapshot()

    assert snap["joints"] == [0.1, -0.2, 0.3, -0.4, 0.5, -0.6]
    assert snap["tau"] == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
    assert snap["source"] == "can"
    assert snap["frames"] == 1
    assert snap["has_gripper"] is False
    assert snap["grip_l"] == 0.0


def test_feed_rejects_wrong_shape(session):
    with pytest.raises(ValueError):
        session.feed([0.0] * 5)


def test_status_roundtrip(session):
    session.set_status(True, "已连接 /dev/ttyUSB0", port="/dev/ttyUSB0", source="serial")
    snap = session.snapshot()
    assert snap["serial_ok"] is True
    assert snap["serial_msg"] == "已连接 /dev/ttyUSB0"
    assert snap["port"] == "/dev/ttyUSB0"
    assert snap["source"] == "serial"


def test_gripper_model_toggle_and_state():
    session = PoseSession(ArmModel(DEFAULT_MODEL.parent / "arm_v7_gripper.xml"))
    assert session.snapshot()["has_gripper"] is True
    assert session.toggle_gripper() is False        # 张开 -> 合拢
    assert session.snapshot()["grip_open"] is False
    assert session.toggle_gripper() is True
    session.step_once()
    assert 0.0 <= session.snapshot()["grip_l"] <= 0.03


def test_step_once_is_stable_without_thread(session):
    session.feed([0.2] * 6)
    for _ in range(10):
        session.step_once()
    assert session.snapshot()["joints"] == [0.2] * 6
