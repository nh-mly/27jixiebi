"""ArmModel 单测：默认模型、关节角写入、连杆位姿、范围。"""

from __future__ import annotations

import numpy as np
import pytest
from armview import DEFAULT_MODEL, ArmModel, default_model


@pytest.fixture(scope="module")
def model() -> ArmModel:
    return ArmModel()


def test_default_model_is_bundled():
    assert default_model().is_file()
    assert default_model().name == "arm_v7_scene.xml"


def test_gripper_model_variant():
    gripper = ArmModel(DEFAULT_MODEL.parent / "arm_v7_gripper.xml")
    assert gripper.has_gripper is True
    assert gripper.model.njnt == 8
    assert len(gripper.grip_qadr) == 2


def test_model_has_six_arm_joints(model):
    assert model.arm_joints == ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
    assert model.has_gripper is False
    assert model.model.njnt == 6


def test_set_arm_qpos_and_forward(model):
    q = np.array([0.1, -0.2, 0.3, -0.4, 0.5, -0.6])
    model.set_arm_qpos(q)
    model.forward()
    assert np.allclose(model.data.qpos[:6], q)
    assert np.allclose(model.data.qvel[:6], 0.0)


def test_poses_shape(model):
    model.set_arm_qpos(np.zeros(6))
    model.forward()
    poses = model.poses()
    assert poses.shape == (model.model.nbody, 7)


def test_ranges_and_clamp(model):
    assert model.has_range
    clamped = model.clamp(np.array([99.0] * 6))
    assert np.all(clamped <= model.hi + 1e-9)
    assert set(model.outside(np.array([99.0] * 6))) == set(model.arm_joints)


def test_missing_model_raises(tmp_path):
    with pytest.raises(FileNotFoundError):
        ArmModel(tmp_path / "nope.xml")
