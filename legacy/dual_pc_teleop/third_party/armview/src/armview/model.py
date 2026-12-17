"""MuJoCo 模型封装：加载 MJCF、写关节角、取连杆位姿。

这一层只认识 MuJoCo，不认识串口、帧协议、标定配置——任何数据源
（串口 / CAN / 回放 / 假数据）都能驱动同一个模型。
"""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np

PKG_ROOT = Path(__file__).resolve().parent
MODEL_DIR = PKG_ROOT / "models"
DEFAULT_MODEL = MODEL_DIR / "arm_v7" / "arm_v7_scene.xml"

JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
GRIPPER_JOINTS = ("finger_l", "finger_r")
GRIPPER_ACTUATORS = ("grip_l", "grip_r")


def default_model() -> Path:
    """默认模型：环境变量 ARMVIEW_MODEL 优先，否则用包内自带的 arm_v7。"""
    override = os.environ.get("ARMVIEW_MODEL")
    return Path(override).expanduser() if override else DEFAULT_MODEL


class ArmModel:
    """包一层 MuJoCo，只做位姿可视化需要的几件事。"""

    def __init__(self, xml: Path | str | None = None):
        import mujoco  # 延迟导入：只做协议/配置的模块不必装 MuJoCo

        self._mj = mujoco
        self.path = Path(xml).expanduser() if xml else default_model()
        if not self.path.is_file():
            raise FileNotFoundError(f"找不到 MJCF 模型 {self.path}")
        self.model = mujoco.MjModel.from_xml_path(str(self.path))
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)

        self.joint_names = [
            mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, j)
            for j in range(self.model.njnt)
        ]
        self.arm_joints = tuple(self.joint_names[:6])
        if len(self.arm_joints) != 6:
            raise RuntimeError(f"期望 6 个关节，模型里是 {self.model.njnt} 个")

        self.joint_qadr = {n: int(self.model.jnt_qposadr[self._jid(n)]) for n in self.arm_joints}
        self.joint_dofadr = {n: int(self.model.jnt_dofadr[self._jid(n)]) for n in self.arm_joints}

        self.has_gripper = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_JOINT, GRIPPER_JOINTS[0]) >= 0
        self.grip_qadr = ([int(self.model.jnt_qposadr[self._jid(n)]) for n in GRIPPER_JOINTS]
                          if self.has_gripper else [])
        self.grip_act = ([self._aid(n) for n in GRIPPER_ACTUATORS]
                         if self.has_gripper else [])

        self.lo, self.hi = self._ranges()
        self.has_range = bool(np.any(self.hi > self.lo))

    # ---------------- 内部 ----------------
    def _jid(self, name: str) -> int:
        return self._mj.mj_name2id(self.model, self._mj.mjtObj.mjOBJ_JOINT, name)

    def _aid(self, name: str) -> int:
        return self._mj.mj_name2id(self.model, self._mj.mjtObj.mjOBJ_ACTUATOR, name)

    def _ranges(self) -> tuple[np.ndarray, np.ndarray]:
        lo, hi = [], []
        for j in range(6):
            r = self.model.jnt_range[j]
            lo.append(float(r[0]))
            hi.append(float(r[1]))
        lo_a, hi_a = np.array(lo), np.array(hi)
        # 无范围的关节（如连续关节）给一个软范围，方便可视化/限幅
        lo_a[hi_a <= lo_a], hi_a[hi_a <= lo_a] = -3.0, 3.0
        return lo_a, hi_a

    # ---------------- 对外 ----------------
    def set_arm_qpos(self, q) -> None:
        """写六轴关节角并把速度清零（位姿镜像语义：只跟随，不做动力学）。"""
        q = np.asarray(q, dtype=float)
        if q.shape != (6,):
            raise ValueError(f"需要 6 个关节角，收到 {q.shape}")
        for i, name in enumerate(self.arm_joints):
            self.data.qpos[self.joint_qadr[name]] = q[i]
            self.data.qvel[self.joint_dofadr[name]] = 0.0

    def forward(self) -> None:
        self._mj.mj_forward(self.model, self.data)

    def step(self, n: int = 1) -> None:
        for _ in range(n):
            self._mj.mj_step(self.model, self.data)

    def set_joints(self, q) -> None:
        """兼容旧接口：写关节角 + forward。"""
        self.set_arm_qpos(q)
        self.forward()

    def clamp(self, q) -> np.ndarray:
        return np.clip(np.asarray(q, dtype=float), self.lo, self.hi)

    def outside(self, q) -> list[str]:
        q = np.asarray(q, dtype=float)
        return [self.arm_joints[i] for i in range(6)
                if not (self.lo[i] - 1e-9 <= q[i] <= self.hi[i] + 1e-9)]

    def poses(self) -> np.ndarray:
        """每个 body 的世界位姿，形状 (nbody, 7) = [x, y, z, qw, qx, qy, qz]。"""
        return np.concatenate([self.data.xpos, self.data.xquat], axis=1)
