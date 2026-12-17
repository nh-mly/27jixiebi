"""位姿会话：**唯一**持有 MuJoCo 状态的对象。

设计约束（很重要）：

* MuJoCo 的 `MjModel` / `MjData` 不是线程安全的，只能有一个写者。
  这里由会话自己在固定频率的循环里写；HTTP 线程、桌面窗口都只读快照。
* 会话不认识数据来源：串口、CAN、回放、假数据都通过 `feed()` 推进来。
* 网页端要的 `/state` 与 `/pose`、桌面窗口要的 `qpos`，都从同一个快照出。
"""

from __future__ import annotations

import threading
import time

import numpy as np

from .model import ArmModel

OPEN_POS = 0.028        # 夹爪张开（米）
CLOSE_POS = 0.0         # 夹爪合拢
DEFAULT_HZ = 60.0
GRIP_SPEED = 0.15       # 夹爪速度上限，米/秒


class PoseSession:
    """六轴臂的位姿状态机。"""

    def __init__(self, model: ArmModel, hz: float = DEFAULT_HZ,
                 grip_speed: float = GRIP_SPEED):
        self.model = model
        self.hz = float(hz)
        self.grip_speed = float(grip_speed)

        self._lock = threading.RLock()
        self._q = np.zeros(6)
        self._raw = np.zeros(6)
        self._tau = np.zeros(6)
        self._grip_open = True
        self._target_grip = OPEN_POS if self._grip_open else CLOSE_POS
        self._status = {"ok": False, "message": "未连接", "port": "", "source": ""}
        self._frames = 0
        self._rate = 0.0
        self._running = False
        self._thread: threading.Thread | None = None

    # ---------------- 数据入口（任何数据源调用） ----------------
    def feed(self, q, tau=None, raw=None, source: str | None = None) -> None:
        q = np.asarray(q, dtype=float)
        if q.shape != (6,):
            raise ValueError(f"需要 6 个关节角，收到 {q.shape}")
        with self._lock:
            self._q = q
            if tau is not None:
                self._tau = np.asarray(tau, dtype=float).reshape(6)
            if raw is not None:
                self._raw = np.asarray(raw, dtype=float).reshape(6)
            if source is not None:
                self._status["source"] = str(source)
            self._frames += 1

    def set_status(self, ok: bool, message: str | None = None,
                   port: str | None = None, source: str | None = None) -> None:
        with self._lock:
            self._status["ok"] = bool(ok)
            if message is not None:
                self._status["message"] = str(message)
            if port is not None:
                self._status["port"] = str(port)
            if source is not None:
                self._status["source"] = str(source)

    def set_gripper(self, open_: bool) -> None:
        with self._lock:
            self._grip_open = bool(open_)

    def toggle_gripper(self) -> bool:
        with self._lock:
            self._grip_open = not self._grip_open
            return self._grip_open

    # ---------------- 循环 ----------------
    def start(self) -> PoseSession:
        if self._running:
            return self
        self._running = True
        self._thread = threading.Thread(target=self.run, name="armview-session", daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def __enter__(self) -> PoseSession:
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    def run(self) -> None:
        """固定频率循环；可在测试里直接调用 step_once，不必起线程。"""
        dt = 1.0 / self.hz
        next_t = time.perf_counter()
        n = 0
        t0 = time.perf_counter()
        while self._running:
            self.step_once()
            n += 1
            now = time.perf_counter()
            if now - t0 > 0.5:
                with self._lock:
                    self._rate = n / (now - t0)
                n = 0
                t0 = now
            next_t += dt
            sleep = next_t - time.perf_counter()
            if sleep > 0:
                time.sleep(sleep)

    def step_once(self) -> None:
        """推进一帧：机械臂按目标角写死，夹爪按速度上限趋近目标，物理只用于夹爪。"""
        with self._lock:
            q = self._q.copy()
            want_open = self._grip_open
        goal = OPEN_POS if want_open else CLOSE_POS
        step = self.grip_speed / self.hz
        self._target_grip += max(-step, min(step, goal - self._target_grip))

        self.model.set_arm_qpos(q)
        for act in self.model.grip_act:
            self.model.data.ctrl[act] = self._target_grip
        for _ in range(2):
            self.model.step()
            self.model.set_arm_qpos(q)     # 物理步进后仍按真机写死

    # ---------------- 读取 ----------------
    def poses(self) -> np.ndarray:
        with self._lock:
            return self.model.poses()

    def snapshot(self) -> dict:
        with self._lock:
            q = self._q.copy()
            raw = self._raw.copy()
            tau = self._tau.copy()
            status = dict(self._status)
            grip_open = self._grip_open
            frames = self._frames
            rate = self._rate
            grip = [float(self.model.data.qpos[a]) for a in self.model.grip_qadr]
        return {
            "joints": [float(v) for v in q],
            "raw": [float(v) for v in raw],
            "tau": [float(v) for v in tau],
            "grip_open": bool(grip_open),
            "has_gripper": bool(self.model.has_gripper),
            "grip_l": grip[0] if grip else 0.0,
            "grip_r": grip[1] if len(grip) > 1 else 0.0,
            "serial_ok": bool(status["ok"]),
            "serial_msg": str(status["message"]),
            "port": str(status["port"]),
            "source": str(status["source"]),
            "frames": int(frames),
            "rate": float(rate),
        }
