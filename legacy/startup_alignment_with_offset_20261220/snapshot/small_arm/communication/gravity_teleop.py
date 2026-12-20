"""UART7 follower driven by the gravity loop's existing CAN samples.

Only this worker owns the DAP stream. It never opens or commands the small-arm
bus. Feedback timeouts and command framing match teleop_master.
"""
import json
import re
import sys
import threading
import time

from communication.daplink_serial import HorcoStream, frame_0302, select_port
from communication.protocol import FeedbackDecoder
from communication.gripper import GripperKeyboard, RELEASE, buttons as gripper_buttons
from communication.teleop_master import (FOLLOW_WINDOW_RAD, MAGIC_BUTTON, MAX_BIG_AGE,
                                         MAX_SMALL_AGE, ROOT)
from control.alignment import firmware_limits, validate_targets

ALIGN_BUTTON = 0x5A


class GravityTeleop:
    def __init__(self, mapping, joints, *, send=False, port=None, rate=25.0,
                 gripper_keyboard=False, gripper_only=False,
                 stream_factory=None, alignment_mapping=None):
        self.mapping, self.joints = alignment_mapping or mapping, tuple(joints)
        self.send, self.port, self.rate = send, port, rate
        self.stream_factory = stream_factory or HorcoStream
        self.gripper_keyboard, self.gripper_only = gripper_keyboard, gripper_only
        if gripper_only and (not gripper_keyboard or joints):
            raise ValueError("gripper-only mode requires keyboard and no arm axes")
        self.keyboard = None
        self.alignment_mapping = alignment_mapping
        self.align_target = None
        self.align_started = None
        self.align_probe = None
        self.align_capable = False
        self.align_ack_state = None
        self.align_sequences = set()
        self._acks = bytearray()
        self.align_phase = "pending" if alignment_mapping is not None else "off"
        if alignment_mapping is not None:
            if gripper_only or not joints:
                raise ValueError("启动对齐需要选择大臂运动轴")
            self.align_limits, self.align_window, self.align_speed, self.align_tol = firmware_limits()
        self.mask = sum(1 << joint for joint in self.joints)
        self.decoder = FeedbackDecoder()
        self.stream = self.thread = None
        self.latest_big = None
        self.big_time = 0.0
        self.small_start = self.big_start = None
        self.failure = None
        self.sent = self.sequence = 0
        self.next_send = self.next_print = 0.0
        self._sample = None
        self._lock = threading.Lock()
        self._stop = threading.Event()

    def start(self):
        if self.gripper_keyboard:
            self.keyboard = GripperKeyboard()
        defaults = json.loads((ROOT / "config/daplink.yaml").read_text(encoding="utf-8-sig"))
        from serial.tools.list_ports import comports
        port = select_port(comports(), self.port or defaults["port"])
        self.stream = self.stream_factory(port, int(defaults["baud"]))
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            self._receive()
            if self.latest_big is not None and self.latest_big.valid_mask == 0x3F:
                break
            time.sleep(.005)
        self._check_big(time.monotonic())
        if self.alignment_mapping is not None:
            print(f"ALIGN：先以{self.align_speed:g}rad/s对齐到 sign*small+zero，完成后增量跟随。\n"
                  f"ALIGN mapping: {self.alignment_mapping.describe()}\n"
                  "软限位/窗口取自本地固件源码，板端须烧录同一版本；对齐期间请保持小臂姿态。", flush=True)
        print(f"TELEOP {'SEND' if self.send else 'PREVIEW'}: {port} | "
              f"CAN={self.joints} rate={self.rate:g}Hz | relative | {self.mapping.describe()}\n"
              + ("仅控制夹爪，不读取小臂 CAN。" if self.gripper_only else
                 "等待小臂升力完成后记录两臂起点；大臂沿用固件窗口及现有保护。"), flush=True)
        if self.keyboard is not None:
            print("GRIPPER 位置控制：O 打开到0rad、C 闭合到2rad、空格保持当前位置、Ctrl+C 释放后退出。\n"
                  "GRIPPER 请求：保持当前位置" + ("（预览，不发送）" if not self.send else ""), flush=True)
        self.thread = threading.Thread(target=self._run, name="gravity-teleop", daemon=True)
        self.thread.start()

    def update(self, sample):
        # Copy only the latest validated pose; never queue historical motions.
        pose = tuple(sample["encoder_rad"])
        captured_at = time.monotonic() - max(sample["ages_s"])
        with self._lock:
            self._sample = pose, captured_at

    def _receive(self):
        while True:
            chunk = self.stream.read_available()
            if not chunk:
                break
            now = time.monotonic()
            for latest in self.decoder.feed(chunk, now):
                self.latest_big, self.big_time = latest, now
            if self.alignment_mapping is not None:
                self._acks.extend(chunk)
                while b"\r\n" in self._acks:
                    line, _, rest = self._acks.partition(b"\r\n")
                    self._acks = bytearray(rest)
                    match = re.search(rb"CMD7_OK seq=(\d+) count=\d+ align=(\d+)$", line)
                    if match:
                        seq, state = map(int, match.groups())
                        if seq == self.align_probe:
                            self.align_capable = True
                        if seq in self.align_sequences:
                            self.align_ack_state = state
                if len(self._acks) > 4096:
                    del self._acks[:-128]

    def _check_big(self, now):
        if self.latest_big is None or now - self.big_time > MAX_BIG_AGE:
            raise OSError("大臂遥测中断超过 0.5 秒，已停止发送")
        if self.latest_big.valid_mask != 0x3F:
            raise OSError(f"大臂遥测 valid_mask=0x{self.latest_big.valid_mask:02X}，已停止发送")
        if self.latest_big.feedback.state == "fault":
            raise OSError(f"大臂故障 fault={self.latest_big.feedback.fault_code}，已停止发送")

    def _write(self, target, mask, action=None, align=False):
        self.sequence = (self.sequence + 1) & 0xFF
        buttons = ((0, 0, 0, 0, mask, MAGIC_BUTTON) if action is None
                   else gripper_buttons(action, mask))
        if align:
            buttons = (*buttons[:3], ALIGN_BUTTON, *buttons[4:])
        packet = frame_0302(self.sequence, target, buttons)
        if self.stream.write(packet) != len(packet):
            raise OSError("0x0302 帧写入不完整")
        self.sent += 1
        return self.sequence

    def _alignment(self, small, actual, now):
        if self.align_target is None:
            self.align_target = tuple(self.alignment_mapping.apply(small))
            errors = validate_targets(actual, self.align_target, self.joints,
                                      self.align_limits, self.align_window)
            print("ALIGN TARGET: " + " ".join(
                f"CAN{i}={self.align_target[i]:+.4f}" for i in self.joints), flush=True)
            if errors:
                detail = " / ".join(errors)
                if self.send:
                    raise OSError("启动对齐不可达，未发送六轴目标：" + detail)
                print("ALIGN PREVIEW 不可达：" + detail, flush=True)
            self.align_phase = "aligning"
            self.align_started = now
        if self.send and not self.align_capable:
            if self.align_probe is None:
                # Probe with mask=0; old firmware cannot move any arm axis from this frame.
                self.align_probe = self._write([0.0]*6, 0, align=True)
            elif now - self.align_started > 1.0:
                raise OSError("固件未返回align能力字段，未发送六轴对齐目标；请先更新固件")
            return self.align_target, True, False
        if self.align_ack_state == 3:
            raise OSError("板端拒绝对齐目标：请检查实机起点、软限位与会话窗口")
        if self.send and self.align_ack_state == 2 and all(
                abs(actual[i]-self.align_target[i]) <= self.align_tol for i in self.joints):
            # Freeze small pose while aligning. Rebase both arms at completion so
            # any hand movement during alignment cannot introduce a target step.
            self.small_start = tuple(small)
            self.big_start = tuple(actual)
            self.align_phase = "done"
            print("ALIGN DONE：已到达低速参考及实测容差，重新记录两臂起点，切换增量跟随。", flush=True)
            return list(actual), False, True
        return self.align_target, True, True

    def _tick(self):
        self._receive()
        now = time.monotonic()
        self._check_big(now)
        actual = self.latest_big.feedback.actual_rad
        align = False
        can_send = True
        if not self.gripper_only:
            with self._lock:
                sample = self._sample
            if sample is None:
                return
            small, captured_at = sample
            if now - captured_at > MAX_SMALL_AGE:
                raise OSError("小臂反馈超过 0.20 秒，已停止发送")
            if self.small_start is None:
                self.small_start, self.big_start = small, tuple(actual)
                print("TELEOP START: " + " ".join(
                    f"CAN{i} small={small[i]:+.4f} big={actual[i]:+.4f}" for i in self.joints), flush=True)
            mapped = [self.big_start[i] + self.mapping.sign[i] * (small[i] - self.small_start[i])
                      for i in range(6)]
            if self.alignment_mapping is not None and self.align_phase != "done":
                mapped, align, can_send = self._alignment(small, actual, now)
        if self.keyboard is not None:
            self.keyboard.poll()
        if self.send and can_send and now >= self.next_send and not self._stop.is_set():
            target = list(actual)
            for joint in self.joints:
                target[joint] = mapped[joint]
            seq = self._write(target, self.mask, self.keyboard.action if self.keyboard is not None else None,
                              align=align)
            if align:
                self.align_sequences.add(seq)
            self.next_send = now + 1.0 / self.rate
        if not self.gripper_only and now >= self.next_print:
            print("TELEOP: " + " | ".join(
                f"CAN{i} 小臂={small[i]:+.4f} 目标={mapped[i]:+.4f} 大臂={actual[i]:+.4f}"
                + (f" [超过±{FOLLOW_WINDOW_RAD:g}窗口，固件限幅]"
                   if abs(mapped[i]-self.big_start[i]) > FOLLOW_WINDOW_RAD else "")
                for i in self.joints), flush=True)
            self.next_print = now + .25

    def _run(self):
        try:
            while not self._stop.is_set():
                self._tick()
                self._stop.wait(.002)
        except Exception as exc:
            self.failure = str(exc)
            status = "夹爪控制已停止。" if self.gripper_only else "小臂补偿继续，Ctrl+C 退出。"
            print(f"TELEOP STOP: {exc}；{status}", file=sys.stderr, flush=True)
        finally:
            # Same stream owner releases position output, including on receive/sample faults.
            # mask=0 must not refresh any six-axis target or its timeout.
            if self.send and self.keyboard is not None and self.stream is not None:
                self.keyboard.release()
                try:
                    self._write([0.0]*6, 0, RELEASE)
                except Exception as exc:
                    print(f"GRIPPER 释放发送失败：{exc}；板端沿用150ms超时保持当前位置。",
                          file=sys.stderr, flush=True)

    def close(self):
        self._stop.set()
        if self.thread is not None:
            self.thread.join()
        if self.stream is not None:
            self.stream.close()
            self.stream = None
            print(f"TELEOP CLOSED: sent={self.sent}；大臂沿用固件 150ms 超时保持。", flush=True)
