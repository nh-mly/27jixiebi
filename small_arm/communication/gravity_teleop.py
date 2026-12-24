"""UART7 follower driven by the gravity loop's existing CAN samples.

Only this worker owns the DAP stream. It never opens or commands the small-arm
bus. Feedback timeouts and command framing match teleop_master.
"""
import json
import math
import sys
import threading
import time

from communication.daplink_serial import HorcoStream, frame_0302, select_port
from communication.protocol import FeedbackDecoder
from communication.payload import PayloadClient, PROFILES
from communication.gripper import GripperKeyboard, RELEASE, buttons as gripper_buttons
from communication.teleop_master import (MAGIC_BUTTON, MAX_BIG_AGE,
                                         MAX_SMALL_AGE, ROOT, pump_big)


class GravityTeleop:
    def __init__(self, mapping, joints, *, send=False, port=None, rate=60.0,
                 gripper_keyboard=False, gripper_only=False,
                 stream_factory=None, payload="empty"):
        self.mapping, self.joints = mapping, tuple(joints)
        self.send, self.port, self.rate = send, port, rate
        self.stream_factory = stream_factory or HorcoStream
        if payload not in PROFILES:
            raise ValueError("payload must be empty or 2kg")
        self.payload = payload
        self.boot_id = None
        self.gripper_keyboard, self.gripper_only = gripper_keyboard, gripper_only
        if gripper_only and (not gripper_keyboard or joints):
            raise ValueError("gripper-only mode requires keyboard and no arm axes")
        self.keyboard = None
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
        if self.send and self.joints:
            PayloadClient(self.stream, self.payload, self._receive_data).select()
            print(f"PAYLOAD 已确认：{self.payload}", flush=True)
        elif not self.gripper_only:
            print(f"PAYLOAD 预览选择：{self.payload}（不写入大臂）", flush=True)
        self.boot_id = self.latest_big.boot_id
        print(f"TELEOP {'SEND' if self.send else 'PREVIEW'}: {port} | "
              f"CAN={self.joints} rate={self.rate:g}Hz | relative | {self.mapping.describe()}\n"
              + ("仅控制夹爪，不读取小臂 CAN。" if self.gripper_only else
                 "等待小臂升力完成后记录两臂起点；大臂沿用关节软限位及现有保护。"), flush=True)
        if self.keyboard is not None:
            print("GRIPPER 位置控制：O 打开、C 闭合，达到各自板端反馈力矩阈值后保持（默认均0.1N·m）；空格保持当前位置、Ctrl+C 释放后退出。\n"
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
        latest, when = pump_big(self.stream, self.decoder)
        if latest is not None:
            self.latest_big, self.big_time = latest, when

    def _receive_data(self, data):
        now = time.monotonic()
        for message in self.decoder.feed(data, now):
            self.latest_big, self.big_time = message, now

    def _check_big(self, now):
        if self.boot_id is not None and self.latest_big is not None and self.latest_big.boot_id != self.boot_id:
            raise OSError("大臂已重启，负载选择需重新确认，已停止跟随")
        if self.latest_big is None or now - self.big_time > MAX_BIG_AGE:
            raise OSError("大臂遥测中断超过 0.5 秒，已停止发送")
        if self.latest_big.valid_mask != 0x3F:
            raise OSError(f"大臂遥测 valid_mask=0x{self.latest_big.valid_mask:02X}，已停止发送")
        if self.latest_big.feedback.state == "fault":
            raise OSError(f"大臂故障 fault={self.latest_big.feedback.fault_code}，已停止发送")

    def _write(self, target, mask, action=None):
        self.sequence = (self.sequence + 1) & 0xFF
        buttons = ((0, 0, 0, 0, mask, MAGIC_BUTTON) if action is None
                   else gripper_buttons(action, mask))
        if mask:
            buttons = (*buttons[:2], 0xB2, PROFILES[self.payload], *buttons[4:])
        packet = frame_0302(self.sequence, target, buttons)
        if self.stream.write(packet) != len(packet):
            raise OSError("0x0302 帧写入不完整")
        self.sent += 1

    def _tick(self):
        self._receive()
        now = time.monotonic()
        self._check_big(now)
        actual = self.latest_big.feedback.actual_rad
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
        if self.keyboard is not None:
            self.keyboard.poll()
        if self.send and now >= self.next_send and not self._stop.is_set():
            target = list(actual)
            for joint in self.joints:
                target[joint] = mapped[joint]
            self._write(target, self.mask, self.keyboard.action if self.keyboard is not None else None)
            # Keep the original schedule despite wake-up jitter. Skip missed
            # slots after a slow write instead of sending a catch-up burst.
            period = 1.0 / self.rate
            self.next_send = (self.next_send or now) + period
            finished = time.monotonic()
            if self.next_send <= finished:
                self.next_send += (math.floor((finished - self.next_send) / period) + 1) * period
        if not self.gripper_only and now >= self.next_print:
            print("TELEOP: " + " | ".join(
                f"CAN{i} 小臂={small[i]:+.4f} 目标={mapped[i]:+.4f} 大臂={actual[i]:+.4f}"
                for i in self.joints), flush=True)
            self.next_print = now + .25

    def _run(self):
        try:
            while not self._stop.is_set():
                self._tick()
                delay = .002
                if self.send and self.next_send:
                    delay = max(0.0, min(delay, self.next_send - time.monotonic()))
                self._stop.wait(delay)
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
