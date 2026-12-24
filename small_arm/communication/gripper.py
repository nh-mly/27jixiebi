"""Console gripper input and the existing 0x0302 button fields."""
import os
import sys

HOLD, OPEN, CLOSE, RELEASE = 0, 1, 2, 3
GRIPPER_MAGIC = 0xA7  # Position mode; archived torque mode used 0xA6.
CONTROL_MAGIC = 0xA5
LABELS = {HOLD: "保持当前位置", OPEN: "打开，达到板端打开力矩阈值后保持", CLOSE: "闭合，达到板端闭合力矩阈值后保持"}


def buttons(action, mask):
    return action, GRIPPER_MAGIC, 0, 0, mask, CONTROL_MAGIC


class GripperKeyboard:
    def __init__(self, console=None):
        if console is None:
            if os.name != "nt" or not sys.stdin.isatty():
                raise OSError("键盘夹爪需要 Windows 交互终端，请在 PowerShell 中运行")
            import msvcrt
            console = msvcrt
        self.console = console
        self.action = HOLD
        self.payload_request = None
        self._extended = False

    def poll(self):
        while self.console.kbhit():
            key = self.console.getwch()
            if self._extended:
                self._extended = False
                continue
            if key in ("\x00", "\xe0"):
                self._extended = True
                continue
            if key == "\x03":
                import _thread
                _thread.interrupt_main()
                return
            profile = {"e": "empty", "l": "2kg"}.get(key.lower())
            if profile is not None:
                self.payload_request = profile
                continue
            action = {"o": OPEN, "c": CLOSE, " ": HOLD}.get(key.lower())
            if action is not None and action != self.action:
                self.action = action
                print(f"GRIPPER 请求：{LABELS[action]}", flush=True)

    def release(self):
        self.action = RELEASE
