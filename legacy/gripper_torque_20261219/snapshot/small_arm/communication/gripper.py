"""Console gripper input and the existing 0x0302 button fields."""
import os
import sys

ZERO, OPEN, CLOSE = 0, 1, 2
GRIPPER_MAGIC = 0xA6
CONTROL_MAGIC = 0xA5
LABELS = {ZERO: "零力矩", OPEN: "打开", CLOSE: "闭合"}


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
        self.action = ZERO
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
            action = {"o": OPEN, "c": CLOSE, " ": ZERO}.get(key.lower())
            if action is not None and action != self.action:
                self.action = action
                print(f"GRIPPER 请求：{LABELS[action]}", flush=True)

    def zero(self):
        self.action = ZERO
