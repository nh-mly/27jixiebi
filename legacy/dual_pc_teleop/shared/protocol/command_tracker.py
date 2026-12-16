"""Session, sequence and freshness checks for received arm commands."""

from collections import deque


class CommandTracker:
    def __init__(self, timeout_s, joint_mask, *, allow_new_release=False):
        self.timeout_s = timeout_s
        self.joint_mask = joint_mask
        self.allow_new_release = allow_new_release
        self.session = None
        self.sequence = None
        self.current = None
        self.received_at = None
        self.retired = deque(maxlen=64)

    def active(self, now):
        if self.current is None or not 0 <= now - self.received_at < self.timeout_s:
            return None
        return self.current

    def clear(self):
        # Keep sequence history when the serial port reconnects.
        self.current = None

    def submit(self, command, now):
        if command.requested and command.joint_mask & ~self.joint_mask:
            return False
        if command.session_id == self.session:
            delta = (command.sequence - self.sequence) & 0xFFFFFFFF
            if not 0 < delta < 0x80000000:
                return False
        else:
            if (command.session_id in self.retired or self.active(now)
                    or (self.session is not None and not command.requested and not self.allow_new_release)):
                return False
            if self.session is not None:
                self.retired.append(self.session)
            self.session = command.session_id
        self.sequence = command.sequence
        self.received_at = now
        self.current = command if command.requested else None
        return True
