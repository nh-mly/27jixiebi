"""Target expiry in the follower's local monotonic clock."""


class TimeoutGuard:
    def __init__(self, timeout_s):
        self.timeout_s = timeout_s
        self.deadline = 0.0

    def active(self, now):
        return now < self.deadline

    def fresh(self, issued, now):
        return 0 <= now - issued < self.timeout_s

    def renew(self, issued):
        self.deadline = issued + self.timeout_s

    def clear(self):
        self.deadline = 0.0
