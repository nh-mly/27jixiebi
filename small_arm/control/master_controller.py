"""Turn fresh small-arm measurements into follower targets."""

from communication.messages.joint_command import JointCommand
from communication.messages.joint_state import ZERO_RAD


def joint_mask(axes):
    return sum(1 << axis for axis in set(axes))


class MasterController:
    def __init__(self, mapping, transport, axes):
        self.mapping = mapping
        self.transport = transport
        self.mask = joint_mask(axes)
        self.sequence = 0

    def publish(self, state, requested):
        valid = state.valid_mask & self.mask == self.mask
        target = tuple(self.mapping.apply(state.position_rad)) if valid else ZERO_RAD
        connected = self._send(target, state.timestamp, requested and valid) is not False
        return valid, target, connected

    def release(self):
        self._send(ZERO_RAD, None, False)

    def _send(self, target, timestamp, requested):
        mask = self.mask if requested else 0
        command = JointCommand(self.sequence, timestamp, target, mask, requested)
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        return self.transport.send(command)
