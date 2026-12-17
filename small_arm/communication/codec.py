"""Six-axis wire payload, including the reserved seventh slot."""
from communication.messages.joint_command import JointCommand
from communication.messages.joint_state import ZERO_RAD

DEFAULT_TIMEOUT_MS = 250


def wire_target(command: JointCommand) -> tuple[int, tuple[float, ...]]:
    if not command.requested:
        return 0, (*ZERO_RAD, 0.0)
    return command.joint_mask, (*command.target_rad, 0.0)
