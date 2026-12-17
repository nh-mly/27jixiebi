"""Transport contracts used by the PC teleoperation applications."""

from typing import Protocol

from shared.messages.joint_command import JointCommand


class CommandSender(Protocol):
    @property
    def failure(self) -> str | None: ...

    def send(self, command: JointCommand) -> bool | None: ...

    def close(self) -> None: ...


class CommandReceiver(Protocol):
    def receive(self) -> JointCommand | None: ...

    def close(self) -> None: ...
