"""PC endpoint for a caller-owned, bidirectional byte stream."""

from collections.abc import Callable
import secrets
import time

from communication.messages.joint_command import JointCommand
from communication.messages.joint_state import ZERO_RAD
from communication.protocol import FeedbackDecoder, LinkFeedback, command_frame
from communication.codec import DEFAULT_TIMEOUT_MS

MAX_SAMPLE_AGE_S = 0.12


class DaplinkTransport:
    """Drive feed() and send() from the same loop. The caller supplies a complete-frame writer."""

    def __init__(self, write: Callable[[bytes], int], *, clock=time.monotonic):
        self._write = write
        self._clock = clock
        self.session_id = secrets.randbelow(0xFFFFFFFF) + 1
        self.decoder = FeedbackDecoder()
        self.latest: LinkFeedback | None = None
        self.failure = "waiting for firmware feedback"
        self._released = False
        self._pending_release = None
        self._active = False
        self._closed = False
        self._last_sequence = None

    def _reset(self):
        self._released = False
        self._pending_release = None
        self._active = False

    def feed(self, data: bytes) -> list[LinkFeedback]:
        if self._closed:
            raise RuntimeError("link closed")
        now = self._clock()
        accepted = []
        for message in self.decoder.feed(data, now):
            previous = self.latest
            if previous and previous.boot_id == message.boot_id:
                delta = (message.ticket - previous.ticket) & 0xFFFFFFFF
                if not 0 < delta < 0x80000000:
                    continue
            else:
                self._reset()
            if previous and now - previous.feedback.timestamp >= DEFAULT_TIMEOUT_MS / 1000:
                self._reset()
            self.latest = message
            accepted.append(message)
            state = message.feedback.state
            if state == "fault":
                self._reset()
            elif state in ("wait_release", "expired") or message.session_id != self.session_id:
                # Feedback queued before the release can arrive while its ACK is in flight.
                self._released = False
                self._active = False
            elif state == "ready" and self._pending_release is not None:
                delta = (message.acknowledged - self._pending_release) & 0xFFFFFFFF
                if delta < 0x80000000:
                    self._released = True
                    self._pending_release = None
        return accepted

    def send(self, command: JointCommand) -> bool:
        if self._closed:
            raise RuntimeError("link closed")
        reply = self.latest
        now = self._clock()
        if reply is None or not 0 <= now - reply.feedback.timestamp < DEFAULT_TIMEOUT_MS / 1000:
            self._reset()
            self.failure = "missing or expired firmware feedback"
            return False
        if reply.feedback.state == "fault":
            self._reset()
            self.failure = f"firmware feedback fault ({reply.feedback.fault_code})"
            return False
        if command.requested:
            if (not self._released or reply.session_id != self.session_id
                    or reply.feedback.state not in ("ready", "tracking")):
                self.failure = "release and wait for firmware acknowledgement"
                return False
            if (command.timestamp is None or command.timestamp < reply.feedback.timestamp
                    or not 0 <= now - command.timestamp < MAX_SAMPLE_AGE_S):
                self._reset()
                self.failure = "waiting for a fresh sample after feedback"
                return False
        packet = command_frame(command, session_id=self.session_id, boot_id=reply.boot_id,
                               ticket=reply.ticket)
        try:
            if self._write(packet) != len(packet):
                raise OSError("incomplete byte stream write")
        except OSError:
            self._reset()
            self.failure = "byte stream write failed"
            raise
        self._last_sequence = command.sequence
        if not command.requested and (self._active or not self._released):
            self._released = False
            if self._pending_release is None:
                self._pending_release = command.sequence
        self._active = command.requested
        self.failure = None
        return True

    def close(self):
        if self._closed:
            return
        try:
            if self._last_sequence is not None:
                sequence = (self._last_sequence + 1) & 0xFFFFFFFF
                self.send(JointCommand(sequence, None, ZERO_RAD, 0, False))
        finally:
            self._closed = True
