"""Routing and freshness for both referee UARTs."""

from collections import Counter
from dataclasses import asdict
import time

from .arm_bridge import CommandTracker
from .protocol.arm import AXES, ArmFeedback, decode_command, encode_feedback
from .protocol import referee
from .protocol.stream import StreamDecoder
from .protocol.vt13 import RemoteInput

_PARTIAL_FRAME_TIMEOUT_S = 0.1


class CommunicationService:
    def __init__(self, config):
        self.referee_timeout = config.referee_timeout_s
        self.remote_timeout = config.vt13_timeout_s
        self.command = CommandTracker(config.command_timeout_s, config.command_joint_mask)
        self.decoders = {
            "referee": StreamDecoder(),
            "video": StreamDecoder(video=True, vt13_crc_byte_order=config.vt13_crc_byte_order),
        }
        self.status = {}
        self.last_chunk_at = {}
        self.remote = None
        self.remote_received_at = None
        self.last_referee_at = None
        self.counts = Counter()
        self.feedback_sequence = 0

    def feed(self, link, data, now):
        decoder = self.decoders[link]
        if decoder.pending and now - self.last_chunk_at[link] > _PARTIAL_FRAME_TIMEOUT_S:
            decoder.reset()
            decoder.counts["partial_frame_timeouts"] += 1
        self.last_chunk_at[link] = now
        for frame in decoder.feed(data):
            if isinstance(frame, RemoteInput):
                self.remote = frame
                self.remote_received_at = now
            elif frame.command_id == referee.ARM_COMMAND:
                if link != "video":
                    self.counts["unexpected_command_link"] += 1
                    continue
                try:
                    command = decode_command(frame.payload)
                except ValueError:
                    self.counts["invalid_arm_command"] += 1
                    continue
                if self.command.submit(command, now):
                    self.counts["accepted_arm_command"] += 1
                else:
                    self.counts["rejected_arm_command"] += 1
            elif link == "referee":
                self.last_referee_at = now
                try:
                    status = referee.decode_status(frame)
                except ValueError:
                    self.counts["invalid_referee_payload"] += 1
                    continue
                if status is None:
                    self.counts["unknown_referee_command"] += 1
                else:
                    self.status[frame.command_id] = (now, status)
            else:
                self.counts["unknown_video_command"] += 1

    def disconnect(self, link):
        self.decoders[link].reset()
        self.last_chunk_at.pop(link, None)
        if link == "video":
            self.remote_received_at = None
            self.command.clear()
        else:
            self.last_referee_at = None
            self.status.clear()

    def snapshot(self, now):
        def fresh(timestamp, timeout):
            return timestamp is not None and 0 <= now - timestamp < timeout

        command = self.command.active(now)
        return {
            "referee_online": fresh(self.last_referee_at, self.referee_timeout),
            "referee": {f"0x{key:04X}": data for key, (received, data) in self.status.items()
                        if fresh(received, self.referee_timeout)},
            "vt13": asdict(self.remote) if fresh(self.remote_received_at, self.remote_timeout) else None,
            "arm_command": asdict(command) if command else None,
            "counts": dict(self.counts),
            "uart_frames": {key: dict(decoder.counts) for key, decoder in self.decoders.items()},
        }

    def feedback_frame(self, now, source=None):
        command = self.command.active(now)
        seq = self.feedback_sequence
        if source is None:
            empty = (0.0,) * AXES
            feedback = ArmFeedback(seq, 0, 0, empty, empty, command)
        else:
            feedback = source.read(seq, command)
        payload = encode_feedback(feedback)
        self.feedback_sequence = (seq + 1) & 0xFFFFFFFF
        return referee.encode_frame(referee.ARM_FEEDBACK, payload, seq & 0xFF)


def run_live(service, links, *, duration, feedback_hz, source, emit, record, clock=time.monotonic):
    start = clock()
    next_display = next_feedback = start
    previous = set()
    while not duration or clock() - start < duration:
        for name, link in links.items():
            now = clock()
            chunk = link.read(now)
            if link.connected:
                previous.add(name)
            elif name in previous:
                previous.remove(name)
                service.disconnect(name)
                record(now - start, name, None)
            if chunk:
                service.feed(name, chunk, now)
                record(now - start, name, chunk)

        now = clock()
        video = links.get("video")
        if feedback_hz and video and video.connected and now >= next_feedback:
            frame = service.feedback_frame(now, source)
            send_time = clock()
            next_feedback = send_time + 1 / feedback_hz
            if video.write(frame, send_time):
                service.counts["sent_arm_feedback"] += 1
            else:
                previous.discard("video")
                service.disconnect("video")
                record(clock() - start, "video", None)
                service.counts["failed_arm_feedback"] += 1
        if now >= next_display:
            emit(service.snapshot(clock()))
            next_display = now + 0.25
        time.sleep(0.002)
    emit(service.snapshot(clock()))
