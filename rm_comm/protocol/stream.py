"""Incremental byte stream parser for a single UART."""

from collections import Counter

from . import referee, vt13


class StreamDecoder:
    def __init__(self, *, video=False, vt13_crc_byte_order="little"):
        self.video = video
        self.vt13_crc_byte_order = vt13_crc_byte_order
        self.pending = bytearray()
        self.counts = Counter()

    def reset(self):
        self.pending.clear()

    def feed(self, data):
        self.pending.extend(data)
        cursor = 0
        frames = []
        while cursor < len(self.pending):
            available = len(self.pending) - cursor
            first = self.pending[cursor]
            if first == referee.SOF:
                if available < referee.HEADER_SIZE:
                    break
                header = self.pending[cursor:cursor + referee.HEADER_SIZE]
                length = int.from_bytes(header[1:3], "little")
                if referee.crc8(header[:4]) != header[4] or length > referee.MAX_PAYLOAD:
                    self.counts["bad_referee_header"] += 1
                    cursor += 1
                    continue
                size = length + referee.FRAME_OVERHEAD
                decode = referee.decode_frame
                kind = "referee"
            elif self.video and first == vt13.HEADER[0]:
                if available < 2:
                    break
                if self.pending[cursor + 1] != vt13.HEADER[1]:
                    self.counts["discarded_bytes"] += 1
                    cursor += 1
                    continue
                size = vt13.FRAME_SIZE
                decode = self._decode_remote
                kind = "vt13"
            else:
                self.counts["discarded_bytes"] += 1
                cursor += 1
                continue

            if available < size:
                break
            candidate = bytes(self.pending[cursor:cursor + size])
            try:
                frame = decode(candidate)
            except ValueError:
                self.counts[f"bad_{kind}_frame"] += 1
                cursor += 1
            else:
                self.counts[kind] += 1
                frames.append(frame)
                cursor += size

        del self.pending[:cursor]
        return frames

    def _decode_remote(self, frame):
        return vt13.decode_frame(frame, crc_byte_order=self.vt13_crc_byte_order)
