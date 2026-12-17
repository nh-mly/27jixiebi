"""A polled serial port with bounded I/O and independent reconnects."""

import logging

LOG = logging.getLogger(__name__)


class SerialLink:
    def __init__(self, path, baudrate, *, read_only):
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("live UART requires pyserial; see rm_comm/README.md") from exc
        self.serial = serial
        self.path = path
        self.baudrate = baudrate
        self.read_only = read_only
        self.port = None
        self.next_open = 0.0

    @property
    def connected(self):
        return self.port is not None

    def read(self, now):
        if self.port is None:
            if now < self.next_open:
                return b""
            try:
                self.port = self.serial.Serial(
                    self.path, self.baudrate, bytesize=8, parity="N", stopbits=1,
                    timeout=0, write_timeout=0.05, xonxoff=False, rtscts=False, dsrdtr=False,
                )
            except OSError as exc:
                self._failed(now, exc)
                return b""
            LOG.info("opened %s at %d", self.path, self.baudrate)
        try:
            return self.port.read(max(1, min(self.port.in_waiting, 4096)))
        except OSError as exc:
            self._failed(now, exc)
            return b""

    def write(self, data, now):
        if self.read_only:
            raise RuntimeError(f"{self.path} is configured for receive only")
        if self.port is None:
            return False
        try:
            written = 0
            while written < len(data):
                count = self.port.write(data[written:])
                if count <= 0:
                    raise OSError("serial write did not advance")
                written += count
        except OSError as exc:
            self._failed(now, exc)
            return False
        return True

    def _failed(self, now, exc):
        self.next_open = now + 1.0
        LOG.warning("%s: %s", self.path, exc)
        self.close()

    def close(self):
        port, self.port = self.port, None
        if port is not None:
            try:
                port.close()
            except OSError as exc:
                LOG.warning("closing %s: %s", self.path, exc)
