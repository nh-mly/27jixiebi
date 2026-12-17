#!/usr/bin/env python3
"""Integration test: feed a real serial stream through a PTY into arm-sim.

This exercises serial_posix.c end to end (termios setup, select-based read,
frame assembly) without any hardware. Skipped automatically on Windows.
"""

from __future__ import annotations

import os
import subprocess
import sys
import tempfile
import time
import tty
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
UART = REPO / "legacy" / "c-uart"
BIN = UART / "build" / "arm-sim"
COUNT = 3


def main() -> int:
    if sys.platform.startswith("win"):
        print("SKIP: PTY test is POSIX only")
        return 0
    if not BIN.exists():
        print(f"FAIL: build first, {BIN} not found")
        return 1
    try:
        master, slave = os.openpty()
    except PermissionError:
        print("SKIP: creating a PTY is not permitted in this environment")
        return 0
    slave_name = os.ttyname(slave)

    proc = subprocess.Popen(
        [str(BIN), "--port", slave_name, "--baud", "115200", "--motor", "1"],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )

    with tempfile.TemporaryDirectory() as tmp:
        stream = Path(tmp) / "frames.bin"
        subprocess.run(
            [sys.executable, str(UART / "tools" / "make_frames.py"),
             "--out", str(stream), "--count", str(COUNT)], check=True,
            capture_output=True,
        )
        data = stream.read_bytes()

    # Give the child time to open and configure the port before feeding bytes.
    time.sleep(0.3)
    # Feed in small chunks with pauses so the parser sees partial frames.
    for offset in range(0, len(data), 23):
        os.write(master, data[offset:offset + 23])
        time.sleep(0.01)

    time.sleep(0.4)
    proc.terminate()
    try:
        out, _ = proc.communicate(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        out, _ = proc.communicate()

    os.close(master)
    os.close(slave)

    ok = (
        "listening on" in out
        and "CAPTURE" in out
        and "0x0302" in out
        and "motor[1]" in out
        and "frames=9" in out
    )

    print(out)
    print("PASS: serial PTY round-trip" if ok else "FAIL: unexpected output")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
