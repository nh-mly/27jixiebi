#!/usr/bin/env python3
"""Offline correctness test for arm-sim.

Regenerates the deterministic pose sequence used by tools/make_frames.py,
runs the C parser over the captured stream, and compares every value.
No hardware and no PTY needed, so it runs on Windows and Linux alike.
"""

from __future__ import annotations

import csv
import random
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]          # arm-pc-sim
UART = REPO / "legacy" / "c-uart"                   # the old arm-sim tool
BIN = UART / "build" / ("arm-sim.exe" if sys.platform.startswith("win") else "arm-sim")
SEED = 20261126
COUNT = 3


def expected_frames():
    rng = random.Random(SEED)
    out = []
    for index in range(COUNT):
        q = [round(rng.uniform(-1.2, 1.2), 4) for _ in range(6)]
        tau = [round(rng.uniform(-1.0, 1.0), 3) for _ in range(6)]
        j0 = round(rng.uniform(-0.5, 0.5), 3)
        out.append((index, q, tau, j0))
    return out


def run(args):
    return subprocess.run([str(BIN), *args], capture_output=True, text=True)


def generate(path: Path) -> None:
    """Regenerate a deterministic 3-frame-per-type stream."""
    subprocess.run(
        [sys.executable, str(UART / "tools" / "make_frames.py"),
         "--out", str(path), "--count", str(COUNT), "--seed", str(SEED)],
        check=True, capture_output=True,
    )


def test_replay_values() -> bool:
    with tempfile.TemporaryDirectory() as tmp:
        stream = Path(tmp) / "frames.bin"
        generate(stream)
        csv_path = Path(tmp) / "out.csv"
        result = run(["--replay", str(stream), "--csv", str(csv_path)])
        if result.returncode != 0:
            print("FAIL: replay exited", result.returncode, result.stderr)
            return False

        rows = list(csv.DictReader(csv_path.open()))
        expected = expected_frames()

        captures = [row for row in rows if row["kind"] == "CAPTURE"]
        angles = [row for row in rows if row["kind"] == "0x0302"]
        torques = [row for row in rows if row["kind"] == "J0"]

        if len(captures) != COUNT or len(angles) != COUNT or len(torques) != COUNT:
            print("FAIL: frame counts", len(captures), len(angles), len(torques))
            return False

        for row, (index, q, tau, j0) in zip(captures, expected):
            got_q = [float(row[f"v{i}"]) for i in range(6)]
            got_tau = [float(row[f"a{i}"]) for i in range(6)]
            if any(abs(a - b) > 1e-6 for a, b in zip(got_q, q)):
                print("FAIL: q mismatch", index, got_q, q)
                return False
            if any(abs(a - b) > 1e-6 for a, b in zip(got_tau, tau)):
                print("FAIL: tau mismatch", index, got_tau, tau)
                return False

        for row, (index, q, _tau, _j0) in zip(angles, expected):
            got = [float(row[f"v{i}"]) for i in range(6)]
            if any(abs(a - b) > 1e-6 for a, b in zip(got, q)):
                print("FAIL: angle mismatch", index, got, q)
                return False

        for row, (_index, _q, _tau, j0) in zip(torques, expected):
            if abs(float(row["v0"]) - j0) > 1e-6:
                print("FAIL: j0 mismatch", row["v0"], j0)
                return False

    print("PASS: replay values match the generator")
    return True


def test_crc_rejection() -> bool:
    with tempfile.TemporaryDirectory() as tmp:
        stream = Path(tmp) / "frames.bin"
        generate(stream)
        data = bytearray(stream.read_bytes())
        data[10] ^= 0xFF  # corrupt the first capture frame
        broken = Path(tmp) / "broken.bin"
        broken.write_bytes(data)
        result = run(["--replay", str(broken)])
        if result.returncode != 0:
            print("FAIL: corrupted replay exited", result.returncode)
            return False
        if "capture=2" not in result.stdout:
            print("FAIL: corrupted frame was not rejected")
            print(result.stdout)
            return False
    print("PASS: bad CRC frame rejected, rest parsed")
    return True


def test_stdin() -> bool:
    with tempfile.TemporaryDirectory() as tmp:
        stream = Path(tmp) / "frames.bin"
        generate(stream)
        data = stream.read_bytes()
    result = subprocess.run(
        [str(BIN), "--stdin", "--once"], input=data, capture_output=True
    )
    if result.returncode != 0 or b"CAPTURE" not in result.stdout:
        print("FAIL: stdin pipe mode")
        print(result.stdout.decode(errors="replace"))
        return False
    print("PASS: stdin pipe mode")
    return True


def main() -> int:
    if not BIN.exists():
        print(f"FAIL: build first, {BIN} not found")
        return 1
    results = [test_replay_values(), test_crc_rejection(), test_stdin()]
    return 0 if all(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
