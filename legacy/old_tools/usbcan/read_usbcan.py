#!/usr/bin/env python3
"""Read DM4310 motor angles directly from /dev/ttyACM0 (DM-USB2FDCAN).

Speaks the USB2CAN serial framing documented in the vendor's own DM-Tools
package, so no vendor SDK / GUI is needed.

Read-only by default. The only frame this tool ever sends on its own is one
harmless probe (CAN id 0x7FF, DLC 0) used to confirm the adapter is alive;
disable that with --no-auto-probe.

Examples:
    python3 can/read_usbcan.py --motor 0
    python3 can/read_usbcan.py --all --duration 10
    python3 can/read_usbcan.py --monitor            # every CAN id
    python3 can/read_usbcan.py --replay capture.bin # offline
"""

from __future__ import annotations

import argparse
import csv
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "can"))  # dm4310

from dm4310 import RAD2DEG, decode          # noqa: E402
from usbcan import (                        # noqa: E402
    BITRATE_INDEX, CAN_CMD_NAMES, CAN_CMD_RX_OK, CAN_CMD_TX_OK,
    build_can_bitrate, build_tx, parse_rx,
)

PROBE_CAN_ID = 0x7FF
PROBE_PAYLOAD = b""


def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description="Read DM4310 angles from a Damiao USB-CAN adapter (read-only).",
    )
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--baud", type=int, default=921600, help="USB CDC baud (usually nominal)")
    p.add_argument("--motor", type=int, default=0, help="axis to print, 0..5 (default 0)")
    p.add_argument("--all", action="store_true", help="print every axis")
    p.add_argument("--monitor", action="store_true", help="print every CAN id")
    p.add_argument("--rate", type=float, default=10.0, help="max lines/s per axis")
    p.add_argument("--duration", type=float, default=0.0, help="stop after N seconds")
    p.add_argument("--csv", type=Path, default=None, help="append decoded frames to CSV")
    p.add_argument("--replay", type=Path, default=None, help="parse a captured byte stream")
    p.add_argument("--raw", action="store_true", help="hexdump incoming bytes")
    p.add_argument("--bitrate-index", type=int, default=0, help="0 = 1000 kbps")
    p.add_argument("--no-auto-probe", action="store_true",
                   help="never transmit, not even the harmless probe")
    p.add_argument("--quiet-idle", type=float, default=1.5,
                   help="send the probe after this many silent seconds (default 1.5)")
    return p.parse_args(argv)


class Printer:
    def __init__(self, args, csv_writer):
        self.args = args
        self.csv = csv_writer
        self.min_interval = 1.0 / args.rate if args.rate > 0 else 0.0
        self.last = {}
        self.counts = {}
        self.motors = {}
        self.t0 = time.monotonic()

    def elapsed(self):
        return time.monotonic() - self.t0

    def throttle(self, key):
        if not self.min_interval:
            return True
        now = time.monotonic()
        if now - self.last.get(key, 0.0) < self.min_interval:
            return False
        self.last[key] = now
        return True

    def on_frame(self, frame):
        self.counts[frame["cmd"]] = self.counts.get(frame["cmd"], 0) + 1

        if self.args.monitor:
            name = CAN_CMD_NAMES.get(frame["cmd"], f"0x{frame['cmd']:02X}")
            data = frame["data"][:frame["len"]]
            print(f"[{self.elapsed():7.3f}s] {name:10s} id=0x{frame['can_id']:03X} "
                  f"dlc={frame['len']} " + " ".join(f"{b:02X}" for b in data))
            return

        if frame["cmd"] != CAN_CMD_RX_OK:
            return

        feedback = decode(frame["can_id"], frame["data"][:frame["len"]])
        if feedback is None:
            return
        if not self.args.all and feedback.motor != self.args.motor:
            return
        if not self.throttle(feedback.motor):
            return

        self.motors[feedback.motor] = self.motors.get(feedback.motor, 0) + 1
        print(f"[{self.elapsed():7.3f}s] motor[{feedback.motor}] "
              f"pos={feedback.pos:+.5f} rad ({feedback.pos * RAD2DEG:+.2f} deg) "
              f"vel={feedback.vel:+7.3f} rad/s tor={feedback.tor:+6.3f} N.m "
              f"state={feedback.state} T={feedback.tmos}/{feedback.tcoil}C", flush=True)
        if self.csv:
            self.csv.writerow([
                f"{self.elapsed():.6f}", f"0x{frame['can_id']:03X}", feedback.motor,
                feedback.state, f"{feedback.pos:.6f}", f"{feedback.vel:.6f}",
                f"{feedback.tor:.6f}", feedback.tmos, feedback.tcoil,
            ])


def drain(buf: bytearray, printer: Printer, raw: bool) -> int:
    """Parse everything complete in buf, resynchronising on noise."""
    parsed_count = 0
    while len(buf) >= 16:
        frame, nxt = parse_rx(buf, 0)
        if frame is None:
            del buf[:1]          # not a frame boundary here, slide one byte
            continue
        printer.on_frame(frame)
        del buf[:nxt]
        parsed_count += 1
    return parsed_count


def main(argv=None) -> int:
    args = parse_args(argv)
    if not 0 <= args.motor <= 5:
        print("--motor must be 0..5", file=sys.stderr)
        return 1

    csv_handle = None
    writer = None
    if args.csv is not None:
        need_header = not args.csv.exists() or args.csv.stat().st_size == 0
        csv_handle = args.csv.open("a", newline="")
        writer = csv.writer(csv_handle)
        if need_header:
            writer.writerow(["time_s", "can_id", "motor", "state", "pos_rad",
                             "vel_rad_s", "tor_nm", "t_mos_c", "t_coil_c"])

    printer = Printer(args, writer)
    buf = bytearray()

    # ---------------------------------------------------------- replay --
    if args.replay is not None:
        data = args.replay.read_bytes()
        buf.extend(data)
        count = drain(buf, printer, args.raw)
        print(f"\nparsed {count} frames from {args.replay}, {len(buf)} bytes left over")
        return 0 if count else 3

    # ---------------------------------------------------------- serial --
    try:
        import serial
    except ImportError:
        print("pyserial missing:  pip install pyserial", file=sys.stderr)
        return 2

    try:
        port = serial.Serial(args.port, args.baud, timeout=0.1, write_timeout=1)
    except Exception as exc:
        print(f"cannot open {args.port}: {exc}", file=sys.stderr)
        text = str(exc).lower()
        if "permission" in text:
            print(f"hint: {args.port} is root:dialout (mode 660). Either:", file=sys.stderr)
            print("  sudo chmod 666 " + args.port + "        # works until replug", file=sys.stderr)
            print("  or install the udev rule in can/README.md, then replug", file=sys.stderr)
            print("  or sudo usermod -aG dialout $USER   (needs a new login)", file=sys.stderr)
        elif "busy" in text or "locked" in text:
            print("hint: another process holds the port (ModemManager? DMTool?):",
                  file=sys.stderr)
            print("  sudo systemctl stop ModemManager", file=sys.stderr)
        return 2

    print(f"opened {args.port} @ {args.baud} 8N1 (read-only unless probing)")
    port.reset_input_buffer()

    probed = False
    sent_bitrate = False
    deadline = time.monotonic() + args.duration if args.duration > 0 else None
    started = time.monotonic()

    try:
        while deadline is None or time.monotonic() < deadline:
            chunk = port.read(4096)

            if chunk:
                if args.raw:
                    print(" ".join(f"{b:02X}" for b in chunk), flush=True)
                buf.extend(chunk)
                drain(buf, printer, args.raw)
                if len(buf) > 8192:
                    print(f"(dropping {len(buf)} unparsed bytes)", file=sys.stderr)
                    buf.clear()
                continue

            # No data: decide whether to try the probe once.
            silent_for = time.monotonic() - started
            if (not probed and not args.no_auto_probe
                    and silent_for >= args.quiet_idle and printer.motors == {}):
                probed = True
                if not sent_bitrate:
                    sent_bitrate = True
                    cmd = build_can_bitrate(args.bitrate_index)
                    port.write(cmd)
                    print(f"silent for {silent_for:.1f}s -> set CAN bitrate index "
                          f"{args.bitrate_index} "
                          f"({BITRATE_INDEX.get(args.bitrate_index, '?')} bps): "
                          f"{' '.join(f'{b:02X}' for b in cmd)}")
                frame = build_tx(PROBE_CAN_ID, PROBE_PAYLOAD)
                port.write(frame)
                print(f"sent probe id=0x{PROBE_CAN_ID:03X} dlc=0: "
                      f"{' '.join(f'{b:02X}' for b in frame)}")
                time.sleep(0.3)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            port.close()
        except Exception:
            pass
        if csv_handle is not None:
            csv_handle.close()

    print("\n--- summary ---")
    if printer.counts:
        for cmd in sorted(printer.counts):
            name = CAN_CMD_NAMES.get(cmd, f"0x{cmd:02X}")
            print(f"  {name:14s} {printer.counts[cmd]} frames")
    if printer.motors:
        for axis in sorted(printer.motors):
            print(f"  motor[{axis}] {printer.motors[axis]} samples")
        return 0

    print("no motor feedback decoded.")
    if not printer.counts:
        print("  no adapter frames at all -> wrong framing or wrong serial baud")
        print("  try: --baud 1000000   --raw   --monitor")
    else:
        print("  adapter replies, but no 0x11..0x16 feedback -> motors idle / "
              "nobody is commanding them / wrong CAN bitrate")
    return 3


if __name__ == "__main__":
    raise SystemExit(main())
