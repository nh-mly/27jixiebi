#!/usr/bin/env python3
"""Read DM4310 motor angles through the Damiao DM-USB2FDCAN adapter.

This tool is READ-ONLY by default: it never transmits, it only listens to the
CAN bus and decodes the feedback frames the motors send back to whoever is
commanding them. The vendor protocol under the USB layer is closed, so this
uses the official dmcan SDK (libdmcan) instead of talking to the adapter
directly.

Typical use: the CtrBoard keeps commanding all six motors at 100 Hz, you clip
the adapter onto the same CAN bus, and every command is answered with a
feedback frame that this tool decodes.

Setup is in can/README.md.
"""

from __future__ import annotations

import argparse
import csv
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "can"))  # dm4310

# The SDK may have been vendored into arm-pc-sim/vendor to avoid touching the
# system Python (Ubuntu 24.04 refuses pip install outside a venv).
_VENDOR = Path(__file__).resolve().parents[1] / "vendor"
if _VENDOR.is_dir():
    sys.path.insert(0, str(_VENDOR))

from dm4310 import RAD2DEG, decode


def load_sdk():
    """Import the vendor SDK lazily so --help works without it installed.

    If the backend library was dropped into can/lib/, point the SDK at it so
    no environment variable is needed.
    """
    libdir = Path(__file__).resolve().parent / "lib"
    for name in ("libdmcan.so", "libdmcan.dylib", "libdmcan.dll"):
        candidate = libdir / name
        if candidate.exists() and "DMCAN_LIBRARY_PATH" not in os.environ:
            os.environ["DMCAN_LIBRARY_PATH"] = str(candidate)
            break

    try:
        from dmcan import DmCanContext, dmcan_event_flag
        from dmcan.dmcan_def import dmcan_channel_can_info, dmcan_channel_mode
    except ImportError:
        print("dmcan_sdk is not installed:  pip install dmcan_sdk", file=sys.stderr)
        print("see can/README.md for the libdmcan.so setup", file=sys.stderr)
        raise SystemExit(2)
    return DmCanContext, dmcan_event_flag, dmcan_channel_can_info, dmcan_channel_mode


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Read DM4310 angles from a Damiao USB-CAN adapter (read-only).",
    )
    parser.add_argument("--list", action="store_true", help="list adapters and exit")
    parser.add_argument("--device", type=int, default=0, help="adapter index (default 0)")
    parser.add_argument("--channel", type=int, default=0, help="CAN channel (default 0)")
    parser.add_argument("--motor", type=int, default=0, help="axis to print, 0..5 (default 0)")
    parser.add_argument("--all", action="store_true", help="print every axis, not just --motor")
    parser.add_argument("--monitor", action="store_true", help="print every CAN id, decoded or not")
    parser.add_argument("--bitrate", type=int, default=1000000, help="nominal bitrate (default 1000000)")
    parser.add_argument("--set-bitrate", action="store_true",
                        help="write the bitrate to the adapter (persists until power cycle)")
    parser.add_argument("--listen-only", action="store_true",
                        help="do not even ACK: strictly passive sniffing")
    parser.add_argument("--rate", type=float, default=10.0,
                        help="max display lines per second per axis (default 10)")
    parser.add_argument("--duration", type=float, default=0.0,
                        help="stop after N seconds (0 = run until Ctrl+C)")
    parser.add_argument("--csv", type=Path, default=None, help="append decoded frames to a CSV")
    return parser.parse_args(argv)


class Printer:
    def __init__(self, args, csv_file):
        self.args = args
        self.csv_file = csv_file
        self.min_interval = 1.0 / args.rate if args.rate > 0 else 0.0
        self.last_line = {}
        self.counts = {}
        self.t0 = time.monotonic()

    def _throttle(self, key):
        now = time.monotonic()
        last = self.last_line.get(key, 0.0)
        if self.min_interval and (now - last) < self.min_interval:
            return False
        self.last_line[key] = now
        return True

    def on_frame(self, can_id: int, data: bytes, channel: int, ext: bool):
        self.counts[can_id] = self.counts.get(can_id, 0) + 1

        if self.args.monitor:
            hexdump = " ".join(f"{b:02X}" for b in data)
            print(f"[{time.monotonic() - self.t0:7.3f}s] ch{channel} id=0x{can_id:03X} "
                  f"len={len(data)} {hexdump}")
            return

        feedback = decode(can_id, data)
        if feedback is None:
            return
        if not self.args.all and feedback.motor != self.args.motor:
            return
        if not self._throttle(feedback.motor):
            return

        print(f"[{time.monotonic() - self.t0:7.3f}s] motor[{feedback.motor}] "
              f"pos={feedback.pos:+.5f} rad ({feedback.pos * RAD2DEG:+.2f} deg) "
              f"vel={feedback.vel:+7.3f} rad/s tor={feedback.tor:+6.3f} N.m "
              f"state={feedback.state} T={feedback.tmos}/{feedback.tcoil}C",
              flush=True)

        if self.csv_file is not None:
            self.csv_file.writerow([
                f"{time.monotonic() - self.t0:.6f}", f"0x{can_id:03X}", feedback.motor,
                feedback.state, f"{feedback.pos:.6f}", f"{feedback.vel:.6f}",
                f"{feedback.tor:.6f}", feedback.tmos, feedback.tcoil,
            ])


def main(argv=None) -> int:
    args = parse_args(argv)

    if not 0 <= args.motor <= 5:
        print("--motor must be 0..5", file=sys.stderr)
        return 1

    csv_file = None
    if args.csv is not None:
        needs_header = not args.csv.exists() or args.csv.stat().st_size == 0
        handle = args.csv.open("a", newline="")
        csv_file = csv.writer(handle)
        if needs_header:
            csv_file.writerow(["time_s", "can_id", "motor", "state", "pos_rad",
                               "vel_rad_s", "tor_nm", "t_mos_c", "t_coil_c"])

    DmCanContext, dmcan_event_flag, dmcan_channel_can_info, dmcan_channel_mode = load_sdk()

    try:
        context = DmCanContext()
    except Exception as exc:  # missing/incompatible libdmcan
        print(f"cannot start the dmcan SDK: {exc}", file=sys.stderr)
        print("usually means libdmcan.so is missing or not the 2.1.0 build; "
              "see can/README.md", file=sys.stderr)
        return 2

    with context as ctx:
        found = ctx.find_devices()
        if args.list or found == 0:
            print(f"adapters found: {found}")
            ctx.show_all_devices()
            if found == 0:
                print("check: adapter plugged in?", file=sys.stderr)
                print("libdmcan reaches the device through libusb, so it needs the USB",
                      file=sys.stderr)
                print("udev rule (not the tty one):", file=sys.stderr)
                print('  SUBSYSTEM=="usb", ATTR{idVendor}=="34b7", MODE="0666"',
                      file=sys.stderr)
                print("or run once with sudo to confirm. see can/README.md",
                      file=sys.stderr)
            return 0 if found else 2

        device = ctx.get_device(args.device)
        info = device.get_info()
        print(f"adapter: {info}")
        device.open()
        print(f"firmware: {device.get_version()}")

        baud = device.get_channel_baudrate(args.channel)
        print(f"channel {args.channel}: bitrate={baud.can_baudrate} canfd={bool(baud.canfd)} "
              f"sample_point={baud.can_sp:.3f}")

        if args.set_bitrate and dmcan_channel_can_info is not None:
            conf = dmcan_channel_can_info()
            conf.canfd = False
            conf.non_iso = False
            conf.retrans = True
            conf.can_baudrate = args.bitrate
            conf.canfd_baudrate = 0
            conf.can_sp = 0.80
            conf.canfd_sp = 0.80
            device.set_channel_baudrate(args.channel, conf)
            time.sleep(0.5)
            baud = device.get_channel_baudrate(args.channel)
            print(f"channel {args.channel} after write: bitrate={baud.can_baudrate}")

        if args.listen_only and dmcan_channel_mode is not None:
            device.set_channel_mode(args.channel, dmcan_channel_mode.LISTEN_ONLY)
            print("mode: LISTEN_ONLY (no ACK, no transmit)")

        printer = Printer(args, csv_file)
        subscription = device.subscribe(
            dmcan_event_flag.RX_FRAME,
            lambda _dev, event: printer.on_frame(
                event.frame.can_id,
                bytes(event.frame.payload[:event.frame.dlen]),
                event.frame.channel,
                bool(event.frame.ext),
            ),
        )

        device.enable_channel(args.channel, True)
        print("listening (Ctrl+C to stop)...", flush=True)

        deadline = time.monotonic() + args.duration if args.duration > 0 else None
        try:
            while deadline is None or time.monotonic() < deadline:
                time.sleep(0.2)
        except KeyboardInterrupt:
            pass
        finally:
            subscription.cancel()
            try:
                device.disable_channel(args.channel)
            except Exception:
                pass
            device.close()

    if not printer.counts:
        print("\nno CAN frames received.", file=sys.stderr)
        print("likely causes: motors not powered / nobody commanding them / wrong bitrate / "
              "adapter not on the bus", file=sys.stderr)
        return 3

    print("\n--- summary ---")
    for can_id in sorted(printer.counts):
        print(f"  0x{can_id:03X}: {printer.counts[can_id]} frames")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
