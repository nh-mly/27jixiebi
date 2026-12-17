"""Compatibility CLI for the split PC teleoperation applications."""

import argparse
import sys

from communication.factory import add_link_arguments, axis_number, load_key, open_link
from follower_pc.app import add_preview_arguments, run_preview
from follower_pc.receiver.command_receiver import open_receiver
from master_pc.app import add_arguments, run_sender
from master_pc.calibration import load_master_calibration
from master_pc.control.master_controller import joint_mask


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    add_arguments(modes.add_parser("send", help="publish while the button is held"), legacy=True)
    add_preview_arguments(modes.add_parser("preview", help="show targets without CAN"), legacy=True)
    args = parser.parse_args(argv)
    try:
        if args.mode == "send":
            run_sender(args)
        else:
            run_preview(args)
    except KeyboardInterrupt:
        return 130
    except (ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as exc:
        print(f"STOP: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
