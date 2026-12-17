"""Preview network targets or run the large-arm follower."""

import argparse
from contextlib import contextmanager
import json
import math
import sys
import time

from communication.base import CommandReceiver
from communication.factory import add_link_arguments, axis_number, open_link
from .hardware.large_arm_controller import run_follow, validate_encoder_limits
from .receiver.command_receiver import open_receiver
from .safety.limit_checker import load_limits
from .safety.state_machine import FollowTargets


def add_preview_arguments(parser, *, legacy=False):
    parser.add_argument("--axes", type=axis_number, nargs="+", default=[4])
    add_link_arguments(parser, sender=False, legacy=legacy)
    parser.add_argument("--duration", type=float, default=0, help="seconds, 0 runs until interrupted")


def show_preview(args, receiver: CommandReceiver):
    end = time.monotonic() + args.duration if args.duration else math.inf
    last_print = -math.inf
    was_active = None
    while time.monotonic() < end:
        command = receiver.receive()
        now = time.monotonic()
        active = command is not None
        if active != was_active or active and now - last_print >= 0.2:
            print(json.dumps({"active": active, "target_rad": {
                f"J{i}": command.target_rad[i] for i in sorted(set(args.axes))
            } if active else {}}), flush=True)
            was_active, last_print = active, now
        time.sleep(0.01)


def run_preview(args):
    if not math.isfinite(args.duration) or args.duration < 0:
        raise ValueError("--duration must be finite and nonnegative")
    with open_link(args) as link:
        show_preview(args, open_receiver(args, link, args.axes))


@contextmanager
def follow_session(args, calibration, configs, policy):
    limits = load_limits(args.follow_config, args.axes, policy)
    validate_encoder_limits(limits, calibration, configs)
    for axis, limit in limits.items():
        print(f"FOLLOW J{axis}: {limit}")
    policy["brake_stop_speed_rad_s"] = min(
        policy["brake_stop_speed_rad_s"], min(limit.actual_speed_rad_s for limit in limits.values()) / 4)
    with open_link(args) as link:
        yield FollowTargets(open_receiver(args, link, args.axes, require_release=True), limits)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] == ["follow"]:
        return run_follow(argv[1:])
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    add_preview_arguments(modes.add_parser("preview"))
    modes.add_parser("follow", help="track incoming targets using live CAN feedback")
    args = parser.parse_args(argv)
    try:
        run_preview(args)
    except KeyboardInterrupt:
        return 130
    except (ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as exc:
        print(f"STOP: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
