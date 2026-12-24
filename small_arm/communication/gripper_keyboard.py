"""Keyboard-only UART7 position gripper: O open, C close; feedback torque stops and holds. Space hold."""
import argparse
import math
import sys
import time

from communication.gravity_teleop import GravityTeleop
from control.joint_mapper import JointMap


def main(argv=None, *, session_factory=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="Horco CDC port; auto-detect by default")
    parser.add_argument("--preview", action="store_true", help="read keys and telemetry; no 0x0302 writes")
    parser.add_argument("--rate", type=float, default=60.0, help="send Hz, 10..60 (default 60)")
    parser.add_argument("--duration", type=float, default=0.0, help="seconds; 0 = until Ctrl+C")
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error("--duration must be finite and >=0")
    if not 10 <= args.rate <= 60:
        parser.error("--rate must be 10..60 Hz")
    factory = session_factory or GravityTeleop
    session = factory(JointMap(), (), send=not args.preview, port=args.port, rate=args.rate,
                      gripper_keyboard=True, gripper_only=True)
    result = 2
    try:
        session.start()
        start = time.monotonic()
        while session.thread.is_alive():
            if args.duration and time.monotonic() - start >= args.duration:
                break
            time.sleep(.02)
        result = 2 if session.failure else 0
    except KeyboardInterrupt:
        result = 130
    except (OSError, ValueError, RuntimeError, ImportError) as exc:
        print(f"FAIL {exc}", file=sys.stderr)
    finally:
        try:
            session.close()
        except Exception as exc:
            print(f"串口关闭失败：{exc}", file=sys.stderr)
            result = 2
    return result


if __name__ == "__main__":
    raise SystemExit(main())
