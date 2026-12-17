"""Read-only access to the existing small-arm CAN adapter."""

from contextlib import contextmanager
import sys
import time

from configs.roles import ROOT
from master_pc.calibration import load_master_calibration
from rm_comm.arm_bridge import ArmFeedbackSource
from shared.messages.joint_state import JOINT_COUNT, JointState

MAX_FEEDBACK_AGE_S = 0.12


class SmallArmReader:
    def __init__(self, source):
        self.source = source

    def read(self) -> JointState:
        feedback = self.source.read(0, None)
        return JointState(time.monotonic(), feedback.model_rad[:JOINT_COUNT], feedback.model_mask)


@contextmanager
def open_reader(args):
    can_path = str(ROOT / "can")
    if can_path not in sys.path:
        sys.path.insert(0, can_path)
    from motor_config import load_config
    from read_angle import backend_factory, validate_transport, verify_limits

    validate_transport(args)
    device, channel, configs = load_config(args.motor_config)
    motors = [motor for motor in configs if motor.axis in args.axes]
    if {motor.axis for motor in motors} != set(args.axes):
        raise ValueError("selected small-arm axis is missing from motor config")
    calibration = load_master_calibration(args.calibration)
    ctrl = backend_factory(args)(device, channel)
    source = ArmFeedbackSource(ctrl, motors, calibration, stale_after_s=MAX_FEEDBACK_AGE_S,
                               query_hz=2 * args.hz, poll_count=2 * len(motors))
    try:
        for config, motor in source.handles:
            verify_limits(motor, config, 1000)
            print(f"VERIFIED {config.describe()}", flush=True)
        yield SmallArmReader(source)
    finally:
        source.close()
