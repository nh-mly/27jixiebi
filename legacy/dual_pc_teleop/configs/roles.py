"""Default device files and models for the distinct arm roles."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MASTER_MOTORS = ROOT / "configs/master_motors.json"
MASTER_CALIBRATION = ROOT / "config/teleop_master_calibration.json"
JOINT_MAPPING = ROOT / "configs/mapping.yaml"
FOLLOWER_MOTORS = ROOT / "configs/follower_motors.json"
FOLLOWER_CALIBRATION = ROOT / "config/arm_v7_calibration.json"
FOLLOWER_POLICY = ROOT / "config/gravity_trial.json"
FOLLOWER_TUNING = ROOT / "config/gravity_tuning.json"
MODEL_DIR = ROOT / "gravity/arm_v7_model/urdf"
FOLLOWER_URDF = MODEL_DIR / "arm_v7.urdf"
MASTER_URDF = MODEL_DIR / "custom_controller_2.urdf"
MASTER_POLICY = ROOT / "config/small_arm_gravity_trial.json"
MASTER_TUNING = ROOT / "config/small_arm_gravity_tuning.json"
FUTURE_SMALL_ARM_URDF = MASTER_URDF  # Compatibility with existing offline tools.
