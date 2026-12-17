"""Compatibility import for the former CAN follow helper."""

from pathlib import Path
import sys
import time

ROOT = str(Path(__file__).resolve().parents[1])
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from follower_pc.safety.limit_checker import AxisLimits, load_limits
from follower_pc.safety.state_machine import FollowTargets
