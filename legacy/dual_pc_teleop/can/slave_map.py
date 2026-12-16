"""Compatibility import for local visualization and the legacy hold tool."""

from pathlib import Path
import sys

ROOT = str(Path(__file__).resolve().parents[1])
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from master_pc.mapping.joint_mapper import IDENTITY, JOINT_NAMES, ZERO, JointMap, load
