"""Compatibility API for the RoboMaster V1 application payload."""

from shared.protocol.v1 import (
    AXES, AXIS_MASK, COMMAND_SIZE, FEEDBACK_SIZE, ArmCommand, ArmFeedback,
    decode_command, decode_feedback, encode_command, encode_feedback,
)
