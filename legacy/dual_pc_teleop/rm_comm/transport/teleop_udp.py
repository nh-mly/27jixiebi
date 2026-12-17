"""Compatibility imports for the old UDP transport path."""

from communication.udp_transport import (
    CHALLENGE, NONCE_SIZE, RECEIVE_BUDGET, TARGET, DatagramLink, TargetSender, endpoint, load_key,
)
from follower_pc.receiver.command_receiver import TargetReceiver
