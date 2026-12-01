"""Feetech SCS serial protocol (protocol 1, 1024-step, big-endian words) over any serial port object.

This package has no dependency on LeRobot or the application: the control plugin's bus and the
application's native diagnostics both use it, so the byte-level protocol has one definition.
"""

from .protocol import (
    BROADCAST_ID,
    GOAL_POSITION,
    INSTRUCTION_PING,
    INSTRUCTION_READ,
    INSTRUCTION_SYNC_WRITE,
    INSTRUCTION_WRITE,
    Bus,
    ProtocolError,
    StatusError,
    command,
    parse_reply,
)

__all__ = [
    "BROADCAST_ID",
    "GOAL_POSITION",
    "INSTRUCTION_PING",
    "INSTRUCTION_READ",
    "INSTRUCTION_SYNC_WRITE",
    "INSTRUCTION_WRITE",
    "Bus",
    "ProtocolError",
    "StatusError",
    "command",
    "parse_reply",
]
