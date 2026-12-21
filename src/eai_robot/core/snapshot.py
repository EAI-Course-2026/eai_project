"""JPEG observations shared by the camera broker and Agent."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Snapshot:
    """A JPEG from an application-owned source. Timestamp uses the host monotonic clock."""
    jpeg: bytes
    captured_at: float
    width: int
    height: int
    rotation_deg: int = 0
