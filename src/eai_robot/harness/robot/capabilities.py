"""Application-owned robot capabilities. Unknown physical limits stay unknown."""
from __future__ import annotations

from dataclasses import asdict, dataclass
import json
import time

from eai_robot.harness.agents.context import ContextSnapshot

VALID_MODES = ("dry_run", "readonly", "broker_motion")


@dataclass(frozen=True)
class RobotCapabilities:
    """Declarative capability boundary for one harness session."""

    mode: str = "dry_run"
    physical_execution: bool = False
    allow_motion: bool = False
    cameras: tuple[str, ...] = ("top", "wrist")
    perception_backends: tuple[str, ...] = ("color-blob", "dark-blob", "aruco")
    evidence: str = "Offline dry-run rehearsal; no physical robot or camera connected"

    def __post_init__(self) -> None:
        if self.mode not in VALID_MODES:
            raise ValueError(f"mode must be one of {VALID_MODES}")
        if self.mode == "dry_run" and self.physical_execution:
            raise ValueError("dry_run cannot declare physical_execution=True")
        if self.mode == "readonly" and (self.physical_execution or self.allow_motion):
            raise ValueError("readonly mode cannot authorize motion")
        if self.mode == "broker_motion" and not (self.physical_execution and self.allow_motion):
            raise ValueError("broker_motion requires physical_execution=True and allow_motion=True")

    def describe(self) -> dict[str, object]:
        return {
            **asdict(self),
            "cameras": list(self.cameras),
            "perception_backends": list(self.perception_backends),
            "physical_limits": {
                "payload_kg": None,
                "workspace_mm": None,
                "position_error_mm": None,
            },
            "limits_evidence": "unmeasured in this runtime; not inferred from model text",
        }

    def context(self) -> ContextSnapshot:
        return ContextSnapshot(
            "Current declared capabilities (not joint feedback):\n"
            + json.dumps(self.describe(), ensure_ascii=False),
            time.monotonic(),
            5.0,
        )
