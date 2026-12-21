"""Fast-RUA-inspired 6-section prompt loader reading from ``harness/prompts/``.

Sections 1 (rules), 2 (world/embodiment facts), 6 (checking), and task notes stay
identical across ``minimal``, ``geo``, and ``rua`` tool profiles so controlled
ablations isolate tool-abstraction impact rather than prompt wording differences.
"""
from __future__ import annotations

from importlib.resources import files
from typing import Any

from .harness import EmbodimentCard, api_reference
from .robot import TOOL_PROFILES, proxy_class_for_profile

EMBODIMENTS = ("so101", "libero")


def _read_prompt(embodiment: str, filename: str) -> str:
    return (
        files("eai_robot.harness")
        .joinpath("prompts", embodiment, filename)
        .read_text(encoding="utf-8")
        .strip()
    )


def load_task_prompt(name: str) -> str:
    """Load a task prompt document from ``harness/prompts/tasks/<name>.md``."""
    filename = name if name.endswith(".md") else f"{name}.md"
    return (
        files("eai_robot.harness")
        .joinpath("prompts", "tasks", filename)
        .read_text(encoding="utf-8")
        .strip()
    )


def build_layered_prompt(
    capabilities: Any,
    *,
    tool_profile: str = "rua",
    embodiment: str = "so101",
    task_notes: str = "",
    max_rounds: int = 8,
    max_calls: int = 16,
    timeout_s: float = 60.0,
) -> str:
    """Assemble the 6-section Fast-RUA-style prompt + EmbodimentCard + optional task notes."""
    if tool_profile not in TOOL_PROFILES:
        raise ValueError(f"tool_profile must be one of {TOOL_PROFILES}")
    if embodiment not in EMBODIMENTS:
        raise ValueError(f"embodiment must be one of {EMBODIMENTS}")

    proxy_cls = proxy_class_for_profile(tool_profile)
    described = capabilities.describe()
    card = EmbodimentCard(
        mode=capabilities.mode,
        physical_execution=capabilities.physical_execution,
        evidence=capabilities.evidence,
        physical_limits=tuple(described["physical_limits"].items()),
        limits_evidence=described["limits_evidence"],
        max_rounds=max_rounds,
        max_calls=max_calls,
        timeout_s=float(timeout_s),
    )

    acting_file = "05_acting.minimal.md" if tool_profile == "minimal" else "05_acting.rua.md"
    sections = [
        _read_prompt(embodiment, "01_rules.md"),
        _read_prompt(embodiment, "02_world.md"),
        "# 3. `robo` API\n\n" + api_reference(proxy_cls),
        _read_prompt(embodiment, f"04_seeing.{tool_profile}.md"),
        _read_prompt(embodiment, acting_file),
        _read_prompt(embodiment, "06_checking.md"),
        card.render() + f"\n- tool_profile: {tool_profile}\n- embodiment: {embodiment}",
    ]
    if task_notes.strip():
        sections.append("## Notes for this task\n\n" + task_notes.strip())
    return "\n\n".join(sections)
