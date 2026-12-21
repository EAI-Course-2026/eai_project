"""Structured Episode recorder and paired A/B ablation summarizer."""
from __future__ import annotations

from collections import defaultdict
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
from threading import Lock
import time
from typing import Any
import uuid


class EpisodeRecorder:
    """Append-only JSONL recorder for one evaluation episode."""

    def __init__(
        self,
        output_dir: str | Path,
        *,
        episode_id: str | None = None,
        suite: str = "so101",
        task_id: str = "default",
        init_state_id: str | int = 0,
        tool_profile: str = "rua",
        model: str = "unknown",
        provider: dict[str, Any] | None = None,
        mode: str = "dry_run",
        system_prompt: str = "",
        task_text: str = "",
    ) -> None:
        self.episode_id = episode_id or f"{suite}-{tool_profile}-{uuid.uuid4().hex[:8]}"
        self.root = Path(output_dir) / self.episode_id
        self.root.mkdir(parents=True, exist_ok=True)
        self.frames_dir = self.root / "frames"
        self.trace_path = self.root / "trace.jsonl"
        self.summary_path = self.root / "summary.json"
        self._lock = Lock()
        self._started = time.monotonic()
        self._frame_counter = 0
        self._model_requests = 0
        self._python_cells = 0
        self._robot_calls = 0
        self._motion_calls = 0
        self._usage: dict[str, int] = {}
        self._meta = {
            "episode_id": self.episode_id,
            "suite": suite,
            "task_id": str(task_id),
            "init_state_id": init_state_id,
            "tool_profile": tool_profile,
            "model": model,
            "provider": dict(provider or {}),
            "mode": mode,
            "prompt_sha256": hashlib.sha256(system_prompt.encode("utf-8")).hexdigest()[:16],
            "task_text": task_text,
        }
        self._append("episode_start", dict(self._meta))

    def _append(self, kind: str, data: dict[str, Any]) -> None:
        record = {
            "t_s": round(time.monotonic() - self._started, 4),
            "kind": kind,
            "data": data,
        }
        line = json.dumps(record, ensure_ascii=False, allow_nan=False) + "\n"
        with self._lock:
            with self.trace_path.open("a", encoding="utf-8") as fh:
                fh.write(line)

    def save_frame(self, camera: str, jpeg: bytes, *, frame_id: str = "") -> str:
        self.frames_dir.mkdir(parents=True, exist_ok=True)
        with self._lock:
            self._frame_counter += 1
            idx = self._frame_counter
        name = f"{idx:04d}-{camera}.jpg"
        path = self.frames_dir / name
        path.write_bytes(jpeg)
        self._append("frame_saved", {"camera": camera, "frame_id": frame_id, "file": f"frames/{name}"})
        return str(path)

    def on_agent_event(self, event: dict[str, Any]) -> None:
        """Hook compatible with ``AgentSession(emit=...)``."""
        kind = event.get("type", "")
        data = event.get("data") or {}
        if kind == "model_start":
            with self._lock:
                self._model_requests += 1
        elif kind == "model_end":
            usage = data.get("usage") or {}
            with self._lock:
                for key, val in usage.items():
                    if type(val) is int:
                        self._usage[key] = self._usage.get(key, 0) + val
        elif kind == "tool_start" and data.get("tool") == "python":
            with self._lock:
                self._python_cells += 1
        self._append("agent_event", {"type": kind, "sequence": event.get("sequence"), "data": data})

    def on_robot_call(
        self,
        method: str,
        arguments: dict[str, Any],
        *,
        ok: bool,
        status: str,
        error_code: str | None = None,
        elapsed_ms: float = 0.0,
        is_motion: bool = False,
    ) -> None:
        with self._lock:
            self._robot_calls += 1
            if is_motion:
                self._motion_calls += 1
        self._append("robot_call", {
            "method": method,
            "arguments": arguments,
            "ok": bool(ok),
            "status": status,
            "error_code": error_code,
            "elapsed_ms": round(float(elapsed_ms), 2),
            "is_motion": bool(is_motion),
        })

    def finalize(
        self,
        *,
        status: str,
        success: bool | None = None,
        model_reported_status: str | None = None,
        summary: str = "",
        failure_reason: str | None = None,
        operator_intervention: bool = False,
        env_steps: int | None = None,
    ) -> dict[str, Any]:
        """Write terminal episode record and summary.json."""
        elapsed = round(time.monotonic() - self._started, 3)
        with self._lock:
            payload = {
                **self._meta,
                "status": status,
                "success": success,
                "model_reported_status": model_reported_status,
                "summary": summary,
                "failure_reason": failure_reason,
                "operator_intervention": bool(operator_intervention),
                "duration_s": elapsed,
                "model_requests": self._model_requests,
                "python_cells": self._python_cells,
                "robot_calls": self._robot_calls,
                "motion_calls": self._motion_calls,
                "env_steps": env_steps,
                "usage": dict(self._usage),
            }
        self._append("episode_end", payload)
        self.summary_path.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        return payload


def summarize_ablation(
    summaries: list[dict[str, Any]],
    *,
    baseline_profile: str = "minimal",
    treatment_profile: str = "rua",
) -> dict[str, Any]:
    """Compute paired A/B ablation metrics grouped by ``(task_id, init_state_id)``."""
    by_pair: dict[tuple[str, str], dict[str, dict[str, Any]]] = defaultdict(dict)
    for row in summaries:
        profile = row.get("tool_profile")
        if profile not in (baseline_profile, treatment_profile):
            continue
        key = (str(row.get("task_id", "")), str(row.get("init_state_id", "")))
        by_pair[key][profile] = row

    both_success = only_a = only_b = both_fail = unpaired = 0
    a_durations: list[float] = []
    b_durations: list[float] = []
    a_calls: list[int] = []
    b_calls: list[int] = []

    for key, pair in sorted(by_pair.items()):
        if baseline_profile not in pair or treatment_profile not in pair:
            unpaired += 1
            continue
        ra, rb = pair[baseline_profile], pair[treatment_profile]
        sa, sb = bool(ra.get("success")), bool(rb.get("success"))
        if sa and sb:
            both_success += 1
        elif sa and not sb:
            only_a += 1
        elif not sa and sb:
            only_b += 1
        else:
            both_fail += 1
        if isinstance(ra.get("duration_s"), (int, float)):
            a_durations.append(float(ra["duration_s"]))
        if isinstance(rb.get("duration_s"), (int, float)):
            b_durations.append(float(rb["duration_s"]))
        if isinstance(ra.get("model_requests"), int):
            a_calls.append(ra["model_requests"])
        if isinstance(rb.get("model_requests"), int):
            b_calls.append(rb["model_requests"])

    paired_total = both_success + only_a + only_b + both_fail
    rate_a = (both_success + only_a) / paired_total if paired_total else 0.0
    rate_b = (both_success + only_b) / paired_total if paired_total else 0.0
    return {
        "baseline_profile": baseline_profile,
        "treatment_profile": treatment_profile,
        "paired_episodes": paired_total,
        "unpaired_episodes": unpaired,
        "counts": {
            "both_success": both_success,
            "only_baseline": only_a,
            "only_treatment": only_b,
            "both_fail": both_fail,
        },
        "baseline_success_rate": round(rate_a, 4),
        "treatment_success_rate": round(rate_b, 4),
        "delta_percentage_points": round((rate_b - rate_a) * 100.0, 2),
        "mean_duration_s": {
            baseline_profile: round(sum(a_durations) / len(a_durations), 2) if a_durations else None,
            treatment_profile: round(sum(b_durations) / len(b_durations), 2) if b_durations else None,
        },
        "mean_model_requests": {
            baseline_profile: round(sum(a_calls) / len(a_calls), 2) if a_calls else None,
            treatment_profile: round(sum(b_calls) / len(b_calls), 2) if b_calls else None,
        },
    }
