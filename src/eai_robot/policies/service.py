"""Standard policy invocation interface for Agent/application callers.

Provides manifest inspection, pure inference, read-only shadow runs, and
operator-authorized bounded pilot rollouts without leaking LeRobot internals
or bypassing calibration, camera, or step-cap safety gates.
"""
from __future__ import annotations

from collections import Counter
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import time
from typing import Any

import numpy as np

from eai_robot.core.contracts import Manifest
from eai_robot.data.recording import Journal
from eai_robot.policies.execution.runner import (
    HardwareOwner,
    execute_policy_pilot,
    load_policy_pilot_caps,
)
from eai_robot.policies.execution.safety import Budgets
from eai_robot.policies.inference.runtime import make_runtime
from eai_robot.policies.inference.transport import RemoteRuntime

PILOT_ACKNOWLEDGE = "MATCHED_CHECKPOINT_WITH_OPERATOR_STOP"
MAX_RUN_DURATION_S = 60.0


@dataclass(frozen=True)
class PolicySpec:
    """Declarative specification for a frozen local or self-hosted policy."""

    name: str
    manifest_path: Path
    device: str = "mps"
    remote_url: str | None = None
    hardware_config_path: Path | None = None
    pilot_limits_path: Path | None = None
    chunk_steps: int | None = None
    prefetch_steps: int = 0
    response_timeout_s: float = 1.5
    ready_anchor_path: Path | None = None
    compensate_home: bool = True

    def __post_init__(self) -> None:
        if not self.name or not self.name.strip():
            raise ValueError("PolicySpec.name must be non-empty")
        object.__setattr__(self, "manifest_path", Path(self.manifest_path))
        if self.hardware_config_path is not None:
            object.__setattr__(self, "hardware_config_path", Path(self.hardware_config_path))
        if self.pilot_limits_path is not None:
            object.__setattr__(self, "pilot_limits_path", Path(self.pilot_limits_path))
        if self.ready_anchor_path is not None:
            object.__setattr__(self, "ready_anchor_path", Path(self.ready_anchor_path))
        if self.response_timeout_s <= 0:
            raise ValueError("PolicySpec.response_timeout_s must be positive")
        if self.prefetch_steps < 0:
            raise ValueError("PolicySpec.prefetch_steps must be non-negative")


@dataclass(frozen=True)
class PolicyStatus:
    """Read-only summary of a frozen policy contract (opens no hardware)."""

    name: str
    policy_type: str
    manifest_fingerprint: str
    calibration_sha256: str
    action_hz: float
    max_chunk_steps: int
    cameras: tuple[str, ...]
    motion_verified: bool
    execution_mode: str
    device: str

    def to_dict(self) -> dict[str, Any]:
        data = asdict(self)
        data["cameras"] = list(self.cameras)
        return data


@dataclass(frozen=True)
class PolicyRunResult:
    """Structured outcome for shadow and bounded pilot invocations."""

    ok: bool
    status: str
    policy_name: str
    manifest_fingerprint: str
    task: str
    duration_s: float
    steps_executed: int
    chunks_executed: int
    plan_sources: dict[str, int]
    inference_p50_ms: float | None
    inference_p95_ms: float | None
    output_dir: str | None
    error_code: str | None = None
    message: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _percentiles_ms(latencies_s: list[float]) -> tuple[float | None, float | None]:
    if not latencies_s:
        return None, None
    arr = np.asarray(latencies_s, dtype=float) * 1000.0
    return round(float(np.percentile(arr, 50)), 2), round(float(np.percentile(arr, 95)), 2)


def _summarize_pilot_journal(output_dir: Path) -> tuple[int, int, dict[str, int], float | None, float | None]:
    frames_path = output_dir / "frames.jsonl"
    if not frames_path.is_file():
        return 0, 0, {}, None, None
    steps = 0
    chunks: dict[int, tuple[str, float | None]] = {}
    for line in frames_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        if row.get("sent") is not None:
            steps += 1
        chunk_index = row.get("chunk_index")
        if chunk_index is not None and chunk_index not in chunks:
            source = str(row.get("plan_source") or "sync")
            inf = row.get("inference_s")
            chunks[int(chunk_index)] = (source, float(inf) if inf is not None else None)
    sources = Counter(src for src, _ in chunks.values())
    latencies = [inf for _, inf in chunks.values() if inf is not None]
    p50, p95 = _percentiles_ms(latencies)
    return steps, len(chunks), dict(sources), p50, p95


def _load_ready_anchor(anchor_path: Path):
    from eai_robot.calibration.servo.anchors import inspect, reference
    from eai_robot.config import load_config
    from eai_robot.runtime.pair_config import configured_pair

    cfg = load_config()
    settings = cfg["teleop"]
    follower, leader = configured_pair(cfg, settings)
    return reference(inspect(Path(anchor_path), settings, (leader, follower)))


class PolicyRunner:
    """Standard callable entry point for a frozen policy manifest."""

    def __init__(self, spec: PolicySpec, *, runtime: Any = None) -> None:
        self.spec = spec
        self.manifest = Manifest.load(spec.manifest_path)
        self._runtime = runtime
        self._owns_runtime = runtime is None

    def describe(self) -> PolicyStatus:
        d = self.manifest.data
        cameras = tuple(sorted(cam["source"] for cam in d["cameras"].values()))
        return PolicyStatus(
            name=self.spec.name,
            policy_type=d["policy_type"],
            manifest_fingerprint=self.manifest.fingerprint,
            calibration_sha256=d["calibration_sha256"],
            action_hz=float(d["action_hz"]),
            max_chunk_steps=int(d["max_chunk_steps"]),
            cameras=cameras,
            motion_verified=bool(d["motion_verified"]),
            execution_mode="self_hosted" if self.spec.remote_url else "in_process",
            device="remote" if self.spec.remote_url else self.spec.device,
        )

    def _get_runtime(self) -> Any:
        if self._runtime is None:
            if self.spec.remote_url:
                self._runtime = RemoteRuntime(
                    self.manifest,
                    self.spec.remote_url,
                    timeout=self.spec.response_timeout_s,
                )
            else:
                self._runtime = make_runtime(self.manifest, self.spec.device)
        return self._runtime

    def predict(self, observation: Any, *, action_steps: int | None = None) -> tuple[np.ndarray, float]:
        runtime = self._get_runtime()
        if action_steps is None:
            return runtime.predict(observation)
        return runtime.predict(observation, action_steps=action_steps)

    def run_shadow(
        self,
        *,
        task: str,
        duration_s: float,
        output_dir: Path | str,
        hardware_config: Path | str | None = None,
        owner: Any = None,
        budgets: Budgets | None = None,
    ) -> PolicyRunResult:
        """Read-only observation + inference loop; never enables torque or writes targets."""
        if not task or not task.strip():
            return self._rejected("invalid_task", "Task instruction must be non-empty", task, duration_s, output_dir)
        if not 0 < duration_s <= MAX_RUN_DURATION_S:
            return self._rejected(
                "invalid_duration",
                f"duration_s must be in (0, {MAX_RUN_DURATION_S}]",
                task,
                duration_s,
                output_dir,
            )

        out = Path(output_dir)
        active_budgets = budgets or Budgets(response_timeout_s=self.spec.response_timeout_s)
        owns_owner = owner is None
        if owns_owner:
            hw_path = Path(hardware_config) if hardware_config is not None else self.spec.hardware_config_path
            if hw_path is None:
                return self._rejected("missing_hardware_config", "hardware_config is required for shadow", task, duration_s, out)
            owner = HardwareOwner(self.manifest, hw_path)
            self.manifest.require_robot_semantics(owner.config["calibration"], motion=False)

        runtime = self._get_runtime()
        journal = Journal(out, self.manifest, mode="shadow")
        latencies: list[float] = []
        complete = False
        started = time.perf_counter()
        try:
            owner.connect(motion=False)
            stop_at = time.perf_counter() + duration_s
            while time.perf_counter() < stop_at:
                obs = owner.observe(task)
                obs.validate(
                    self.manifest,
                    now=time.perf_counter(),
                    max_age_s=active_budgets.max_observation_age_s,
                    max_skew_s=active_budgets.max_acquisition_skew_s,
                )
                actions, elapsed = runtime.predict(obs)
                latencies.append(float(elapsed))
                journal.append(obs, requested=actions[0])
            complete = True
        except Exception as exc:
            p50, p95 = _percentiles_ms(latencies)
            return PolicyRunResult(
                ok=False,
                status="failed",
                policy_name=self.spec.name,
                manifest_fingerprint=self.manifest.fingerprint,
                task=task,
                duration_s=round(time.perf_counter() - started, 3),
                steps_executed=0,
                chunks_executed=len(latencies),
                plan_sources={"shadow": len(latencies)} if latencies else {},
                inference_p50_ms=p50,
                inference_p95_ms=p95,
                output_dir=str(out),
                error_code=type(exc).__name__,
                message=str(exc),
            )
        finally:
            try:
                owner.close()
            finally:
                journal.close(complete=complete)

        p50, p95 = _percentiles_ms(latencies)
        return PolicyRunResult(
            ok=True,
            status="shadow_completed",
            policy_name=self.spec.name,
            manifest_fingerprint=self.manifest.fingerprint,
            task=task,
            duration_s=round(time.perf_counter() - started, 3),
            steps_executed=0,
            chunks_executed=len(latencies),
            plan_sources={"shadow": len(latencies)} if latencies else {},
            inference_p50_ms=p50,
            inference_p95_ms=p95,
            output_dir=str(out),
            message="Read-only shadow completed with zero target writes",
        )

    def run_pilot(
        self,
        *,
        task: str,
        duration_s: float,
        output_dir: Path | str,
        enable_motion: bool = False,
        acknowledge: str = "",
        hardware_config: Path | str | None = None,
        pilot_limits: Path | str | None = None,
        owner: Any = None,
        chunk_steps: int | None = None,
        prefetch_steps: int | None = None,
        ready_anchor: Path | str | None = None,
        compensate_home: bool | None = None,
        record_video: Path | str | None = None,
        video_fps: float = 30.0,
    ) -> PolicyRunResult:
        """Operator-authorized bounded pilot rollout using calibration-matched step caps."""
        if not enable_motion or acknowledge != PILOT_ACKNOWLEDGE:
            return self._rejected(
                "motion_not_authorized",
                f"Pilot motion requires enable_motion=True and acknowledge={PILOT_ACKNOWLEDGE!r}",
                task,
                duration_s,
                output_dir,
            )
        if not task or not task.strip():
            return self._rejected("invalid_task", "Task instruction must be non-empty", task, duration_s, output_dir)
        if not 0 < duration_s <= MAX_RUN_DURATION_S:
            return self._rejected(
                "invalid_duration",
                f"duration_s must be in (0, {MAX_RUN_DURATION_S}]",
                task,
                duration_s,
                output_dir,
            )

        out = Path(output_dir)
        limits_path = Path(pilot_limits) if pilot_limits is not None else self.spec.pilot_limits_path
        if limits_path is None:
            return self._rejected("missing_pilot_limits", "pilot_limits is required for pilot rollout", task, duration_s, out)
        caps = load_policy_pilot_caps(limits_path, self.manifest)

        effective_chunk = self.manifest.data["max_chunk_steps"] if chunk_steps is None else chunk_steps
        if chunk_steps is None and self.spec.chunk_steps is not None:
            effective_chunk = self.spec.chunk_steps
        effective_prefetch = self.spec.prefetch_steps if prefetch_steps is None else prefetch_steps

        owns_owner = owner is None
        if owns_owner:
            hw_path = Path(hardware_config) if hardware_config is not None else self.spec.hardware_config_path
            if hw_path is None:
                return self._rejected("missing_hardware_config", "hardware_config is required for pilot rollout", task, duration_s, out)
            owner = HardwareOwner(self.manifest, hw_path)
            self.manifest.require_robot_semantics(owner.config["calibration"], motion=False)

        anchor_path = Path(ready_anchor) if ready_anchor is not None else self.spec.ready_anchor_path
        use_compensate = self.spec.compensate_home if compensate_home is None else compensate_home
        anchor = _load_ready_anchor(anchor_path) if anchor_path is not None else None

        runtime = self._get_runtime()
        journal = Journal(out, self.manifest, mode="rollout")
        complete = False
        started = time.perf_counter()
        error: Exception | None = None
        recorder = None
        try:
            owner.connect(motion=False)
            if anchor is not None:
                from eai_robot.control.reset.reset import ResetSkill

                owner.enable_motion()
                ResetSkill(owner, anchor, compensate=use_compensate).reset(
                    read_key=lambda timeout=0: (time.sleep(timeout), None)[1] if timeout > 0 else None,
                    trace=out / "reset-trace.jsonl",
                )
            if record_video is not None and getattr(owner, "robot", None) is not None and getattr(owner.robot, "cameras", None):
                from eai_robot.policies.execution.video import DualViewVideoRecorder

                recorder = DualViewVideoRecorder(owner.robot.cameras, record_video, fps=video_fps, task=task)
                recorder.start()
            execute_policy_pilot(
                owner,
                runtime,
                self.manifest,
                task,
                duration_s,
                caps,
                journal,
                chunk_steps=effective_chunk,
                prefetch_steps=effective_prefetch,
                armed=anchor is not None,
            )
            complete = True
        except TimeoutError as exc:
            if "Pilot ended before target write" in str(exc) and journal.index > 0:
                complete = True
            else:
                error = exc
        except Exception as exc:
            error = exc
        finally:
            if recorder is not None:
                recorder.stop()
            try:
                owner.close()
            finally:
                journal.close(complete=complete)

        steps, chunks, sources, p50, p95 = _summarize_pilot_journal(out)
        elapsed = round(time.perf_counter() - started, 3)
        if error is not None:
            return PolicyRunResult(
                ok=False,
                status="failed",
                policy_name=self.spec.name,
                manifest_fingerprint=self.manifest.fingerprint,
                task=task,
                duration_s=elapsed,
                steps_executed=steps,
                chunks_executed=chunks,
                plan_sources=sources,
                inference_p50_ms=p50,
                inference_p95_ms=p95,
                output_dir=str(out),
                error_code=type(error).__name__,
                message=str(error),
            )
        return PolicyRunResult(
            ok=True,
            status="completed",
            policy_name=self.spec.name,
            manifest_fingerprint=self.manifest.fingerprint,
            task=task,
            duration_s=elapsed,
            steps_executed=steps,
            chunks_executed=chunks,
            plan_sources=sources,
            inference_p50_ms=p50,
            inference_p95_ms=p95,
            output_dir=str(out),
            message="Bounded pilot rollout completed",
        )

    def close(self) -> None:
        if self._owns_runtime and self._runtime is not None:
            close_fn = getattr(self._runtime, "close", None)
            if callable(close_fn):
                close_fn()
            self._runtime = None

    def _rejected(
        self,
        error_code: str,
        message: str,
        task: str,
        duration_s: float,
        output_dir: Path | str | None,
    ) -> PolicyRunResult:
        return PolicyRunResult(
            ok=False,
            status="rejected",
            policy_name=self.spec.name,
            manifest_fingerprint=self.manifest.fingerprint,
            task=task,
            duration_s=0.0,
            steps_executed=0,
            chunks_executed=0,
            plan_sources={},
            inference_p50_ms=None,
            inference_p95_ms=None,
            output_dir=str(output_dir) if output_dir is not None else None,
            error_code=error_code,
            message=message,
        )


class PolicyRegistry:
    """In-memory registry of named policies for Agent/application discovery."""

    def __init__(self, specs: list[PolicySpec] | tuple[PolicySpec, ...] = ()) -> None:
        self._specs: dict[str, PolicySpec] = {}
        for spec in specs:
            self.register(spec)

    def register(self, spec: PolicySpec) -> None:
        self._specs[spec.name] = spec

    def list(self) -> tuple[str, ...]:
        return tuple(sorted(self._specs))

    def describe_all(self) -> list[PolicyStatus]:
        return [PolicyRunner(self._specs[name]).describe() for name in self.list()]

    def get(self, name: str) -> PolicyRunner:
        if name not in self._specs:
            raise KeyError(f"Unknown policy: {name!r}; registered: {list(self.list())}")
        return PolicyRunner(self._specs[name])
