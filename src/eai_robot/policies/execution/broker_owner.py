"""Arm Broker in-process policy adapter sharing the active serial lease and torque hold.

Executes a 15 Hz learned policy rollout inside ``ArmDeskService`` without closing
the serial port or releasing torque. Observations come from ``camera_broker.Observer``
and ``ArmDeskService.arm.positions()``; target writes go through ``service._motion_guard()``
and ``service.arm.backend.sync_positions()`` so ``./robot pause``, ``./robot stop``,
and lease revocation preempt the policy loop immediately while preserving torque hold.
"""
from __future__ import annotations

from datetime import datetime
from pathlib import Path
import time
from typing import Any

import cv2
import numpy as np

from eai_robot.config import ROOT
from eai_robot.core.contracts import JOINTS, KEYS, Manifest, vector
from eai_robot.core.observations import Observation
from eai_robot.data.recording import Journal
from eai_robot.policies.execution.runner import execute_policy_pilot, load_policy_pilot_caps
from eai_robot.policies.inference.runtime import make_runtime
from eai_robot.policies.inference.transport import RemoteRuntime
from eai_robot.policies.service import MAX_RUN_DURATION_S, _summarize_pilot_journal

DEFAULT_B_ACT_MANIFEST = (
    ROOT / "local_artifacts/tmp/act-autodl/fetched/act-pnp-ready-a-r02-10k/checkpoints/010000/manifest.json"
)
DEFAULT_B_PILOT_LIMITS = ROOT / "configs/policy/b-pilot-limits.local.json"


def raw_to_calibrated_percent(raw_by_id: dict[int, int], calibration: dict) -> np.ndarray:
    """Convert raw SCS215 ticks {1..6} to canonical 6-DOF calibrated percent."""
    values = []
    for name in JOINTS:
        c = calibration[name]
        raw = int(raw_by_id[c.id])
        span = c.range_max - c.range_min
        fraction = (raw - c.range_min) / span
        if c.drive_mode:
            fraction = 1.0 - fraction
        values.append(100.0 * fraction if name == "gripper" else 200.0 * fraction - 100.0)
    return vector(values)


def calibrated_percent_to_raw(action: np.ndarray, calibration: dict) -> dict[int, int]:
    """Convert canonical 6-DOF calibrated percent targets to bounded raw SCS215 ticks."""
    arr = vector(action)
    goals: dict[int, int] = {}
    for name, val in zip(JOINTS, arr):
        c = calibration[name]
        fraction = float(val) / 100.0 if name == "gripper" else (float(val) + 100.0) / 200.0
        if c.drive_mode:
            fraction = 1.0 - fraction
        raw = int(round(c.range_min + fraction * (c.range_max - c.range_min)))
        goals[c.id] = max(c.range_min, min(c.range_max, raw))
    return goals


class BrokerPolicyOwner:
    """Policy owner adapter backed by an already-connected, torque-enabled ArmDeskService."""

    def __init__(
        self,
        service: Any,
        manifest: Manifest,
        *,
        observer: Any = None,
        max_frame_age_ms: int = 500,
    ) -> None:
        self.service = service
        self.manifest = manifest
        self._observer = observer
        self.max_frame_age_ms = int(max_frame_age_ms)
        self._required_roles = sorted({spec["source"] for spec in manifest.data["cameras"].values()})

    @property
    def observer(self) -> Any:
        if self._observer is None:
            from eai_robot.runtime.camera_broker import Observer

            self._observer = Observer()
        return self._observer

    def connect(self, *, motion: bool = False) -> None:
        if self.service.arm is None or not self.service.state.get("connected"):
            raise RuntimeError("Arm Broker hardware is not connected")
        if not self.service.state.get("control_enabled"):
            raise RuntimeError("Arm Broker control is not enabled; run enable first")
        cal_path = getattr(self.service, "calibration_path", None)
        if cal_path is not None:
            self.manifest.require_robot_semantics(cal_path, motion=False)

    def enable_motion(self) -> None:
        if not self.service.state.get("control_enabled"):
            raise RuntimeError("Arm Broker control is not enabled; run enable first")

    def feedback(self) -> np.ndarray:
        raw = self.service.arm.positions()
        return raw_to_calibrated_percent(raw, self.service.calibration)

    def observe(self, task: str) -> Observation:
        started = time.perf_counter()
        state = self.feedback()
        images: dict[str, np.ndarray] = {}
        camera_times: dict[str, float] = {}
        for role in self._required_roles:
            jpeg, meta = self.observer.read(role, max_age_ms=self.max_frame_age_ms, timeout=1.0)
            bgr = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                raise RuntimeError(f"{role}: failed to decode camera broker JPEG frame")
            images[role] = bgr[:, :, ::-1].copy()
            # Anchor frame age against local perf_counter using camera broker age_ms.
            age_s = max(0.0, time.monotonic() - float(meta["monotonic"]))
            camera_times[role] = max(0.0, time.perf_counter() - age_s)
        completed = time.perf_counter()
        for role in camera_times:
            if camera_times[role] > completed:
                camera_times[role] = completed
        obs = Observation(state, images, task, started, completed, camera_times)
        obs.validate(self.manifest)
        return obs

    def send(self, action: np.ndarray, *, before_write=None) -> dict[str, float]:
        self.service._motion_guard()
        if before_write is not None:
            before_write()
        arr = vector(action)
        goals = calibrated_percent_to_raw(arr, self.service.calibration)
        self.service.arm.backend.sync_positions(dict(goals))
        self.service.arm._verify_goals(goals)
        self.service._set(targets=dict(goals))
        return {key: float(val) for key, val in zip(KEYS, arr)}

    def close(self) -> None:
        # Never disconnect the broker serial port or release torque on policy exit.
        pass


def validate_policy_payload(args: dict[str, Any]) -> dict[str, Any]:
    """Validate and normalize wire arguments for Arm Broker ``run_policy``."""
    if not isinstance(args, dict):
        raise ValueError("expected arguments object")
    allowed = {"task", "duration_s", "manifest", "limits", "chunk_steps", "prefetch_steps", "device", "remote", "output"}
    unknown = set(args) - allowed
    if unknown:
        raise ValueError(f"unknown run_policy arguments: {sorted(unknown)}")
    task = args.get("task")
    if not isinstance(task, str) or not task.strip() or len(task) > 4096:
        raise ValueError("task must be a non-empty string")
    duration_s = args.get("duration_s", 25.0)
    if type(duration_s) not in (int, float) or not 0 < float(duration_s) <= MAX_RUN_DURATION_S:
        raise ValueError(f"duration_s must be in (0, {MAX_RUN_DURATION_S}]")
    manifest = str(args.get("manifest") or DEFAULT_B_ACT_MANIFEST)
    limits = str(args.get("limits") or DEFAULT_B_PILOT_LIMITS)
    chunk_steps = args.get("chunk_steps", 30)
    prefetch_steps = args.get("prefetch_steps", 2)
    if type(chunk_steps) is not int or not 1 <= chunk_steps <= 1000:
        raise ValueError("chunk_steps must be a positive integer")
    if type(prefetch_steps) is not int or not 0 <= prefetch_steps < chunk_steps:
        raise ValueError("prefetch_steps must be in [0, chunk_steps)")
    device = str(args.get("device") or "mps")
    if device not in ("cpu", "mps", "cuda"):
        raise ValueError("device must be cpu, mps, or cuda")
    remote = args.get("remote")
    if remote is not None and (not isinstance(remote, str) or not remote.strip()):
        raise ValueError("remote must be a non-empty URL string when provided")
    output = args.get("output")
    if output is not None and (not isinstance(output, str) or not output.strip()):
        raise ValueError("output must be a non-empty path string when provided")
    return {
        "task": task.strip(),
        "duration_s": float(duration_s),
        "manifest": manifest,
        "limits": limits,
        "chunk_steps": chunk_steps,
        "prefetch_steps": prefetch_steps,
        "device": device,
        "remote": remote.strip() if isinstance(remote, str) else None,
        "output": output.strip() if isinstance(output, str) else None,
    }


def _get_or_load_runtime(service: Any, manifest: Manifest, *, device: str, remote: str | None) -> Any:
    if remote:
        return RemoteRuntime(manifest, remote, timeout=1.5)
    cache = getattr(service, "_policy_runtimes", None)
    if cache is None:
        cache = {}
        service._policy_runtimes = cache
    key = (manifest.fingerprint, device)
    runtime = cache.get(key)
    if runtime is None:
        runtime = make_runtime(manifest, device)
        cache[key] = runtime
    return runtime


def run_broker_policy(
    service: Any,
    payload: dict[str, Any],
    *,
    observer: Any = None,
    runtime: Any = None,
) -> dict[str, Any]:
    """Execute one bounded policy rollout inside ArmDeskService under its active lease."""
    spec = validate_policy_payload(payload)
    manifest = Manifest.load(spec["manifest"])
    caps = load_policy_pilot_caps(spec["limits"], manifest)
    owner = BrokerPolicyOwner(service, manifest, observer=observer)
    owner.connect(motion=False)

    active_runtime = runtime if runtime is not None else _get_or_load_runtime(
        service, manifest, device=spec["device"], remote=spec["remote"]
    )
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    out_dir = Path(spec["output"]) if spec["output"] else (ROOT / "outputs/policy" / f"broker-policy-{stamp}")
    journal = Journal(out_dir, manifest, mode="rollout")
    complete = False
    started = time.perf_counter()
    try:
        execute_policy_pilot(
            owner,
            active_runtime,
            manifest,
            spec["task"],
            spec["duration_s"],
            caps,
            journal,
            chunk_steps=spec["chunk_steps"],
            prefetch_steps=spec["prefetch_steps"],
            armed=True,
        )
        complete = True
    except TimeoutError as exc:
        if "Pilot ended before target write" in str(exc) and journal.index > 0:
            complete = True
        else:
            raise
    finally:
        journal.close(complete=complete)

    steps, chunks, sources, p50, p95 = _summarize_pilot_journal(out_dir)
    service._refresh()
    service._set(motion_state="reached")
    result = {
        "ok": True,
        "status": "completed",
        "policy_type": manifest.data["policy_type"],
        "manifest_fingerprint": manifest.fingerprint,
        "task": spec["task"],
        "duration_s": round(time.perf_counter() - started, 3),
        "steps_executed": steps,
        "chunks_executed": chunks,
        "plan_sources": sources,
        "inference_p50_ms": p50,
        "inference_p95_ms": p95,
        "output_dir": str(out_dir),
    }
    service.last_policy_result = result
    return result
