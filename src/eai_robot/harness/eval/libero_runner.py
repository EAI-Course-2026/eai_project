"""Paired AB/BA LIBERO-Object ablation runner for AutoDL GPU (and offline smoke tests)."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Callable

from eai_robot.harness.robot.capabilities import RobotCapabilities
from eai_robot.harness.robot.episode import create_harness_session
from eai_robot.harness.robot.recorder import EpisodeRecorder, summarize_ablation
from eai_robot.harness.robot.robot import TOOL_PROFILES
from eai_robot.perception.service import PerceptionService

from .libero_adapter import LiberoRobotAdapter


def run_paired_ablation(
    tasks: list[dict[str, Any]],
    *,
    env_factory: Callable[[dict[str, Any]], LiberoRobotAdapter],
    provider_factory: Callable[[], Any],
    output_dir: str | Path,
    profiles: tuple[str, str] = ("minimal", "rua"),
    perception_factory: Callable[[], PerceptionService] | None = None,
    suite: str = "libero_object",
    max_rounds: int = 16,
    max_calls: int = 40,
    timeout_s: float = 180.0,
) -> dict[str, Any]:
    """Run paired AB/BA evaluation over ``tasks`` and return the aggregated ablation summary.

    Each entry in ``tasks`` must provide ``task_id``, ``init_state_id``, ``language``,
    and optional ``init_state`` / ``task_notes``.
    """
    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    summaries: list[dict[str, Any]] = []

    for pair_idx, item in enumerate(tasks):
        order = profiles if pair_idx % 2 == 0 else (profiles[1], profiles[0])
        for profile in order:
            adapter = env_factory(item)
            adapter.reset(item.get("init_state"))
            provider = provider_factory()
            perception = perception_factory() if perception_factory else PerceptionService()
            model_name = str(provider.describe().get("model", provider.describe().get("adapter", "unknown")))
            recorder = EpisodeRecorder(
                out_root,
                episode_id=f"{suite}-{item['task_id']}-s{item['init_state_id']}-{profile}",
                suite=suite,
                task_id=str(item["task_id"]),
                init_state_id=item["init_state_id"],
                tool_profile=profile,
                model=model_name,
                provider=provider.describe(),
                mode="broker_motion",
                task_text=str(item["language"]),
            )
            caps = RobotCapabilities(
                mode="broker_motion",
                physical_execution=True,
                allow_motion=True,
                cameras=("top", "wrist"),
                evidence=f"LIBERO {suite} simulator (step_budget={adapter.step_budget})",
            )
            session = create_harness_session(
                provider,
                robot=adapter,
                perception=perception,
                capabilities=caps,
                tool_profile=profile,
                embodiment="libero",
                task_notes=str(item.get("task_notes", "")),
                recorder=recorder,
                max_rounds=max_rounds,
                max_calls=max_calls,
                timeout_s=timeout_s,
            )
            try:
                turn = session.run_turn(str(item["language"]))
                success = adapter.check_success()
                summary = recorder.finalize(
                    status=turn.status,
                    success=success,
                    summary=turn.text,
                    failure_reason=None if success else (turn.error_code or "goal_not_met"),
                    env_steps=adapter.env_steps,
                )
                summaries.append(summary)
            finally:
                session.close()
                perception.close()

    report = summarize_ablation(
        summaries,
        baseline_profile=profiles[0],
        treatment_profile=profiles[1],
    )
    report["suite"] = suite
    report["episodes"] = summaries
    (out_root / "ablation_summary.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    return report


def _load_real_libero_tasks(suite_name: str, task_indices: list[int] | None, init_indices: list[int]):
    """Lazy-import LIBERO only when running on a machine with LIBERO installed."""
    from libero.libero import benchmark, get_libero_path
    from libero.libero.envs import OffScreenRenderEnv

    bench_cls = benchmark.get_benchmark_dict()[suite_name]
    bench = bench_cls()
    selected_tasks = task_indices if task_indices is not None else list(range(bench.n_tasks))
    items: list[dict[str, Any]] = []
    for tid in selected_tasks:
        task = bench.get_task(tid)
        init_states = bench.get_task_init_states(tid)
        bddl = Path(get_libero_path("bddl_files")) / task.problem_folder / task.bddl_file
        for sid in init_indices:
            items.append({
                "task_id": f"{tid:02d}_{task.name}",
                "init_state_id": sid,
                "language": task.language,
                "bddl_file": str(bddl),
                "init_state": init_states[sid],
            })

    def factory(item: dict[str, Any]) -> LiberoRobotAdapter:
        env = OffScreenRenderEnv(
            bddl_file_name=item["bddl_file"],
            camera_heights=256,
            camera_widths=256,
            camera_depths=True,
        )
        return LiberoRobotAdapter(env, task_name=item["task_id"], step_budget=300)

    return items, factory


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", default="libero_object")
    parser.add_argument("--tasks", default="0,1", help="Comma-separated task indices or 'all'")
    parser.add_argument("--init-states", default="0,1", help="Comma-separated init state indices")
    parser.add_argument("--profiles", default="minimal,rua", help="Two comma-separated profiles (A,B)")
    parser.add_argument("--provider-config", type=Path, required=True)
    parser.add_argument("--env-file", type=Path, default=None)
    parser.add_argument("--perception-endpoint", default=None)
    parser.add_argument("--output-dir", type=Path, default=Path("outputs/eval/libero_object"))
    parser.add_argument("--max-rounds", type=int, default=16)
    parser.add_argument("--max-calls", type=int, default=40)
    parser.add_argument("--timeout-s", type=float, default=180.0)
    args = parser.parse_args(argv)

    p_list = tuple(p.strip() for p in args.profiles.split(",") if p.strip())
    if len(p_list) != 2 or any(p not in TOOL_PROFILES for p in p_list):
        parser.error(f"--profiles must specify two profiles from {TOOL_PROFILES}")
    task_indices = None if args.tasks.strip() == "all" else [int(x) for x in args.tasks.split(",") if x.strip()]
    init_indices = [int(x) for x in args.init_states.split(",") if x.strip()]

    from eai_robot.harness.robot.configuration import load_provider

    items, env_factory = _load_real_libero_tasks(args.suite, task_indices, init_indices)

    def perception_factory() -> PerceptionService:
        service = PerceptionService()
        if args.perception_endpoint:
            from eai_robot.perception.client import HttpPerceptionClient
            client = HttpPerceptionClient(args.perception_endpoint, name="http-perception")
            service.register_backend("http-perception", client)
        return service

    report = run_paired_ablation(
        items,
        env_factory=env_factory,
        provider_factory=lambda: load_provider(args.provider_config, args.env_file),
        output_dir=args.output_dir,
        profiles=(p_list[0], p_list[1]),
        perception_factory=perception_factory,
        suite=args.suite,
        max_rounds=args.max_rounds,
        max_calls=args.max_calls,
        timeout_s=args.timeout_s,
    )
    print(json.dumps({k: v for k, v in report.items() if k != "episodes"}, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
