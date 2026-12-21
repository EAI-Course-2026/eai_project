"""Run A-group held-out replay or four read-only SO-101 shadow cases."""

import argparse
from collections import defaultdict
from contextlib import contextmanager
import io
import json
import os
from pathlib import Path
import secrets
import subprocess
import sys
import time

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from scripts.deployment.smolvla_pnp import CAMERAS, ROOT, dataset_contract, write_json
from eai_robot.core.contracts import Manifest
from eai_robot.policies.inference.transport import RemoteRuntime
from eai_robot.core.observations import Observation

DATASET = ROOT / "outputs/demos/so101-pnp-v1/a-task-20261202-r01"
MANIFEST = ROOT / "outputs/policy/smolvla-a-r01/manifest.json"
HORIZON = 6
MOVEMENT = 2.0  # Calibrated percentage points.


@contextmanager
def local_server(args, output):
    token = secrets.token_urlsafe(32)
    env = dict(os.environ, EAI_POLICY_TOKEN=token, PYTHONUNBUFFERED="1")
    log = output / "server.log"
    command = [sys.executable, str(ROOT / "scripts/policy.py"), "serve", "--manifest", str(args.manifest),
               "--device", args.device, "--port", "0"]
    if args.mode == "replay":
        command.extend(("--seed", str(args.seed)))
    with log.open("x") as stream, subprocess.Popen(
        command, env=env, stdout=stream, stderr=subprocess.STDOUT,
    ) as server:
        try:
            deadline = time.monotonic() + 60
            while server.poll() is None and time.monotonic() < deadline:
                for line in log.read_text().splitlines():
                    if line.startswith('{"binding":'):
                        endpoint = json.loads(line)
                        yield f"http://127.0.0.1:{endpoint['port']}", token, env
                        return
                time.sleep(0.2)
            raise RuntimeError(f"Local policy server did not start. See {log}")
        finally:
            if server.poll() is None:
                server.terminate()
                try:
                    server.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    server.kill()
                    server.wait()


def episode_groups(dataset, selected):
    import pyarrow.parquet as pq

    groups = defaultdict(list)
    for path in sorted((dataset / "data").rglob("*.parquet")):
        parquet = pq.ParquetFile(path)
        for index in range(parquet.num_row_groups):
            ids = set(parquet.read_row_group(index, columns=["episode_index"])[0].to_pylist())
            for episode in ids.intersection(selected):
                groups[episode].append((path, index))
    return groups


def replay_episode(groups, episode, metadata, task_names, runtime, stride):
    import pyarrow.parquet as pq

    fields = ["episode_index", "frame_index", "task_index", "observation.state", "action", *CAMERAS]
    frames = []
    for path, index in groups:
        group = pq.ParquetFile(path).read_row_group(index, columns=fields)
        frames.extend(row for row in group.to_pylist() if row["episode_index"] == episode)
    frames.sort(key=lambda row: row["frame_index"])
    if ([row["frame_index"] for row in frames] != list(range(metadata["exported_frames"]))
            or {task_names[row["task_index"]] for row in frames} != {metadata["task"]}
            or len(frames) < HORIZON):
        raise ValueError(f"Episode {episode} frame or task metadata mismatch")
    actions = np.asarray([frame["action"] for frame in frames])
    end = len(frames) - HORIZON
    starts = set(range(0, end + 1, stride)) | {end}
    gripper_change = actions[HORIZON - 1:, -1] - actions[:end + 1, -1]
    # Include the strongest opening and closing command windows even with coarse sampling.
    starts.update((int(gripper_change.argmin()), int(gripper_change.argmax())))
    for start in sorted(starts):
        frame = frames[start]
        images = {}
        for key, source in CAMERAS.items():
            with Image.open(io.BytesIO(frame[key]["bytes"])) as image:
                images[source] = np.asarray(image.convert("RGB"))
        now = time.perf_counter()
        state = np.asarray(frame["observation.state"])
        obs = Observation(state, images, metadata["task"], now, now, dict.fromkeys(images, now))
        predicted, latency = runtime.predict(obs)
        if predicted.shape != (HORIZON, len(state)):
            raise ValueError(f"Expected {HORIZON} actions, got {predicted.shape}")
        yield {"episode": episode, "frame": start, "task": metadata["task"],
               "state": state.tolist(), "reference": actions[start:start + HORIZON].tolist(),
               "predicted": predicted.tolist(), "http_s": latency}


def metrics(samples):
    predicted = np.asarray([sample["predicted"] for sample in samples])
    reference = np.asarray([sample["reference"] for sample in samples])
    state = np.asarray([sample["state"] for sample in samples])[:, None, :]
    model_error = np.abs(predicted - reference)
    hold_error = np.abs(reference - state)
    moving = hold_error >= MOVEMENT
    meaningful_sign = np.sign(predicted - state) == np.sign(reference - state)
    latency = np.asarray([sample["http_s"] for sample in samples])
    gripper_command_change = np.abs(reference[:, -1, -1] - reference[:, 0, -1])
    gripper_windows = gripper_command_change >= MOVEMENT
    return {
        "samples": len(samples),
        "model_mae": float(model_error.mean()),
        "hold_mae": float(hold_error.mean()),
        "model_mae_per_joint": model_error.mean(axis=(0, 1)).tolist(),
        "hold_mae_per_joint": hold_error.mean(axis=(0, 1)).tolist(),
        "model_mae_per_step": model_error.mean(axis=(0, 2)).tolist(),
        "hold_mae_per_step": hold_error.mean(axis=(0, 2)).tolist(),
        "moving_target_direction_match": float(meaningful_sign[moving].mean()) if moving.any() else None,
        "gripper_change_windows": int(gripper_windows.sum()),
        "gripper_model_mae_on_change": float(model_error[gripper_windows, :, -1].mean()) if gripper_windows.any() else None,
        "gripper_hold_mae_on_change": float(hold_error[gripper_windows, :, -1].mean()) if gripper_windows.any() else None,
        "http_p95_s": float(np.percentile(latency, 95)),
        "http_max_s": float(latency.max()),
    }


def replay(args, output, manifest, endpoint, token, metadata, selected):
    import pyarrow.parquet as pq

    task_names = {r["task_index"]: r["task"] for r in pq.read_table(args.dataset / "meta/tasks.parquet").to_pylist()}
    groups = episode_groups(args.dataset, selected)
    runtime = RemoteRuntime(manifest, endpoint, timeout=10, token=token)
    # Discard a separate request so model initialization is outside latency statistics.
    first_episode = selected[0]
    for _ in replay_episode(groups[first_episode], first_episode, metadata[first_episode], task_names, runtime, args.stride):
        break
    episodes, strata, samples = {}, defaultdict(list), []
    with (output / "predictions.jsonl").open("x", buffering=1) as trace:
        for episode in selected:
            row = metadata[episode]
            color, zone = (row["scene"][key] for key in ("target_color", "target_zone"))
            replayed = list(replay_episode(groups[episode], episode, row, task_names, runtime, args.stride))
            for sample in replayed:
                trace.write(json.dumps(sample, allow_nan=False) + "\n")
            episodes[episode] = {"task": row["task"], "color": color, "zone": zone, **metrics(replayed)}
            strata[f"{color}/{zone}"].extend(replayed)
            samples.extend(replayed)
            print(f"Episode {episode} | {zone} | {row['task']} | {len(replayed)} observations", flush=True)
    write_json(output / "report.json", {
        "manifest": manifest.fingerprint, "policy_type": manifest.data["policy_type"],
        "mode": "held_out_replay", "hardware_opened": False,
        "device": args.device, "stride": args.stride, "seed": args.seed,
        "action_order": manifest.data["action_order"], "movement_threshold": MOVEMENT,
        "overall": metrics(samples), "episodes": episodes,
        "by_color_and_zone": {case: metrics(rows) for case, rows in strata.items()},
    })


def shadow(args, output, manifest, endpoint, env, metadata, selected):
    control = ["uv", "run", "--locked", "python"]
    budgets = output / "shadow-budgets.local.json"
    hardware = args.hardware_config
    if hardware is None:
        hardware = output / "hardware.local.json"
        subprocess.run([*control, "scripts/deployment/smolvla_pnp.py", "prepare-hardware", "--manifest", args.manifest,
                        "--output", hardware, "--shadow-budgets", budgets], cwd=ROOT, env=env, check=True)
    else:
        write_json(budgets, {"response_timeout_s": 1.5})
    cases = {(metadata[i]["scene"]["target_color"], metadata[i]["scene"]["target_zone"]):
             metadata[i]["task"] for i in selected}
    if args.case:
        color, placement = args.case.split("-")
        zone = {"front": "中间", "left": "近左"}[placement]
        cases = {(color, zone): cases[color, zone]}
    report = {"manifest": manifest.fingerprint, "policy_type": manifest.data["policy_type"], "mode": "read_only_shadow",
              "cases": []}
    print("退出遥操和相机预览。用 A 组原盒位与起始姿态，每次桌面只摆指定色方块。")
    for (color, zone), task in sorted(cases.items()):
        color_label = {"red": "红块", "blue": "蓝块"}[color]
        zone_label = "正前方" if zone == "中间" else zone
        setup = f"把{color_label}摆在{zone_label}。发送「{task}」。"
        if args.case:
            print(setup, flush=True)
        else:
            input(f"{setup}摆好后按回车，Ctrl+C 退出。")
        case = str(len(report["cases"]) + 1)
        with (output / f"case-{case}.log").open("x") as log:
            subprocess.run(
                [*control, "scripts/policy.py", "shadow", "--manifest", args.manifest, "--remote", endpoint,
                 "--hardware-config", hardware, "--budgets", budgets, "--task", task,
                 "--duration-s", "5", "--output", output / f"case-{case}"],
                cwd=ROOT, env=env, check=True, stdout=log,
            )
        observations = [json.loads(line) for line in (output / f"case-{case}.log").read_text().splitlines()]
        latency = [row["inference_s"] for row in observations]
        report["cases"].append({"color": color, "zone": zone, "task": task, "samples": len(latency),
                                "http_p95_s": float(np.percentile(latency, 95)),
                                "motor_writes": sum(row["writes"] for row in observations)})
        write_json(output / "report.json", report)
        print(f"完成 {case}/{len(cases)}，收到 {len(latency)} 次预测。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("replay", "shadow"))
    parser.add_argument("--dataset", type=Path, default=DATASET)
    parser.add_argument("--manifest", type=Path, default=MANIFEST)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--device", choices=("mps", "cpu"), default="mps")
    parser.add_argument("--stride", type=int, default=10)
    parser.add_argument("--seed", type=int, default=42, help="Inference RNG seed for offline replay")
    parser.add_argument("--hardware-config", type=Path, help="Use an explicitly verified local camera and serial mapping")
    parser.add_argument("--case", choices=("blue-front", "blue-left", "red-front", "red-left"),
                        help="Run one shadow case after the operator has set up the scene")
    args = parser.parse_args()
    if args.stride < 1:
        parser.error("--stride must be positive")
    if (args.case or args.hardware_config) and args.mode != "shadow":
        parser.error("--case and --hardware-config require shadow")
    if args.mode == "shadow" and not (args.case or sys.stdin.isatty()):
        parser.error("Use an interactive terminal or select an already prepared scene with --case")
    args.dataset = args.dataset.resolve()
    args.manifest = args.manifest.resolve()
    if args.hardware_config:
        args.hardware_config = args.hardware_config.resolve(strict=True)
    output = args.output.resolve()
    _, provenance, metadata = dataset_contract(args.dataset)
    manifest = Manifest.load(args.manifest)
    supported = {"smolvla", "act"}
    if (manifest.data["policy_type"] not in supported or manifest.data["max_chunk_steps"] != HORIZON
            or manifest.data["calibration_sha256"] != provenance["calibration_sha256"]):
        parser.error("Expected a supported six-step policy bundle matching the dataset calibration")
    selected = provenance["split"]["evaluation"]
    output.mkdir(parents=True)
    with local_server(args, output) as (endpoint, token, env):
        if args.mode == "replay":
            replay(args, output, manifest, endpoint, token, metadata, selected)
        else:
            shadow(args, output, manifest, endpoint, env, metadata, selected)
    print(output / "report.json")


if __name__ == "__main__":
    main()
