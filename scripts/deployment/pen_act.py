"""Prepare D-box pen ACT dataset statistics, pilot limits, deployment manifest and sample."""

import argparse
import io
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from eai_robot.core.contracts import JOINTS, UNITS, Manifest, sha256
from eai_robot.policies.inference.artifacts import freeze_checkpoint

CAMERAS = {"observation.images.top": "top", "observation.images.wrist": "wrist"}
TASK = "Put the pen in the rectangular box."
GROUP = "D-box"
FAMILY = "pen_to_box"


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def dataset_contract(root):
    root = Path(root).resolve()
    info = read_json(root / "meta/info.json")
    provenance = read_json(root / "meta/eai_provenance.json")
    rows_path = root / "meta/eai_episodes.jsonl"
    if not rows_path.is_file():
        raise ValueError("Expected a frozen D-box collection export with meta/eai_episodes.jsonl")
    rows = [json.loads(line) for line in rows_path.read_text(encoding="utf-8").splitlines() if line.strip()]
    if not str(info.get("codebase_version", "")).startswith("v3") or info.get("fps") != 15:
        raise ValueError("Expected a LeRobot v3 dataset recorded at 15 Hz")
    features = info.get("features", {})
    for key in ("observation.state", "action"):
        if features.get(key, {}).get("shape") != [6] or features.get(key, {}).get("names") != [f"{name}.pos" for name in JOINTS]:
            raise ValueError(f"Unexpected six-joint feature for {key}")
    images = {key: value for key, value in features.items() if key.startswith("observation.images.")}
    if set(images) != set(CAMERAS) or any(value.get("shape") != [480, 640, 3] for value in images.values()):
        raise ValueError("Expected top and wrist RGB views at 480x640")
    if provenance.get("export_profile") != "task":
        raise ValueError("Export with --profile task so arm return frames are excluded")
    if any(provenance.get(key) != UNITS for key in ("state_units", "action_units")):
        raise ValueError("Dataset is not in SCS215 calibrated percent units")
    split = provenance.get("split", {})
    train, evaluation = split.get("train", []), split.get("evaluation", [])
    total = info.get("total_episodes")
    if (not train or not evaluation or sorted(train + evaluation) != list(range(total))
            or set(train) & set(evaluation) or len(rows) != total):
        raise ValueError("Expected a complete disjoint train/evaluation episode split")
    if [row.get("episode_index") for row in rows] != list(range(total)):
        raise ValueError("Episode metadata is not ordered by episode_index")
    frames = 0
    for row in rows:
        index = row["episode_index"]
        if (row.get("collection_group") != GROUP or row.get("task_family") != FAMILY
                or row.get("task") != TASK or row.get("split") != ("train" if index in train else "evaluation")):
            raise ValueError(f"Episode {index} does not match the D-box pen task contract")
        scene = row.get("scene", {})
        if scene.get("pen_id") != "pen-01" or scene.get("container_id") != "rectangular_box":
            raise ValueError(f"Episode {index} scene metadata is not D-box")
        end = (row.get("outcome") or {}).get("task_end_frame_exclusive")
        if type(end) is not int or row.get("exported_frames") != end or end < 2:
            raise ValueError(f"Episode {index} lacks a valid task_end boundary")
        if not row.get("segments") or row["segments"][0].get("instruction") != TASK:
            raise ValueError(f"Episode {index} task segmentation does not match the D-box instruction")
        frames += end
    if frames != info.get("total_frames"):
        raise ValueError("Episode frame counts do not match info.json")
    if (len(provenance.get("episodes", [])) != total
            or any(provenance["episodes"][i].get("frames") != rows[i]["exported_frames"] for i in range(total))):
        raise ValueError("Provenance frame counts do not match exported episodes")
    scene_sets = {role: {rows[i]["scene_id"] for i in ids} for role, ids in (("train", train), ("evaluation", evaluation))}
    if scene_sets["train"] & scene_sets["evaluation"]:
        raise ValueError("Train/evaluation scenes overlap")
    return info, provenance, rows


def train_stats(root, train):
    import pyarrow.parquet as pq
    from lerobot.datasets.compute_stats import aggregate_stats
    from lerobot.datasets.io_utils import cast_stats_to_numpy, serialize_dict, write_stats
    from lerobot.utils.utils import unflatten_dict

    selected = {}
    for path in sorted((Path(root) / "meta/episodes").rglob("*.parquet")):
        fields = ["episode_index", *(key for key in pq.read_schema(path).names if key.startswith("stats/"))]
        for row in pq.read_table(path, columns=fields).to_pylist():
            index = row.pop("episode_index")
            if index in train:
                selected[index] = cast_stats_to_numpy(unflatten_dict(row)["stats"])
    if set(selected) != set(train):
        raise ValueError("Missing per-episode statistics for the training split")
    stats = aggregate_stats([selected[index] for index in train])
    if read_json(Path(root) / "meta/stats.json") != serialize_dict(stats):
        write_stats(stats, Path(root))


def prepare_dataset(args):
    root = args.dataset.resolve()
    info, provenance, rows = dataset_contract(root)
    train = provenance["split"]["train"]
    train_stats(root, train)
    summary = {
        "dataset": str(root),
        "episodes": info["total_episodes"],
        "train": len(train),
        "evaluation": len(provenance["split"]["evaluation"]),
        "frames": info["total_frames"],
        "train_frames": sum(rows[i]["exported_frames"] for i in train),
        "train_only_stats": True,
        "scenes": {
            "train": sorted({rows[i]["scene_id"] for i in train}),
            "evaluation": sorted({rows[i]["scene_id"] for i in provenance["split"]["evaluation"]}),
        },
    }
    print(json.dumps(summary, indent=2, ensure_ascii=False))


def pilot_limits(args):
    import pyarrow.parquet as pq

    root = args.dataset.resolve()
    info, provenance, rows = dataset_contract(root)
    train = set(provenance["split"]["train"])
    worst = np.zeros(len(JOINTS), dtype=float)
    frames = 0
    for path in sorted((root / "data").rglob("*.parquet")):
        table = pq.read_table(path, columns=["episode_index", "observation.state", "action"])
        for row in table.to_pylist():
            if row["episode_index"] not in train:
                continue
            state = np.asarray(row["observation.state"], dtype=float)
            action = np.asarray(row["action"], dtype=float)
            worst = np.maximum(worst, np.abs(action - state))
            frames += 1
    expected = sum(rows[i]["exported_frames"] for i in train)
    if frames != expected or not np.isfinite(worst).all() or np.any(worst <= 0):
        raise ValueError("Training action/state statistics are incomplete or non-positive")
    try:
        source = str(root.relative_to(ROOT))
    except ValueError:
        source = str(root)
    limits = {
        "calibration_sha256": provenance["calibration_sha256"],
        "action_hz": info["fps"],
        "action_order": list(JOINTS),
        "max_step_per_joint": worst.tolist(),
        "training_frames": frames,
        "source_dataset": source,
        "train_episodes": len(train),
        "metric": "max_abs_action_minus_state",
    }
    output = args.output.resolve()
    if output.exists() and not args.force:
        raise FileExistsError(f"{output} already exists; pass --force to replace it")
    write_json(output, limits)
    print(json.dumps({"limits": str(output), **limits}, indent=2))


def deployment_manifest(args):
    root = args.dataset.resolve()
    info, provenance, _ = dataset_contract(root)
    checkpoint = args.checkpoint.resolve()
    config = read_json(checkpoint / "config.json")
    if config.get("type") != "act" or config.get("n_obs_steps", 1) != 1:
        raise ValueError("Expected a single-frame ACT checkpoint")
    inputs = config.get("input_features", {})
    if inputs.get("observation.state", {}).get("shape") != [6] or config.get("output_features", {}).get("action", {}).get("shape") != [6]:
        raise ValueError("ACT checkpoint must declare six-dimensional state and action")
    if set(inputs) != {"observation.state", *CAMERAS} or any(inputs[key].get("shape") != [3, 480, 640] for key in CAMERAS):
        raise ValueError("ACT checkpoint must declare top and wrist 480x640 cameras")
    if not isinstance(config.get("chunk_size"), int) or config["chunk_size"] < 1:
        raise ValueError("ACT checkpoint has no valid chunk_size")
    output = args.output.resolve()
    if output.exists() and not args.force:
        raise FileExistsError(f"{output} already exists; pass --force to replace it")
    output.parent.mkdir(parents=True, exist_ok=True)
    revision = sha256(checkpoint / "model.safetensors")
    manifest = freeze_checkpoint(checkpoint, output, revision=revision, action_hz=info["fps"])
    manifest.data.update(
        state_units=UNITS,
        action_units=UNITS,
        action_mode="absolute",
        calibration_sha256=provenance["calibration_sha256"],
        compatibility_evidence=args.evidence or "D-box pen dual-view SCS215 demonstration data; shadow pending",
        max_chunk_steps=config["chunk_size"],
    )
    for key, camera in manifest.data["cameras"].items():
        camera["source"] = CAMERAS[key]
    manifest.validate()
    manifest.check_model_config(config)
    write_json(output, manifest.data)
    print(json.dumps({
        "manifest": str(output),
        "fingerprint": Manifest.load(output).fingerprint,
        "checkpoint": manifest.data["checkpoint"],
        "max_chunk_steps": manifest.data["max_chunk_steps"],
        "cameras": manifest.data["cameras"],
    }, indent=2))


def sample(args):
    from PIL import Image
    import pyarrow.parquet as pq

    root = args.dataset.resolve()
    _, provenance, rows = dataset_contract(root)
    allowed = provenance["split"]["evaluation"]
    episode = allowed[len(allowed) // 2] if args.episode is None else args.episode
    if episode not in allowed:
        raise ValueError(f"Select a held-out evaluation episode from {allowed}")
    for path in sorted((root / "data").rglob("*.parquet")):
        parquet = pq.ParquetFile(path)
        for group in range(parquet.num_row_groups):
            group_ids = parquet.read_row_group(group, columns=["episode_index"])["episode_index"].to_pylist()
            if episode not in group_ids:
                continue
            indices = [i for i, value in enumerate(group_ids) if value == episode]
            index = indices[len(indices) // 2]
            frame = parquet.read_row_group(group, columns=["observation.state", *CAMERAS]).slice(index, 1).to_pylist()[0]
            images = {
                name: np.asarray(Image.open(io.BytesIO(frame[key]["bytes"])).convert("RGB"))
                for key, name in CAMERAS.items()
            }
            output = args.output.resolve()
            output.parent.mkdir(parents=True, exist_ok=True)
            if output.exists() and not args.force:
                raise FileExistsError(f"{output} already exists; pass --force to replace it")
            with output.open("wb") as stream:
                np.savez_compressed(stream, state=np.asarray(frame["observation.state"], dtype=np.float32), **images)
            print(json.dumps({"episode_index": episode, "scene_id": rows[episode]["scene_id"],
                              "task": rows[episode]["task"], "sample": str(output)}, ensure_ascii=False))
            return
    raise ValueError(f"Could not locate evaluation episode {episode}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    prepare = commands.add_parser("prepare-dataset", help="Validate the D-box export and recompute train-only statistics")
    prepare.add_argument("--dataset", type=Path, required=True)
    prepare.set_defaults(run=prepare_dataset)
    limits = commands.add_parser("limits", help="Write pilot step limits from training |action - state|")
    limits.add_argument("--dataset", type=Path, required=True)
    limits.add_argument("--output", type=Path, required=True)
    limits.add_argument("--force", action="store_true")
    limits.set_defaults(run=pilot_limits)
    manifest = commands.add_parser("manifest", help="Freeze a deployable ACT manifest with SCS215 semantics")
    manifest.add_argument("--dataset", type=Path, required=True)
    manifest.add_argument("--checkpoint", type=Path, required=True)
    manifest.add_argument("--output", type=Path, required=True)
    manifest.add_argument("--evidence", help="Operator-visible compatibility evidence line")
    manifest.add_argument("--force", action="store_true")
    manifest.set_defaults(run=deployment_manifest)
    extract = commands.add_parser("sample", help="Extract a held-out observation for offline dry-run")
    extract.add_argument("--dataset", type=Path, required=True)
    extract.add_argument("--episode", type=int)
    extract.add_argument("--output", type=Path, required=True)
    extract.add_argument("--force", action="store_true")
    extract.set_defaults(run=sample)
    args = parser.parse_args()
    try:
        args.run(args)
    except (FileExistsError, FileNotFoundError, KeyError, OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"{type(exc).__name__}: {exc}\n")


if __name__ == "__main__":
    main()
