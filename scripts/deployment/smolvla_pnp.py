"""Publish the A-group task dataset and run its locked SmolVLA workflow."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from eai_robot.core.contracts import JOINTS, UNITS, Manifest, sha256
from eai_robot.policies.inference.artifacts import freeze_checkpoint

BASE = ROOT / "checkpoints/smolvla_base.bundle.local.json"
CAMERAS = {"observation.images.top": "top", "observation.images.wrist": "wrist"}


def read_json(path):
    return json.loads(path.read_text())


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n")


def dataset_contract(root):
    info = read_json(root / "meta/info.json")
    provenance = read_json(root / "meta/eai_provenance.json")
    rows = [json.loads(line) for line in (root / "meta/eai_episodes.jsonl").read_text().splitlines()]
    train, evaluation = (provenance["split"][key] for key in ("train", "evaluation"))
    if (provenance["export_profile"] != "task" or info["fps"] != 15 or not train or not evaluation
            or sorted(train + evaluation) != list(range(info["total_episodes"]))
            or any(provenance[key] != UNITS for key in ("state_units", "action_units"))):
        raise ValueError("Expected a split 15 Hz A-group task dataset in SCS215 calibrated units")
    if ([row["episode_index"] for row in rows] != list(range(info["total_episodes"]))
            or any(row["collection_group"] != "A" or row["task_family"] != "cube_target_to_box"
                   or row["split"] != ("train" if row["episode_index"] in train else "evaluation")
                   or row["exported_frames"] != row["outcome"]["task_end_frame_exclusive"]
                   for row in rows)
            or sum(row["exported_frames"] for row in rows) != info["total_frames"]
            or {rows[i]["scene_id"] for i in train} & {rows[i]["scene_id"] for i in evaluation}):
        raise ValueError("Episode metadata, frame counts or scene split do not match the export")
    if {key for key in info["features"] if key.startswith("observation.images.")} != set(CAMERAS):
        raise ValueError("Expected the top and wrist views")
    for key in ("action", "observation.state"):
        if info["features"][key]["names"] != [f"{name}.pos" for name in JOINTS]:
            raise ValueError(f"Unexpected joint order for {key}")
    return info, provenance, rows


def train_stats(root, train):
    import pyarrow.parquet as pq
    from lerobot.datasets.compute_stats import aggregate_stats
    from lerobot.datasets.io_utils import cast_stats_to_numpy, serialize_dict, write_stats
    from lerobot.utils.utils import unflatten_dict

    selected = {}
    for path in sorted((root / "meta/episodes").rglob("*.parquet")):
        fields = ["episode_index", *(key for key in pq.read_schema(path).names if key.startswith("stats/"))]
        for row in pq.read_table(path, columns=fields).to_pylist():
            index = row.pop("episode_index")
            if index in train:
                selected[index] = cast_stats_to_numpy(unflatten_dict(row)["stats"])
    if set(selected) != set(train):
        raise ValueError("Missing per-episode statistics for the training split")
    stats = aggregate_stats([selected[index] for index in train])
    if read_json(root / "meta/stats.json") != serialize_dict(stats):
        write_stats(stats, root)


def prepare_dataset(root):
    info, provenance, rows = dataset_contract(root)
    train = provenance["split"]["train"]
    train_stats(root, train)
    counts = Counter((row["split"], row["scene"]["target_color"], row["scene"]["target_zone"]) for row in rows)
    table = "\n".join(f"| {split} | {color} | {zone} | {count} |"
                      for (split, color, zone), count in sorted(counts.items()))
    (root / "README.md").write_text(
        "---\ntags:\n- lerobot\n- robotics\n- so101\n---\n\n"
        "# SO-101 A-group single-cube pick and place\n\n"
        f"{info['total_episodes']} successful teleoperation episodes and {info['total_frames']} frames. "
        "Two RGB views (top and wrist), 15 Hz, six absolute joint targets in SCS215 calibrated percent. "
        "The instruction names a red or blue cube. Each episode ends at task completion before arm reset.\n\n"
        "| Export split | Cube | Position | Episodes |\n| --- | --- | --- | ---: |\n"
        f"{table}\n\n"
        "Evaluation episodes were held out by color and placement from the recorded session. "
        "They are for offline evaluation in the same setup. Training episode IDs are in "
        "`meta/eai_provenance.json`; normalization in `meta/stats.json` uses those episodes only.\n",
        encoding="utf-8",
    )
    return info


def publish(args):
    from huggingface_hub import HfApi, hf_hub_download

    root = args.dataset.resolve()
    info = prepare_dataset(root)
    api = HfApi()
    api.create_repo(args.repo_id, repo_type="dataset", private=True, exist_ok=True)
    if not api.dataset_info(args.repo_id).private:
        raise ValueError("The destination must be private")
    result = api.upload_folder(repo_id=args.repo_id, repo_type="dataset", folder_path=root,
                               allow_patterns=["README.md", "meta/*", "data/*"],
                               commit_message="Publish SO-101 A-group demonstrations")
    remote = api.dataset_info(args.repo_id, revision=result.oid, files_metadata=True)
    uploaded = {item.rfilename: item.size for item in remote.siblings}
    expected = {str(path.relative_to(root)): path.stat().st_size
                for folder in ("meta", "data") for path in (root / folder).rglob("*") if path.is_file()}
    expected["README.md"] = (root / "README.md").stat().st_size
    if not remote.private or any(uploaded.get(name) != size for name, size in expected.items()):
        raise ValueError("Hub file list or privacy does not match the local export")
    for name in ("meta/info.json", "meta/eai_provenance.json", "meta/stats.json"):
        copy = hf_hub_download(args.repo_id, name, repo_type="dataset", revision=result.oid,
                               cache_dir=args.cache)
        if sha256(Path(copy)) != sha256(root / name):
            raise ValueError(f"Hub verification failed for {name}")
    api.create_tag(args.repo_id, tag="v3.0", revision=result.oid, repo_type="dataset", exist_ok=True)
    print(json.dumps({"url": f"https://huggingface.co/datasets/{args.repo_id}", "revision": result.oid,
                      "episodes": info["total_episodes"], "frames": info["total_frames"],
                      "bytes": sum(expected.values()), "private": True}))


def base_assets(bundle_path):
    bundle = read_json(bundle_path)
    manifest = Manifest(bundle_path, bundle)
    manifest.verify_files()
    asset = bundle["assets"]["vlm_model_name"]
    return manifest.root, manifest.artifact_path(asset["path"]), asset


def training_source(args, base, train_ids):
    if args.init_checkpoint is None:
        return base
    checkpoint = args.init_checkpoint.resolve()
    config = read_json(checkpoint / "train_config.json")
    dataset = config["dataset"]
    if (config["policy"]["type"] != "smolvla" or dataset["repo_id"] != args.repo_id
            or dataset["episodes"] != train_ids):
        raise ValueError("Expected a SmolVLA checkpoint trained on the same dataset and training split")
    if not (checkpoint / "model.safetensors").is_file():
        raise FileNotFoundError(checkpoint / "model.safetensors")
    return checkpoint


def train(args):
    import torch

    if args.device == "mps" and not torch.backends.mps.is_available():
        raise RuntimeError("MPS is unavailable in this process. Use a Metal-enabled terminal or pass --device cpu.")
    if args.device == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable in this process.")
    root = args.dataset.resolve()
    info, provenance, rows = dataset_contract(root)
    train_ids = provenance["split"]["train"]
    stats = read_json(root / "meta/stats.json")
    if stats["action"]["count"] != [sum(rows[index]["exported_frames"] for index in train_ids)]:
        raise ValueError("Run prepare-dataset first to compute train-only normalization")
    source, assets, _ = base_assets(args.base.resolve())
    source = training_source(args, source, train_ids)
    if args.smoke:
        train_ids = train_ids[:2]
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        raise FileExistsError(output)
    with TemporaryDirectory(prefix=".smolvla-input-", dir=output.parent) as temporary:
        prepared = Path(temporary)
        for path in source.iterdir():
            if path.is_file():
                shutil.copy2(path, prepared / path.name)
        if (source / "tokenizer").is_dir():
            shutil.copytree(source / "tokenizer", prepared / "tokenizer")
        config = read_json(prepared / "config.json")
        config["input_features"] = {
            "observation.state": {"type": "STATE", "shape": [6]},
            **{key: {"type": "VISUAL", "shape": [3, *info["features"][key]["shape"][:2]]} for key in CAMERAS},
        }
        config.update(vlm_model_name=str(assets), load_vlm_weights=False,
                      n_action_steps=6, device=args.device, push_to_hub=False)
        if args.learning_rate is not None:
            if not math.isfinite(args.learning_rate) or args.learning_rate < config["scheduler_decay_lr"]:
                raise ValueError("Learning rate must be finite and at least the scheduler decay rate")
            config["optimizer_lr"] = args.learning_rate
        write_json(prepared / "config.json", config)
        processor = read_json(prepared / "policy_preprocessor.json")
        tokenizer, = [step for step in processor["steps"] if step["registry_name"] == "tokenizer_processor"]
        tokenizer["config"]["tokenizer_name"] = str(assets)
        write_json(prepared / "policy_preprocessor.json", processor)
        steps = 1 if args.smoke else args.steps
        command = [
            str(Path(sys.executable).with_name("lerobot-train")),
            f"--policy.path={prepared}", f"--dataset.root={root}", f"--dataset.repo_id={args.repo_id}",
            f"--dataset.episodes={json.dumps(train_ids, separators=(',', ':'))}",
            f"--output_dir={output}", f"--steps={steps}", f"--batch_size={1 if args.smoke else args.batch_size}",
            f"--num_workers={0 if args.smoke or args.device != 'cuda' else 4}",
            f"--save_freq={1 if args.smoke else args.save_every}", f"--log_freq={100 if not args.smoke else 1}",
            "--env_eval_freq=0", "--trackio.enable=false", "--policy.push_to_hub=false", f"--seed={args.seed}",
        ]
        subprocess.run(command, check=True)


def prepare_inference(args):
    _, provenance, _ = dataset_contract(args.dataset.resolve())
    source = args.checkpoint.resolve()
    output = args.output.resolve()
    config = read_json(source / "config.json")
    if config["type"] not in {"smolvla", "act"} or {key for key in config["input_features"] if key.startswith("observation.images.")} != set(CAMERAS):
        raise ValueError("Expected a SmolVLA or ACT checkpoint trained on top and wrist")
    if output.exists():
        raise FileExistsError(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent, prefix=".pnp-export-") as temporary:
        stage = Path(temporary) / "bundle"
        stage.mkdir()
        model = stage / "model"
        shutil.copytree(source, model)
        manifest_assets = {}
        if config["type"] == "smolvla":
            _, assets, asset = base_assets(args.base.resolve())
            relative_assets = Path("assets/vlm_model_name")
            shutil.copytree(assets, model / relative_assets, ignore=shutil.ignore_patterns(".cache"))
            manifest_assets["vlm_model_name"] = {**asset, "path": relative_assets.as_posix()}
        manifest = freeze_checkpoint(
            model, stage / "manifest.json", revision=sha256(model / "model.safetensors"), action_hz=15,
            assets=manifest_assets,
        )
        manifest.data.update(state_units=UNITS, action_units=UNITS, action_mode="absolute",
                             calibration_sha256=provenance["calibration_sha256"],
                             compatibility_evidence="A-group dual-view demonstrated SCS215 data; shadow pending")
        for key, camera in manifest.data["cameras"].items():
            camera["source"] = CAMERAS[key]
        manifest.validate()
        write_json(manifest.path, manifest.data)
        stage.rename(output)
    print(output / "manifest.json")


def sample(args):
    import io

    import numpy as np
    import pyarrow.parquet as pq
    from PIL import Image

    root = args.dataset.resolve()
    _, provenance, rows = dataset_contract(root)
    allowed = provenance["split"]["evaluation"]
    episode = allowed[0] if args.episode is None else args.episode
    if episode not in allowed:
        raise ValueError(f"Select a held-out episode from {allowed}")
    for path in sorted((root / "data").rglob("*.parquet")):
        parquet = pq.ParquetFile(path)
        for group in range(parquet.num_row_groups):
            group_ids = parquet.read_row_group(group, columns=["episode_index"])["episode_index"].to_pylist()
            if episode not in group_ids:
                continue
            indices = [i for i, value in enumerate(group_ids) if value == episode]
            index = indices[len(indices) // 2]
            frame = parquet.read_row_group(group, columns=["observation.state", *CAMERAS]).slice(index, 1).to_pylist()[0]
            images = {name: np.asarray(Image.open(io.BytesIO(frame[key]["bytes"])).convert("RGB"))
                      for key, name in CAMERAS.items()}
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open("xb") as stream:
                np.savez_compressed(stream, state=np.asarray(frame["observation.state"], dtype=np.float32), **images)
            print(json.dumps({"episode_index": episode, "task": rows[episode]["task"], "sample": str(args.output)}))
            return
    raise ValueError(f"Could not locate held-out episode {episode}")


def prepare_hardware(args):
    from eai_robot.config import load_config
    from eai_robot.runtime.pair_config import arm_config, follower_cameras

    manifest = Manifest.load(args.manifest)
    settings = load_config()
    teleop = settings.get("teleop", {})
    follower = arm_config(settings, teleop.get("follower", "arm_02"))
    manifest.require_robot_semantics(follower["calibration"])
    follower["cameras"] = follower_cameras(teleop, require_dual=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.output.exists():
        if read_json(args.output) != follower:
            raise FileExistsError(f"{args.output} has different hardware settings; choose a new output path")
    else:
        with args.output.open("x", encoding="utf-8") as stream:
            json.dump(follower, stream, indent=2)
            stream.write("\n")
    print(args.output)
    if args.shadow_budgets:
        budgets = {"response_timeout_s": 1.5}
        args.shadow_budgets.parent.mkdir(parents=True, exist_ok=True)
        if args.shadow_budgets.exists():
            if read_json(args.shadow_budgets) != budgets:
                raise FileExistsError(f"{args.shadow_budgets} has different settings; choose a new path")
        else:
            with args.shadow_budgets.open("x", encoding="utf-8") as stream:
                json.dump(budgets, stream, indent=2)
                stream.write("\n")
        print(args.shadow_budgets)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    for name, run in (("publish", publish), ("train", train), ("prepare-inference", prepare_inference), ("sample", sample)):
        command = commands.add_parser(name)
        command.set_defaults(run=run)
        command.add_argument("--dataset", type=Path, required=True)
        if name != "publish":
            command.add_argument("--output", type=Path, required=True)
        if name in {"train", "publish"}:
            command.add_argument("--repo-id", required=True)
        if name in {"train", "prepare-inference"}:
            command.add_argument("--base", type=Path, default=BASE)
    local = commands.add_parser("prepare-dataset")
    local.add_argument("--dataset", type=Path, required=True)
    local.set_defaults(run=lambda args: print(json.dumps(prepare_dataset(args.dataset.resolve())["splits"])))
    hardware = commands.add_parser("prepare-hardware")
    hardware.add_argument("--manifest", type=Path, required=True)
    hardware.add_argument("--output", type=Path, required=True)
    hardware.add_argument("--shadow-budgets", type=Path, help="Write separate read-only shadow transport settings")
    hardware.set_defaults(run=prepare_hardware)
    commands.choices["publish"].add_argument("--cache", type=Path)
    commands.choices["train"].add_argument("--device", choices=("cpu", "mps", "cuda"), default="mps")
    commands.choices["train"].add_argument("--steps", type=int, default=5000)
    commands.choices["train"].add_argument("--batch-size", type=int, default=4)
    commands.choices["train"].add_argument("--smoke", action="store_true")
    commands.choices["train"].add_argument("--init-checkpoint", type=Path,
                                           help="Initialize from a pretrained_model directory with a fresh optimizer and scheduler")
    commands.choices["train"].add_argument("--learning-rate", type=float, help="Override the policy's peak learning rate")
    commands.choices["train"].add_argument("--save-every", type=int, default=1000)
    commands.choices["train"].add_argument("--seed", type=int, default=42)
    commands.choices["prepare-inference"].add_argument("--checkpoint", type=Path, required=True)
    commands.choices["sample"].add_argument("--episode", type=int)
    args = parser.parse_args()
    if args.command == "train":
        if min(args.steps, args.batch_size, args.save_every) < 1:
            parser.error("--steps, --batch-size and --save-every must be positive")
    args.run(args)


if __name__ == "__main__":
    main()
