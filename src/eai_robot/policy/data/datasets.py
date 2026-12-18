"""Offline conversion of successful operator episodes and checked training recipes."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import numpy as np

from eai_robot.policy.contracts import JOINTS, UNITS, sha256
from eai_robot.policy.data.recording import validate_episode


def write_subtasks(root, annotations):
    from lerobot.annotations.steerable_pipeline.reader import iter_episodes
    from lerobot.annotations.steerable_pipeline.staging import EpisodeStaging
    from lerobot.annotations.steerable_pipeline.writer import LanguageColumnsWriter
    from lerobot.datasets.io_utils import load_info, write_info
    from lerobot.datasets.language import language_feature_info

    records = list(iter_episodes(root))
    if {record.episode_index for record in records} != set(annotations):
        raise ValueError("Exported episodes do not match the subtask annotations")
    with TemporaryDirectory(dir=Path(root).parent) as staging:
        staging = Path(staging)
        for record in records:
            segments = annotations[record.episode_index]["segments"]
            EpisodeStaging(staging, record.episode_index).write("plan", [
                {"role": "assistant", "content": segment["instruction"], "style": "subtask",
                 "timestamp": record.frame_timestamps[segment["frames"][0]], "camera": None, "tool_calls": None}
                for segment in segments
            ])
        LanguageColumnsWriter().write_all(records, staging, root)
    info = load_info(root)
    info.features.update(language_feature_info())
    write_info(info, root)


def export_dataset(episodes, manifest, *, root, repo_id, split_file, profile="task", annotations=None):
    """Local only; export actual sent commands as action labels, never model requests."""
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    import cv2
    annotations = annotations or {}
    if profile == "fineart" and set(annotations) != set(range(len(episodes))):
        raise ValueError("FineART requires annotations for every episode")
    episodes = [Path(p).resolve() for p in episodes]
    if len(episodes) < 2 or len(set(episodes)) != len(episodes):
        raise ValueError("At least two distinct episodes required for held-out evaluation")
    split = json.loads(Path(split_file).read_text())
    train, evaluation = split.get("train", []), split.get("evaluation", [])
    if not train or not evaluation or len(set(train + evaluation)) != len(train + evaluation) or set(train + evaluation) != set(range(len(episodes))):
        raise ValueError("Explicit disjoint episode-level train/evaluation split must cover all episodes")
    hz = manifest.data["action_hz"]
    if hz != int(hz):
        raise ValueError("LeRobot export currently requires integer action_hz")
    reports = [validate_episode(p, manifest, demonstrations=True) for p in episodes]
    scene_ids = [r["header"].get("scene_id") for r in reports]
    if any(not isinstance(s, str) or not s.strip() for s in scene_ids):
        raise ValueError("Every demonstration needs an explicit scene_id")
    if {scene_ids[i] for i in train} & {scene_ids[i] for i in evaluation}:
        raise ValueError("Train/evaluation scenes must be disjoint")
    features = {"observation.state": {"dtype": "float32", "shape": (6,), "names": [f"{n}.pos" for n in JOINTS]}, "action": {"dtype": "float32", "shape": (6,), "names": [f"{n}.pos" for n in JOINTS]}}
    for key, spec in manifest.data["cameras"].items():
        features[key] = {"dtype": "image", "shape": (spec["shape"][1], spec["shape"][2], 3), "names": ["height", "width", "channels"]}
    dataset = LeRobotDataset.create(repo_id=repo_id, fps=int(hz), root=Path(root),
                                    robot_type="scs215_so101_follower", features=features,
                                    use_videos=False, image_writer_threads=4)
    exported_frames = []
    try:
        for index, (directory, report) in enumerate(zip(episodes, reports)):
            annotation = annotations.get(index)
            rows = report["rows"]
            if annotation and profile == "task":
                rows = rows[:annotation["outcome"]["task_end_frame_exclusive"]]
            for row in rows:
                with np.load(directory / row["frame"], allow_pickle=False) as obs:
                    frame = {"observation.state": obs["state"].astype(np.float32), "action": np.asarray(row["sent"], dtype=np.float32), "task": annotation["task"] if annotation else row["task"]}
                    for key, spec in manifest.data["cameras"].items():
                        image = obs[spec["source"]]
                        size = (spec["shape"][2], spec["shape"][1])
                        frame[key] = image if image.shape[:2] == size[::-1] else cv2.resize(image, size)
                    dataset.add_frame(frame)
            dataset.save_episode()
            exported_frames.append(len(rows))
    finally:
        dataset.finalize()
    if profile == "fineart":
        write_subtasks(Path(root), annotations)
    if train == list(range(len(train))) and evaluation == list(range(len(train), len(episodes))):
        from lerobot.datasets.io_utils import load_info, write_info

        info = load_info(Path(root))
        info.splits = {"train": f"0:{len(train)}", "evaluation": f"{len(train)}:{len(episodes)}"}
        write_info(info, Path(root))
    provenance = {"schema_version": 1, "manifest_fingerprint": manifest.fingerprint, "state_units": manifest.data["state_units"], "action_units": manifest.data["action_units"], "calibration_sha256": manifest.data["calibration_sha256"], "split": split, "episodes": [{"index": i, "journal_sha256": sha256(p / "frames.jsonl"), "frames": exported_frames[i]} for i, p in enumerate(episodes)]}
    if annotations:
        provenance["export_profile"] = profile
        with (Path(root) / "meta/eai_episodes.jsonl").open("w", encoding="utf-8") as stream:
            for index, annotation in annotations.items():
                row = {**annotation, "exported_frames": exported_frames[index]}
                stream.write(json.dumps(row, ensure_ascii=False) + "\n")
    (Path(root) / "meta/eai_provenance.json").write_text(json.dumps(provenance, indent=2) + "\n")
    return {"episodes": len(episodes), "frames": sum(exported_frames), "uploaded": False}


def training_recipe(policy_type, dataset_root, repo_id, *, output_dir, base_bundle=None, device="cuda"):
    """argv for `lerobot-train` in environments/training (official LeRobot 0.7.0).

    0.7.0 tracks runs with Trackio: the flag is `--trackio.enable`, there is no `--wandb.*`.
    """
    root = Path(dataset_root)
    info = json.loads((root / "meta/info.json").read_text())
    stats = json.loads((root / "meta/stats.json").read_text())
    provenance = json.loads((root / "meta/eai_provenance.json").read_text())
    if provenance["state_units"] != UNITS or provenance["action_units"] != UNITS:
        raise ValueError("Dataset must have verified SCS215 normalized units")
    if info["features"]["observation.state"]["shape"] != [6] or info["features"]["action"]["shape"] != [6]:
        raise ValueError("Dataset must contain six dimensional state and sent action")
    episodes = provenance["split"]["train"]
    if policy_type not in {"act", "smolvla", "pi05"}:
        raise ValueError("Supported training policies: act, smolvla, pi05")
    if device not in {"cpu", "mps", "cuda"}:
        raise ValueError("Training device must be cpu, mps or cuda")
    args = ["lerobot-train", f"--policy.type={policy_type}", f"--dataset.repo_id={repo_id}", f"--dataset.root={root}", "--dataset.episodes=" + json.dumps(episodes, separators=(",", ":")), f"--output_dir={output_dir}", f"--policy.device={device}", "--policy.push_to_hub=false", "--trackio.enable=false"]
    if policy_type != "act":
        if base_bundle is None:
            raise ValueError("A frozen training base bundle is required for VLA fine-tuning")
        from eai_robot.policy.contracts import FRAMEWORKS, Manifest
        bundle_path = Path(base_bundle).resolve()
        bundle = json.loads(bundle_path.read_text())
        if bundle.get("kind") != "training_base_bundle" or bundle.get("framework_sha") not in FRAMEWORKS or bundle.get("policy_type") != policy_type:
            raise ValueError("Training bundle policy/framework mismatch")
        # Artifact methods are shared; a base bundle has no deployment semantics.
        artifacts = Manifest(bundle_path, bundle)
        artifacts.verify_files()
        base_checkpoint = artifacts.root
        if "model.safetensors" not in bundle["files"]:
            raise ValueError("Training bundle is missing weights")
        args += [f"--policy.pretrained_path={base_checkpoint}"]
        field = "vlm_model_name" if policy_type == "smolvla" else "text_tokenizer_name"
        asset = bundle["assets"].get(field)
        if not asset:
            raise ValueError(f"Training bundle missing frozen {field}")
        args += [f"--policy.{field}={artifacts.artifact_path(asset['path'])}"]
        if policy_type == "smolvla":
            args += ["--policy.load_vlm_weights=false"]
    if policy_type == "pi05":
        for key in ("observation.state", "action"):
            if any(name not in stats.get(key, {}) for name in ("q01", "q99")):
                raise ValueError("PI05 QUANTILES requires q01/q99; compute stats before training")
        args += ["--policy.dtype=bfloat16", "--policy.gradient_checkpointing=true", "--policy.compile_model=false"]
    args += ["--batch_size=1", "--steps=20000"]
    notes = ["Start with GPU doctor and batch 1; tune memory and convergence using real evidence", "Base checkpoint config/settings and camera mapping must be reviewed against dataset; pretrained_path loads weights, not deployment settings", "This generates a recipe and does not launch training or upload data"]
    if policy_type != "act":
        notes.append(
            f"The base bundle records LeRobot build {FRAMEWORKS[bundle['framework_sha']][0]} "
            f"({bundle['framework_sha'][:7]}); environments/training runs official LeRobot 0.7.0. "
            "VLA fine-tuning on 0.7.0 is not verified."
        )
    return {"argv": args, "evaluation_episodes": provenance["split"]["evaluation"], "notes": notes}
