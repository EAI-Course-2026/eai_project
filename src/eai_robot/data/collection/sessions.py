"""Session manifests, episode lifecycle, validation and dataset export."""
from collections import defaultdict
from contextlib import contextmanager
import fcntl
import json
from pathlib import Path
import re
import sys
from tempfile import TemporaryDirectory

from eai_robot.core.contracts import JOINTS, UNITS, Manifest, installed_framework_sha, sha256
from eai_robot.data.recording import validate_episode
from . import demo_collection as collection

SPLITS = ("train", "evaluation")


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def zero_digest(arm):
    sidecar = Path(arm["calibration"]).with_suffix(".zero.json")
    return sha256(sidecar) if sidecar.exists() else None


def capture_manifest(path, follower_arm, leader_arm, cameras, action_hz, *, invert_joints=()):
    fps = min(camera["fps"] for camera in cameras.values())
    if type(action_hz) is not int or not 0 < action_hz <= fps:
        raise ValueError("采样频率必须为正整数，且不超过最慢的相机帧率")
    capture_modes = {}
    for name, camera in cameras.items():
        mode = {key: camera[key] for key in ("width", "height", "fps")}
        rotation = camera.get("rotation", 0) % 360
        if rotation in (90, 270):
            mode["width"], mode["height"] = mode["height"], mode["width"]
        if rotation:
            mode["rotation"] = rotation
        capture_modes[name] = mode
    data = {
        "schema_version": 1,
        "policy_type": "fake",
        "framework_sha": installed_framework_sha(),
        "state_order": list(JOINTS),
        "action_order": list(JOINTS),
        "state_units": UNITS,
        "action_units": UNITS,
        "action_mode": "absolute",
        "action_hz": action_hz,
        "max_chunk_steps": 1,
        "cameras": {
            f"observation.images.{name}": {"source": name, "shape": [3, camera["height"], camera["width"]]}
            for name, camera in cameras.items()
        },
        "calibration_sha256": sha256(Path(follower_arm["calibration"])),
        "leader_calibration_sha256": sha256(Path(leader_arm["calibration"])),
        "leader_zero_sha256": zero_digest(leader_arm),
        "follower_zero_sha256": zero_digest(follower_arm),
        "leader_arm": "A",
        "follower_arm": "B",
        "motion_verified": False,
        "compatibility_evidence": "Human-operated A leader and B follower",
        "collection_mapping": "direct_relative_scs215_counts_and_gripper_opening",
        "leader_inverted_joints": list(invert_joints),
        "capture_modes": capture_modes,
    }
    manifest = Manifest(path, data)
    manifest.validate()
    return manifest


def setup_manifest(session, manifest):
    if session.exists():
        if Manifest.load(manifest.path).fingerprint != manifest.fingerprint:
            raise ValueError("设备标定、跟随映射、相机尺寸或朝向、采样配置已改变，请另开一个录制目录")
        return manifest
    session.mkdir(parents=True)
    for bucket in ("episodes", "discarded"):
        for split in SPLITS:
            (session / bucket / split).mkdir(parents=True)
    write_json(manifest.path, manifest.data)
    write_json(session / "session.json", {"mode": "leader_follower"})
    return manifest


@contextmanager
def session_lock(session):
    if not (session / "session.json").is_file():
        raise ValueError("还没有录制会话。请先启动录制。")
    with (session / ".lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError("This session is in use by another command") from exc
        yield


def episodes(session, bucket):
    for split in SPLITS:
        for path in sorted((session / bucket / split).iterdir()):
            if path.is_dir() and not path.is_symlink():
                yield split, path


def collection_progress(session, group, split):
    slots = list(collection.cards(group, split))
    active = {}
    if session.exists():
        for role, path in episodes(session, "episodes"):
            if role != split or not (path / "collection.json").is_file():
                continue
            metadata = collection.read_collection(path)
            if metadata["plan_id"] == collection.PLAN_ID and metadata["collection_group"] == group:
                header = read_json(path / "episode.json")
                slot = metadata["slot"]
                if slot in active:
                    raise ValueError(f"采集卡 {slot} 重复，请废弃其中一条")
                active[slot] = (path, header.get("outcome") == "success")
    saved = sum(kept for _, kept in active.values())
    if group == "A" and split == "train":
        for card in slots:
            entry = active.get(card["slot"])
            if entry is None:
                return saved, len(slots), [], card
            path, kept = entry
            if not kept:
                return saved, len(slots), [path.name], None
        return saved, len(slots), [], None
    pending = [path.name for path, kept in active.values() if not kept]
    next_card = next((card for card in slots if card["slot"] not in active), None)
    return saved, len(slots), pending, next_card


def move_episode(session, episode_id, *, restore=False):
    source, destination = ("discarded", "episodes") if restore else ("episodes", "discarded")
    matches = [(split, path) for split, path in episodes(session, source) if path.name == episode_id]
    if len(matches) != 1:
        raise ValueError(f"Expected one episode named {episode_id} in {source}")
    split, path = matches[0]
    target = session / destination / split / episode_id
    if target.exists() or target.is_symlink():
        raise FileExistsError(f"Episode already exists: {target}")
    path.rename(target)
    print(f"{episode_id} → {destination}/{split}")


def keep_episode(path, manifest):
    header = read_json(path / "episode.json")
    if header["mode"] != "demonstration" or not header["complete"] or not header["frames"]:
        raise ValueError("只有完整且有数据的遥操记录可以保留")
    validate_episode(path, manifest, demonstrations=True, require_success=False)
    header["outcome"] = "success"
    temporary = path / "episode.json.pending"
    write_json(temporary, header)
    temporary.replace(path / "episode.json")
    print(f"已保留 {path.name}（{header['frames']} 帧）")


def check(session, manifest, *, require_split=False, profile=None):
    selected, problems = [], []
    planned = set()
    legacy = False
    for split, path in episodes(session, "episodes"):
        try:
            report = validate_episode(path, manifest, demonstrations=True, require_success=False)
            if report["header"]["outcome"] != "success":
                raise ValueError("通过数据校验，等待确认保留")
            scene = report["header"].get("scene_id")
            if not isinstance(scene, str) or not scene.strip():
                raise ValueError("Missing scene ID")
            if (path / "collection.json").is_file():
                metadata = collection.read_collection(path)
                collection.validate_capture_schema(manifest)
                collection.validate_card(metadata, split)
                key = (metadata["plan_id"], split, metadata["slot"])
                if key in planned:
                    raise ValueError(f"重复的采集卡 {metadata['slot']}")
                planned.add(key)
                if (metadata["split"] != split or metadata["scene_id"] != scene
                        or any(row["task"] != metadata["task"] for row in report["rows"])):
                    raise ValueError("采集卡与原始记录的任务、场景或划分不一致")
                if "annotation" not in metadata:
                    raise ValueError(f"子任务标注不完整，请运行 annotate {path.name}")
                collection.validate_annotation(metadata, metadata["annotation"], report["frames"])
            elif profile == "fineart":
                raise ValueError("FineART 导出要求带采集卡和子任务标注的记录")
            else:
                legacy = True
            selected.append((split, path, scene))
            print(f"可导出 {path.name}（{report['frames']} 帧）")
        except (OSError, KeyError, TypeError, ValueError) as exc:
            try:
                detail = read_json(path / "episode.json").get("error", str(exc))
            except (OSError, ValueError):
                detail = str(exc)
            problems.append(f"{path.name}：{detail}")
    scenes = {split: {scene for role, _, scene in selected if role == split} for split in SPLITS}
    for split in SPLITS:
        if not scenes[split]:
            message = f"{split} 尚无已保留记录，导出前需补齐"
            if require_split:
                problems.append(message)
            else:
                print(message)
    if overlap := scenes["train"] & scenes["evaluation"]:
        problems.append(f"Scenes used in both splits: {', '.join(sorted(overlap))}")
    if planned and legacy:
        problems.append("冻结方案的采集卡与通用录制请分开会话导出")
    for problem in problems:
        print(f"FAIL {problem}", file=sys.stderr)
    return selected, problems


def hold_out_a(selected, count):
    strata = defaultdict(list)
    seen_scenes = set()
    for role, path, scene_id in selected:
        card = collection.read_collection(path)
        scene = card["scene"]
        if role != "train" or card["collection_group"] != "A" or scene_id in seen_scenes:
            raise ValueError("自动留出只支持尚无 evaluation 记录、场景 ID 唯一的 A 组")
        seen_scenes.add(scene_id)
        strata[scene["target_color"], scene["target_zone"]].append((card["slot"], path))
    if not strata or not all(len(items) > count for items in strata.values()):
        raise ValueError("每个已录制的颜色 × 摆位组合都须保留训练和评估样本")
    evaluation = set()
    for items in strata.values():
        items.sort()
        evaluation.update(items[len(items) * i // (count + 1)][1] for i in range(1, count + 1))
    return ([(role, path, scene) for role, path, scene in selected if path not in evaluation]
            + [("evaluation", path, scene) for _, path, scene in selected if path in evaluation])


def build(args, session, manifest):
    from eai_robot.data.datasets import export_dataset

    if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_-]*", args.name) or args.name in {"episodes", "discarded"}:
        raise ValueError("Provide a new dataset directory name using letters, numbers, hyphens or underscores")
    target = session / args.name
    if target.exists() or target.is_symlink():
        raise FileExistsError(f"{target} already exists; choose another --name")
    selected, problems = check(session, manifest, require_split=not args.holdout_per_stratum, profile=args.profile)
    if problems:
        raise ValueError("Resolve the listed episode or split issues before exporting")
    if args.holdout_per_stratum:
        selected = hold_out_a(selected, args.holdout_per_stratum)
    split = {role: [i for i, (part, _, _) in enumerate(selected) if part == role] for role in SPLITS}
    annotations = {}
    for index, (role, path, _) in enumerate(selected):
        if not (path / "collection.json").is_file():
            continue
        record = collection.read_collection(path)
        if args.profile != "task" and (record.get("task_only") or (path / "automatic-return.jsonl").exists()):
            raise ValueError("自动归位回合仅支持 task 导出，不包含人工归位示范")
        annotation = record["annotation"]
        end = annotation["task_end_frame_exclusive"]
        frames = read_json(path / "episode.json")["frames"]
        segments = [
            {"frames": [start, stop], "kind": "manipulation", "instruction": instruction}
            for start, stop, instruction in zip(annotation["stage_starts"],
                                               [*annotation["stage_starts"][1:], end],
                                               annotation["instructions"], strict=True)
        ]
        if end < frames:
            segments.append({"frames": [end, frames], "kind": "arm_return", "instruction": collection.ARM_RETURN})
        task = record["task"]
        if args.profile == "fineart":
            task = f"{task.rstrip('.')}, then return the arm to its resting position."
        annotations[index] = {
            key: record[key] for key in ("plan_id", "slot", "collection_group", "task_family", "scene_id", "scene")
        }
        annotations[index].update(
            schema_version=record["schema_version"], source_episode_id=f"{session.name}/{path.name}", episode_index=index,
            split=role, task=task, segments=segments, recorded_frames=frames,
            outcome={"success": True, "task_end_frame_exclusive": end,
                     "targets_placed": record["scene"].get("cubes_on_table_at_start", 1)},
            recoveries=annotation.get("recoveries", []),
        )
    with TemporaryDirectory(dir=session, prefix=".dataset-") as staging:
        root = Path(staging) / "dataset"
        split_file = Path(staging) / "split.json"
        write_json(split_file, split)
        result = export_dataset([path for _, path, _ in selected], manifest, root=root, repo_id=args.repo_id,
                                split_file=split_file, profile=args.profile, annotations=annotations)
        root.rename(target)
    print(json.dumps({**result, "root": str(target), "split": split}, indent=2))


def active_episode(session, episode_id):
    matches = [path for _, path in episodes(session, "episodes") if path.name == episode_id]
    if len(matches) != 1:
        raise ValueError(f"Expected one active episode named {episode_id}")
    return matches[0]
