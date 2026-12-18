"""用 A 臂遥操 B 臂，录制和导出本地 LeRobot 数据集。"""

import argparse
from collections import defaultdict
from contextlib import ExitStack, contextmanager
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import re
import select
import sys
import subprocess
import termios
import tty
from tempfile import TemporaryDirectory
import time
import uuid

from eai_robot.applications.tools import demo_collection as collection
from eai_robot.calibration.servo.results import load as load_calibration
from eai_robot.config import ROOT, load_config
from eai_robot.policy.contracts import JOINTS, UNITS, Manifest, installed_framework_sha, sha256
from eai_robot.policy.data.recording import Journal, validate_episode
from eai_robot.policy.execution.leader_follower import (
    alignment, follow, fresh_observation, leader_state, passive_state,
)
from eai_robot.policy.execution.runner import HardwareOwner
from eai_robot.policy.execution.ready import ReturnPath, near, settled_at
from eai_robot.policy.execution import pair_ready
from eai_robot.policy.execution.reset import ResetSkill
from eai_robot.policy.execution.safety import Budgets
from eai_robot.vision.capture.orientation import normalize_rotation

SPLITS = ("train", "evaluation")
DEFAULT_SESSION = ROOT / "outputs/demos/a-b-direct"
COLLECTION_SESSION = ROOT / "outputs/demos/so101-pnp-b-v1"
ALIGNMENT_TOLERANCE = 1.0


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def arm_config(config, arm):
    settings = config.get("arms", {}).get(arm, {})
    if not settings.get("calibration"):
        raise ValueError(f"请在本机配置为 {arm} 登记专属标定")
    calibration = ROOT / settings["calibration"]
    if not calibration.is_file():
        raise ValueError(f"{arm} 的标定文件不存在：{calibration}")
    load_calibration(calibration)
    return {
        "port": settings.get("port") or "",
        "baudrate": settings.get("baudrate", 1_000_000),
        "calibration": str(calibration),
    }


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


def follower_cameras(settings, *, require_dual=False):
    from eai_robot.vision.capture.devices import list_devices

    specs = settings.get("cameras") or {"top": {"width": 640, "height": 480, "fps": 60}}
    if require_dual and not {"top", "wrist"} <= specs.keys():
        raise ValueError("双视角采集要求本机同时配置 [teleop.cameras.top] 和 [teleop.cameras.wrist]")
    devices = None
    result = {}
    for name, spec in specs.items():
        numbers = {key: spec.get(key, default) for key, default in (("width", 640), ("height", 480), ("fps", 60))}
        if any(type(value) is not int or value <= 0 for value in numbers.values()):
            raise ValueError(f"B 侧相机 {name} 的分辨率和帧率必须为正整数")
        rotation = normalize_rotation(spec.get("rotation", 0))
        if rotation in (90, 270):
            # LeRobot's width and height describe the image after rotation.
            numbers["width"], numbers["height"] = numbers["height"], numbers["width"]
        if rotation:
            numbers["rotation"] = -90 if rotation == 270 else rotation
        index = spec.get("index_or_path")
        if index is None:
            if devices is None:
                devices = list_devices()
            if not devices:
                raise ValueError("找不到相机。请接上 B 工位相机并检查相机权限。")
            wanted = spec.get("device")
            matches = [device for device in devices if wanted and device["name"] == wanted]
            if len(matches) == 1:
                index = matches[0]["index"]
                print(f"B 侧 {name}：{matches[0]['name']}（{index}），"
                      f"写盘 {numbers['width']}×{numbers['height']}，顺时针 {rotation}°")
            else:
                print(f"请选择 B 工位的 {name} 相机")
                for device in devices:
                    print(f"  {device['index']}: {device['name']}")
                index = int(input("相机序号："))
                if index not in {device["index"] for device in devices}:
                    raise ValueError("该相机序号不在设备列表内")
        if type(index) is not int or index < 0:
            raise ValueError(f"B 侧相机 {name} 的序号必须是非负整数")
        result[name] = {"index_or_path": index, **numbers}
    return result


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


def print_collection_progress(session, group, split, *, direct=False):
    saved, total, pending, next_card = collection_progress(session, group, split)
    print(f"{group} · {split} · 已保留 {saved}/{total} 条", flush=True)
    if pending:
        print(f"先用 keep 或 discard 处理 {', '.join(pending)}", flush=True)
    elif next_card:
        collection.print_card(next_card, total, direct=direct)
        return next_card
    return None


def print_progress(session, role):
    active = [path for split, path in episodes(session, "episodes") if split == role]
    discarded = sum(split == role for split, _ in episodes(session, "discarded"))
    saved = 0
    for path in active:
        try:
            header = read_json(path / "episode.json")
            saved += header["complete"] is True and header["outcome"] == "success"
        except (OSError, ValueError, KeyError, TypeError):
            continue
    print(f"{role} 进度 · 已录制 {len(active) + discarded} 条 · 已放弃 {discarded} 条"
          f" · 已保存 {saved} 条 · 待处理 {len(active) - saved} 条", flush=True)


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


@contextmanager
def single_keys():
    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)

    def read_key(timeout=None):
        if not select.select([fd], [], [], timeout)[0]:
            return None
        value = os.read(fd, 1)
        if not value:
            raise EOFError("终端已关闭")
        return value.decode("ascii", errors="ignore").lower()

    try:
        tty.setcbreak(fd)
        yield read_key
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, settings)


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


def capture_alignment(leader, follower, *, invert_joints=(), sleep=time.sleep):
    import numpy as np

    follower_arm, leader_arm = [], []
    for index in range(4):
        if index:
            sleep(0.1)
        leader_arm.append(leader_state(leader))
        follower_arm.append(follower.feedback())
    if max(np.ptp(follower_arm, axis=0).max(), np.ptp(leader_arm, axis=0).max()) > ALIGNMENT_TOLERANCE:
        return None
    return alignment(leader, follower, leader_arm[-1], follower_arm[-1], invert_joints=invert_joints)


def capture_episode(session, role, scene, task, leader, follower, manifest, read_key, *, recording, reference, card=None):
    episode_id = datetime.now().strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8]
    journal = None
    trace = None
    if recording:
        path = session / "episodes" / role / episode_id
        journal = Journal(path, manifest, mode="demonstration", scene_id=scene)
    else:
        directory = session / "diagnostics"
        directory.mkdir(exist_ok=True)
        path = directory / f"follow-{episode_id}.jsonl"
        trace = path.open("x", encoding="utf-8", buffering=1)
    complete = False
    error = None
    timings = []
    markers = []

    def read_capture_key(timeout=None):
        key = read_key(timeout)
        if key in {"s", "q", "\x1b"}:
            journal.stop_key = key
        if key in {"m", "n"}:
            markers.append({"key": key, "frame": journal.index})
        return key

    def log(event):
        trace.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + "\n")

    def sample(row):
        log({"event": "tick", **row})
        if "follower_feedback_at" in row:
            start, write, verified, feedback_at = (row[key] for key in (
                "leader_read_started_at", "follower_write_started_at", "follower_verified_at", "follower_feedback_at",
            ))
            desired, target, feedback = (row[key] for key in ("follower_desired", "follower_target", "follower_feedback"))
            gap = max(abs(a - b) for a, b in zip(desired, row["follower_bounded"]))
            tracking = max(abs(a - b) for a, b in zip(target, feedback))
            timings.append((1000 * (write - start), 1000 * (verified - write),
                            1000 * (feedback_at - start), gap, tracking))

    try:
        if card is not None:
            write_json(journal.directory / "collection.json", card)
        if trace is not None:
            print(f"逐轴日志：{path}", flush=True)
            log({"event": "start", "joints": JOINTS, "action_hz": manifest.data["action_hz"],
                 "follower_reference": reference.follower.tolist(), "leader_reference": reference.leader.tolist(),
                 "scale": reference.scale.tolist(), "gripper_control": "contact_hold"})
        print("正在录制，s 停止本条" if recording else "正在试跟随，s 停止", flush=True)
        follow(leader, follower, manifest, journal, task, read_key=read_capture_key if card else read_key,
               reference=reference, on_sample=sample if not recording else None)
        complete = journal is None or journal.index >= 2
        if not complete:
            error = "本条至少需要两帧"
    except BaseException as exc:
        error = str(exc) or type(exc).__name__
        raise
    finally:
        if journal is not None:
            journal.close(complete=complete, error=error)
        if card is not None:
            metadata = {**card, "markers": markers}
            task_ends = [mark["frame"] for mark in markers if mark["key"] == "m"]
            starts = [0, *(mark["frame"] for mark in markers if mark["key"] == "n")]
            if card.get("task_only") and getattr(journal, "stop_key", None) == "s":
                task_ends = [journal.index]
                starts = [0]
            if len(task_ends) == 1:
                annotation = {"task_end_frame_exclusive": task_ends[0], "stage_starts": starts,
                              "instructions": card["instructions"], "recoveries": []}
                try:
                    metadata["annotation"] = collection.validate_annotation(card, annotation, journal.index)
                except ValueError:
                    pass
            write_json(journal.directory / "collection.json.pending", metadata)
            (journal.directory / "collection.json.pending").replace(journal.directory / "collection.json")
        if trace is not None:
            with trace:
                log({"event": "end", "complete": complete, "error": error})
    if timings:
        import numpy as np

        write, verify, total, gap, tracking = np.asarray(timings).T
        print(f"试跟随 {len(timings)} 拍 · P95 A 读起到 B 写前 {np.percentile(write, 95):.1f} ms"
              f" · 写入及回读 {np.percentile(verify, 95):.1f} ms"
              f" · 含 B 反馈 {np.percentile(total, 95):.1f} ms")
        print(f"最大行程裁剪量 {gap.max():.1f}，最大指令与反馈差 {tracking.max():.1f}（归一化单位）")
    return journal


def preview(session, images):
    """Show frames from the recorder itself, without opening a second camera."""
    import cv2
    import numpy as np

    tiles = []
    for label, image in images.items():
        height, width = image.shape[:2]
        resized = cv2.resize(image, (480, max(1, round(480 * height / width))))
        tile = cv2.cvtColor(resized, cv2.COLOR_RGB2BGR)
        cv2.putText(tile, label, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        tiles.append(tile)
    image = np.vstack(tiles)
    path = session / "preview.jpg"
    if not cv2.imwrite(str(path), image):
        raise OSError("无法保存预览")
    try:
        subprocess.run(["open", str(path)], check=True)
    except (OSError, subprocess.CalledProcessError):
        print(f"预览已保存，请打开 {path}")


def preview_recording(session, journal, manifest):
    import numpy as np

    if not journal.index:
        print("本条还没有可预览的画面。")
        return
    images = {}
    for index in sorted({0, journal.index // 2, journal.index - 1}):
        with np.load(journal.directory / f"frame-{index:06d}.npz", allow_pickle=False) as frame:
            for spec in manifest.data["cameras"].values():
                source = spec["source"]
                images[f"{source} / {index + 1}"] = frame[source]
    preview(session, images)


def teach_return(journal, annotation, hz):
    import numpy as np

    def state(index):
        with np.load(journal.directory / f"frame-{index:06d}.npz", allow_pickle=False) as frame:
            return frame["state"]

    end = annotation["task_end_frame_exclusive"]
    return ReturnPath.teach([state(i) for i in range(end, journal.index)], state(0), hz)


def return_after_keep(journal, route, follower, read_key):
    print("B 按示教归位，任意键停止。A 保持零扭矩。", flush=True)
    with (journal.directory / "automatic-return.jsonl").open("x", buffering=1) as stream:
        def log(index, measured, sent):
            stream.write(json.dumps(dict(waypoint=index, time=time.perf_counter(),
                                         measured=measured.tolist(), sent=sent), allow_nan=False) + "\n")

        final = route.run(follower, read_key, log)
        stream.write(json.dumps({"settled": final.tolist()}) + "\n")
    print("B 已停稳，请重新摆放物体和对齐 A。", flush=True)


def operate(session, leader, follower, manifest, task, role, scene, read_key, *, group=None,
            auto_reset=False, anchor=None, compensate=False):
    route = None
    direct = auto_reset and anchor is not None

    def reset_b(trace):
        leader_state(leader)
        print("B 正在回位，任意键中断。", flush=True)
        try:
            ResetSkill(follower, anchor, compensate).reset(
                empty=True, path_clear=True, read_key=read_key, trace=trace)
        except pair_ready.ResetSupplyError as exc:
            pair_ready.validate_start(follower, powered=True)
            print(f"{exc}。B 保持，未登记。检查供电后按 h 重试，a 复核，q 退出。", flush=True)
        except (pair_ready.ReadyPrecisionError, pair_ready.ResetIncomplete,
                pair_ready.ResetCancelled, pair_ready.ResetDeadline) as exc:
            pair_ready.validate_start(follower, powered=True)
            print(f"{exc}。B 保持，未登记。检查路径后按 h 重试，a 复核，q 退出。", flush=True)
        else:
            print("B 已回位。手动对齐 A，按 a 登记本轮起点。", flush=True)

    leader.connect()
    leader_state(leader)
    follower.connect()
    follower.feedback()
    print("A 已确认零扭矩，B 已连接。托住 B 并确认工作区清空。v 看 B 的相机，e 启用 B，q 退出。", flush=True)
    while (key := read_key()) != "e":
        if key in {"q", "\x1b"}:
            return
        if key == "v":
            preview(session, follower.observe(task).images)
    leader_state(leader)
    if anchor is not None:
        for owner in (leader, follower):
            pair_ready.validate_start(owner)
    follower.robot.enable_motion()
    reference = None
    invert_joints = manifest.data.get("leader_inverted_joints", ())
    try:
        while True:
            card = None
            if reference is None:
                print("B 保持。手动将 A 摆到与 B 对应的姿态及夹爪开度，保持不动并按 a 登记，q 退出。", flush=True)
            else:
                if group:
                    card = print_collection_progress(session, group, role, direct=direct)
                    if card is None:
                        return
                print("已登记对齐：t 试跟随，r 录制，a 重新对齐，q 退出。", flush=True)
            if anchor is not None:
                print("固定基准：a 重新登记本轮映射（A ±8、B ±1），h 确认空爪且整条关节插值路径净空，B 六轴回固定起点，任意键中断。", flush=True)
            key = read_key()
            if key in {"q", "\x1b"}:
                return
            if anchor is not None and key == "h":
                reference = None
                path = session / "diagnostics"
                if not path.exists():
                    path.mkdir(parents=True, exist_ok=True)
                reset_b(path / f"dock-{uuid.uuid4().hex}.jsonl")
                continue
            if anchor is not None and key == "a":
                reference = pair_ready.check_pair(anchor, leader, follower)
                if reference is None:
                    print("未通过固定起点检查，请根据偏差调整。")
                continue
            if key == "a":
                reference = capture_alignment(leader, follower, invert_joints=invert_joints)
                if reference is None:
                    print("姿态仍在变化。托稳 A 后再按 a。", flush=True)
                continue
            if key not in {"r", "t"} or reference is None:
                continue
            if anchor is not None:
                if pair_ready.check_pair(anchor, leader, follower, registered=reference) is None:
                    print("请停稳后按 a 重新登记。")
                    reference = None
                    continue
            elif abs(reference.target(leader_state(leader)) - follower.feedback()).max() > ALIGNMENT_TOLERANCE:
                print("A 的映射目标与 B 当前姿态不一致。请将 A 移回 B 对应的姿态，或重新按 a 登记。", flush=True)
                continue
            if card:
                scene, task = card["scene_id"], card["task"]
            if route is not None and key == "r":
                samples = []
                for _ in range(5):
                    samples.append(follower.feedback())
                    if read_key(1 / route.hz) is not None:
                        return
                if not settled_at(samples, route.ready) or (anchor is None and not near(
                        reference.target(leader_state(leader)), follower.feedback(), ALIGNMENT_TOLERANCE)):
                    print("B 未在预备位停稳。请重新归位后录制。")
                    continue
            if direct and card:
                card = dict(card, task_only=True)
            journal = capture_episode(session, role, scene, task, leader, follower, manifest, read_key,
                                      recording=key == "r", reference=reference, card=card if key == "r" else None)
            if journal is None:
                continue
            if journal.index < 2:
                print("本条帧数不足。", flush=True)
            print_progress(session, role)
            annotation = None
            if card:
                annotation = collection.read_collection(journal.directory).get("annotation")
                if annotation and direct:
                    print("已记录完整任务，回位不录入。")
                elif annotation:
                    print(f"标注 · 阶段首帧 {annotation['stage_starts']} · 归位首帧 "
                          f"{annotation['task_end_frame_exclusive']}", flush=True)
                else:
                    print(f"标注缺失或不完整，保留后可离线运行 annotate {journal.directory.name}。", flush=True)
            stopped = getattr(journal, "stop_key", None) == "s"
            reset_on_keep = direct and stopped and journal.index >= 2
            keep_hint = ("k 确认空爪且全程净空，保留并自动回位，p 仅保留" if reset_on_keep
                         else "k 仅保留")
            print(f"本条 {journal.index} 帧，B 保持最后目标。v 看本条，{keep_hint}，d 废弃，q 退出。", flush=True)
            can_reset = auto_reset and not direct and card and annotation and stopped
            if can_reset:
                if route is None:
                    print("u 保留并示教 m 后的空爪归位路径，本次不自动运动。", flush=True)
                else:
                    print("g 确认空爪、路径无人无阻挡，保留并自动归位。k 仅保留。", flush=True)
            while True:
                key = read_key()
                if key in {"q", "\x1b"}:
                    return
                if key == "v":
                    preview_recording(session, journal, manifest)
                if key == "d":
                    move_episode(session, journal.directory.name)
                    print_progress(session, role)
                    break
                teach = can_reset and route is None and key == "u"
                run = can_reset and route is not None and key == "g"
                if key == "k" or (reset_on_keep and key == "p") or teach or run:
                    try:
                        if teach:
                            candidate = teach_return(journal, annotation, manifest.data["action_hz"])
                            if anchor is not None and not near(candidate.ready, anchor.follower, 1):
                                raise ValueError("示教终点偏离固定起点")
                        if run and not near(follower.feedback(), route.waypoints[0], 1):
                            raise ValueError("偏离示教起点，请按 k 仅保留并手动归位")
                        keep_episode(journal.directory, manifest)
                    except (OSError, ValueError) as exc:
                        print(f"无法保留：{exc}；可按 d 废弃。")
                    else:
                        if reset_on_keep and key == "k":
                            reference = None
                            reset_b(journal.directory / "automatic-return.jsonl")
                        if teach:
                            route = candidate
                            write_json(journal.directory / "taught-ready.json", {
                                "manifest": manifest.fingerprint, "ready": route.ready.tolist(),
                                "exit": route.waypoints[0].tolist(), "status": "unverified",
                            })
                            print("本次会话预备位（标定百分比）", route.ready.tolist())
                        if run:
                            reference = None
                            return_after_keep(journal, route, follower, read_key)
                        print_progress(session, role)
                        break
    except BaseException as exc:
        print(f"跟随已中止：{exc or type(exc).__name__}", file=sys.stderr, flush=True)
        raise
    finally:
        print("已停止发送 B 的新目标。托稳 B，按 x 释放扭矩并退出。", flush=True)
        while read_key() != "x":
            pass


def configured_pair(config, settings):
    return (
        arm_config(config, settings.get("follower", "arm_02")),
        arm_config(config, settings.get("leader", "arm_01")),
    )


def serial_present(arm):
    return bool(arm["port"] and Path(arm["port"]).is_char_device())


def require_serial_pair(follower_arm, leader_arm):
    for role, arm in (("B", follower_arm), ("A", leader_arm)):
        if not serial_present(arm):
            raise ValueError(f"未找到 {role} 臂串口，请接线并更新本机设备登记")
    ports = [Path(arm["port"]).resolve() for arm in (follower_arm, leader_arm)]
    # macOS exposes the same serial adapter as both a callout and a tty device.
    device_names = {path.name.removeprefix("cu.").removeprefix("tty.") for path in ports}
    if len(device_names) != 2 or ports[0].samefile(ports[1]):
        raise ValueError("A 和 B 必须使用不同的串口")


def probe_leader(seconds):
    config = load_config()
    settings = config.get("teleop", {})
    arm = arm_config(config, settings.get("leader", "arm_01"))
    owner = HardwareOwner(None, arm)
    joints = ("shoulder_lift", "elbow_flex", "gripper")
    try:
        owner.connect()
        bus = owner.robot.bus
        if any(bus.read("Torque_Enable", name, normalize=False, num_retry=0) for name in JOINTS):
            raise RuntimeError("A 有舵机仍处于带扭矩状态，请先在上一会话退出释放")
        print("A 零扭矩。依次轻摆 2 号、3 号和夹爪。每列显示原始计数 / 遥操输入。", flush=True)
        for name in joints:
            c = owner.robot.calibration[name]
            print(f"{c.id} {name} 软件范围 {c.range_min}–{c.range_max}", flush=True)
        print(" 秒  |    2 肩抬    |    3 肘      |    6 夹爪    | ID 1 电压", flush=True)
        start = time.monotonic()
        while (elapsed := time.monotonic() - start) < seconds:
            raw = {}
            for name in joints:
                c = owner.robot.calibration[name]
                raw[c.id] = bus.read("Present_Position", name, normalize=False, num_retry=0)
            normalized = bus._normalize(raw)
            voltage = bus.read("Present_Voltage", "shoulder_pan", normalize=False, num_retry=0)
            cells = " | ".join(f"{count:4d}/{normalized[sid]:6.1f}" for sid, count in raw.items())
            print(f"{elapsed:4.1f} | {cells} | {voltage / 10:.1f} V", flush=True)
            time.sleep(0.2)
    finally:
        owner.close()


def preflight(args):
    config = load_config()
    settings = config.get("teleop", {})
    follower_arm, leader_arm = configured_pair(config, settings)
    for role, arm in (("B 执行臂", follower_arm), ("A 输入臂", leader_arm)):
        serial = "存在" if serial_present(arm) else "未找到"
        print(f"{role}：六轴标定格式有效，登记的串口节点{serial}")
    if not args.devices:
        print("仅检查文件与设备节点。两臂接好后，可加 --devices 验证只读采样。")
        return
    require_serial_pair(follower_arm, leader_arm)
    follower_arm["cameras"] = follower_cameras(settings, require_dual=getattr(args, "dual_camera", False))
    manifest = capture_manifest(Path("manifest.json"), follower_arm, leader_arm, follower_arm["cameras"], getattr(args, "hz", None) or settings.get("action_hz", 15))
    budgets = Budgets(**settings.get("budgets", {}))
    leader, follower = HardwareOwner(None, leader_arm), HardwareOwner(manifest, follower_arm)
    with ExitStack() as devices:
        devices.callback(leader.close)
        leader.connect()
        leader_state(leader)
        devices.callback(follower.close)
        follower.connect()
        passive_state(follower, "B")
        elapsed = check_read_timing(leader, follower, manifest, budgets)
        passive_state(follower, "B")
    period_ms = 1000 / manifest.data["action_hz"]
    print(f"A/B 只读采样：{len(elapsed)} 次，最长 {1000 * max(elapsed):.1f} ms，采样周期 {period_ms:.1f} ms。")
    if max(elapsed) >= period_ms / 1000:
        raise RuntimeError("只读采样曾超过一个周期，请检查相机和串口，或调低采样频率再测")
    print("两臂保持零扭矩。此检查只覆盖读取，跟随方向和带动力时序需用 t 现场试跟随。")


def check_read_timing(leader, follower, manifest, budgets, *, clock=time.perf_counter, sleep=time.sleep):
    times, camera_times = [], {}
    period = 1 / manifest.data["action_hz"]
    for index in range(10):
        started = clock()
        leader_state(leader)
        observation, stale = fresh_observation(
            follower, "AB 只读采样检查", manifest, camera_times,
            until=started + period, wait=sleep, clock=clock,
        )
        if observation is None:
            raise RuntimeError(f"B 侧 {stale} 相机在一个采样周期内未交付新帧")
        now = clock()
        observation.validate(manifest, now=now, max_age_s=budgets.max_observation_age_s,
                             max_skew_s=budgets.max_acquisition_skew_s)
        camera_times = observation.camera_times
        times.append(now - started)
        if index < 9:
            sleep(max(0.0, period - times[-1]))
    return times


def configured_inversions(settings):
    names = settings.get("invert_joints", [])
    if not isinstance(names, list) or any(name not in JOINTS for name in names):
        raise ValueError("teleop.invert_joints 必须是有效关节名的列表")
    return [joint for joint in JOINTS if joint in names]


def record(args, session):
    if not sys.stdin.isatty():
        raise ValueError("请在终端直接启动录制")
    config = load_config()
    settings = config.get("teleop", {})
    if args.group and (args.task is not None or args.scene_id is not None):
        raise ValueError("--group 会分配任务与场景，请移除 --task 和 --scene-id")
    if args.group and session.exists() and print_collection_progress(session, args.group, args.split, direct=bool(getattr(args, "auto_reset", False) and getattr(args, "pair_ready", None))) is None:
        return
    task = (args.task or settings.get("task", "Put the red cube in the blue box")).strip()
    scene = (args.scene_id or settings.get("scene_id", "table-01")).strip()
    if not task or len(task) > 4096 or not scene:
        raise ValueError("任务文字和场景名称不能为空")
    follower_arm, leader_arm = configured_pair(config, settings)
    anchor = None
    if getattr(args, "pair_ready", None):
        anchor = pair_ready.reference(pair_ready.inspect(args.pair_ready, settings, (leader_arm, follower_arm)))
        if (args.hz or settings.get("action_hz", 15)) != 15:
            raise ValueError("固定起点模式只支持 15 Hz")
    require_serial_pair(follower_arm, leader_arm)
    follower_arm["cameras"] = follower_cameras(settings, require_dual=getattr(args, "dual_camera", False))
    invert_joints = configured_inversions(settings)
    manifest = capture_manifest(
        session / "manifest.json", follower_arm, leader_arm, follower_arm["cameras"], args.hz or settings.get("action_hz", 15),
        invert_joints=invert_joints,
    )
    if args.group:
        collection.validate_capture_schema(manifest)
    manifest = setup_manifest(session, manifest)
    print(f"A → B | B 侧相机：{', '.join(follower_arm['cameras'])} | {task} | {scene}")
    print(f"A（手动输入）：{leader_arm['port']}；B（执行）：{follower_arm['port']}")
    if invert_joints:
        print(f"本机跟随方向修正：{', '.join(invert_joints)}")
    leader = HardwareOwner(None, leader_arm)
    follower = HardwareOwner(manifest, follower_arm)
    with session_lock(session), single_keys() as read_key:
        print_progress(session, args.split)
        try:
            operate(session, leader, follower, manifest, task, args.split, scene, read_key,
                    group=args.group, auto_reset=getattr(args, "auto_reset", False), anchor=anchor,
                    compensate=getattr(args, "compensate_home", False))
        finally:
            try:
                follower.close()
            finally:
                leader.close()


def list_episodes(session):
    for bucket in ("episodes", "discarded"):
        for split, path in episodes(session, bucket):
            try:
                header = read_json(path / "episode.json")
                status = header.get("outcome", "unlabeled") if header["complete"] else "incomplete"
                detail = f"  {header['error']}" if header.get("error") else ""
                if (path / "collection.json").is_file():
                    metadata = collection.read_collection(path)
                    detail += f"  {metadata['slot']}  标注{'齐全' if 'annotation' in metadata else '待处理'}"
                print(f"{path.name}  {bucket}/{split}  {header.get('scene_id')}  {status}  {header.get('frames', 0)} samples{detail}")
            except (OSError, KeyError, ValueError) as exc:
                print(f"{path.name}  {bucket}/{split}  unreadable: {exc}")
    for role in SPLITS:
        print_progress(session, role)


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
    from eai_robot.policy.data.datasets import export_dataset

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


def annotate(args, session, manifest):
    path = active_episode(session, args.episode)
    metadata = collection.read_collection(path)
    if args.preview_frame is not None:
        import numpy as np

        images = {}
        for index in args.preview_frame:
            if not 0 <= index < read_json(path / "episode.json")["frames"]:
                raise ValueError(f"帧 {index} 超出范围")
            with np.load(path / f"frame-{index:06d}.npz", allow_pickle=False) as frame:
                for spec in manifest.data["cameras"].values():
                    source = spec["source"]
                    images[f"{source} / {index}"] = frame[source]
        preview(session, images)
    edits = (args.task_end, args.stage_starts, args.instruction, args.recovery, args.pen_angle_deg)
    if any(value is not None for value in edits):
        annotation = dict(metadata.get("annotation", {}))
        if args.task_end is not None:
            annotation["task_end_frame_exclusive"] = args.task_end
        if args.stage_starts is not None:
            annotation["stage_starts"] = args.stage_starts
        annotation.setdefault("stage_starts", [0, *(m["frame"] for m in metadata["markers"] if m["key"] == "n")])
        ends = [m["frame"] for m in metadata["markers"] if m["key"] == "m"]
        if len(ends) == 1:
            annotation.setdefault("task_end_frame_exclusive", ends[0])
        if "task_end_frame_exclusive" not in annotation:
            raise ValueError("请用 --task-end 给出任务结束帧")
        if args.instruction is not None:
            annotation["instructions"] = args.instruction
        annotation.setdefault("instructions", metadata["instructions"])
        if args.recovery is not None:
            annotation["recoveries"] = []
            for value in args.recovery:
                start, end, reason = value.split(":", 2)
                annotation["recoveries"].append({"frames": [int(start), int(end)], "reason": reason})
        if args.pen_angle_deg is not None:
            if "pen_id" not in metadata["scene"] or not -180 <= args.pen_angle_deg <= 180:
                raise ValueError("笔的朝向角须用于笔组，且在 -180 到 180 度之间")
            metadata["scene"]["pen_start_angle_deg"] = args.pen_angle_deg
        metadata["annotation"] = collection.validate_annotation(
            metadata, annotation, read_json(path / "episode.json")["frames"],
        )
        pending = path / "collection.json.pending"
        write_json(pending, metadata)
        pending.replace(path / "collection.json")
    print(json.dumps(metadata, ensure_ascii=False, indent=2))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    capture = commands.add_parser("record", help="连接 A 和 B，开始遥操录制")
    capture.add_argument("--auto-reset", action="store_true", help="配合 --pair-ready 时 s 后按 k 保留并回位，否则用 u/g 示教回程（A/B 组）")
    capture.add_argument("--compensate-home", action="store_true", help="h 回位启用实测肩肘负载补偿（仅匹配工位）")
    capture.add_argument("--pair-ready", type=Path, help="锁定只读采样的双臂起点，启用 a 本轮登记和 h 六轴回位")
    capture.add_argument("--task")
    capture.add_argument("--scene-id")
    capture.add_argument("--split", choices=SPLITS, default="train")
    capture.add_argument("--group", choices=collection.GROUPS, help="按冻结的采集卡录制并显示摆放提示")
    plan = commands.add_parser("plan", help="离线查看采集配额、进度和下一张采集卡")
    plan.add_argument("--group", choices=collection.GROUPS)
    plan.add_argument("--split", choices=SPLITS, default="train")
    preflight_parser = commands.add_parser("preflight", help="检查 A/B 配置和可选的只读采样")
    for command in (capture, preflight_parser):
        command.add_argument("--hz", type=int, help="覆盖本次 AB 控制频率，默认取本机配置")
        command.add_argument("--dual-camera", action="store_true", help="要求同时配置顶视 top 和腕部 wrist")
    preflight_parser.add_argument("--devices", action="store_true", help="读取两臂和 B 工位相机，保持扭矩关闭")
    probe = commands.add_parser("probe-leader", help="零扭矩只读采样 A 的肩抬、肘和夹爪")
    probe.add_argument("--seconds", type=int, default=15)
    commands.add_parser("list", help="List active and discarded episodes")
    commands.add_parser("check", help="Report episode errors and check the train/evaluation split")
    for name in ("keep", "discard", "restore"):
        commands.add_parser(name).add_argument("episode")
    label = commands.add_parser("annotate", help="离线查看或修正采集卡、阶段和归位边界")
    label.add_argument("episode")
    label.add_argument("--task-end", type=int, help="首个归位帧，按 0 起算")
    label.add_argument("--stage-starts", type=int, nargs="+", help="各抓放阶段的首帧，含 0")
    label.add_argument("--instruction", action="append", help="按阶段顺序重复提供每段子任务指令")
    label.add_argument("--recovery", action="append", metavar="START:END:REASON")
    label.add_argument("--pen-angle-deg", type=float)
    label.add_argument("--preview-frame", type=int, action="append")
    export = commands.add_parser("build", help="Export a new local LeRobot dataset")
    export.add_argument("--name", default="dataset")
    export.add_argument("--repo-id", default="local/ab_teleop")
    export.add_argument("--profile", choices=("task", "fineart"), default="task",
                        help="task 截掉归位，fineart 保留归位并导出语言子任务")
    export.add_argument("--holdout-per-stratum", type=int, default=0,
                        help="从只有 train 的 A 组按颜色和摆位各留出指定数量，仅改变导出划分")
    for cmd in commands.choices.values():
        cmd.add_argument("--session", type=Path)
    if argv is None:
        argv = sys.argv[1:]
    args = parser.parse_args(argv or ["record"])
    if getattr(args, "auto_reset", False) and args.group not in {"A", "B"}:
        parser.error("--auto-reset 仅支持 A/B 组单块入盒")
    if getattr(args, "hz", None) is not None and args.hz <= 0:
        parser.error("--hz 必须是正整数")
    if getattr(args, "holdout_per_stratum", 0) < 0:
        parser.error("--holdout-per-stratum 不能为负数")
    default_session = COLLECTION_SESSION if args.command in {"plan", "annotate"} or getattr(args, "group", None) else DEFAULT_SESSION
    session = (args.session or default_session).resolve()
    try:
        if args.command == "plan":
            with ExitStack() as locks:
                if session.exists():
                    locks.enter_context(session_lock(session))
                for group in [args.group] if args.group else collection.GROUPS:
                    print_collection_progress(session, group, args.split)
            return 0
        if args.command == "probe-leader":
            if args.seconds <= 0:
                parser.error("--seconds 必须是正整数")
            probe_leader(args.seconds)
            return 0
        if args.command == "preflight":
            preflight(args)
            return 0
        if args.command == "record":
            record(args, session)
            return 0
        with session_lock(session):
            manifest = Manifest.load(session / "manifest.json")
            if args.command == "list":
                list_episodes(session)
            elif args.command == "check":
                return int(bool(check(session, manifest)[1]))
            elif args.command in {"discard", "restore"}:
                move_episode(session, args.episode, restore=args.command == "restore")
            elif args.command == "keep":
                keep_episode(active_episode(session, args.episode), manifest)
            elif args.command == "annotate":
                annotate(args, session, manifest)
            elif args.command == "build":
                build(args, session, manifest)
        return 0
    except (EOFError, KeyboardInterrupt):
        print("\nRecording session stopped.", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"FAIL {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1
