"""用 B 臂遥操 A 臂，录制和导出本地 LeRobot 数据集。"""

import argparse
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

from eai_robot.calibration.servo.results import load as load_calibration
from eai_robot.config import ROOT, load_config
from eai_robot.policy.contracts import JOINTS, UNITS, Manifest, installed_framework_sha, sha256
from eai_robot.policy.data.recording import Journal, validate_episode
from eai_robot.policy.execution.leader_follower import (
    alignment, follow, fresh_observation, leader_state, passive_state,
)
from eai_robot.policy.execution.runner import HardwareOwner
from eai_robot.policy.execution.safety import Budgets
from eai_robot.vision.capture.orientation import normalize_rotation

SPLITS = ("train", "evaluation")
DEFAULT_SESSION = ROOT / "outputs/demos/ab-pnp-direct"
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


def capture_manifest(path, a, b, cameras, action_hz, *, invert_joints=()):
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
        "calibration_sha256": sha256(Path(a["calibration"])),
        "leader_calibration_sha256": sha256(Path(b["calibration"])),
        "motion_verified": False,
        "compatibility_evidence": "Human-operated B leader and A follower",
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
            raise ValueError(f"A 侧相机 {name} 的分辨率和帧率必须为正整数")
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
                raise ValueError("找不到相机。请接上 A 工位相机并检查相机权限。")
            wanted = spec.get("device")
            matches = [device for device in devices if wanted and device["name"] == wanted]
            if len(matches) == 1:
                index = matches[0]["index"]
                print(f"A 侧 {name}：{matches[0]['name']}（{index}），"
                      f"写盘 {numbers['width']}×{numbers['height']}，顺时针 {rotation}°")
            else:
                print(f"请选择 A 工位的 {name} 相机")
                for device in devices:
                    print(f"  {device['index']}: {device['name']}")
                index = int(input("相机序号："))
                if index not in {device["index"] for device in devices}:
                    raise ValueError("该相机序号不在设备列表内")
        if type(index) is not int or index < 0:
            raise ValueError(f"A 侧相机 {name} 的序号必须是非负整数")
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

    a, b = [], []
    for index in range(4):
        if index:
            sleep(0.1)
        b.append(leader_state(leader))
        a.append(follower.feedback())
    if max(np.ptp(a, axis=0).max(), np.ptp(b, axis=0).max()) > ALIGNMENT_TOLERANCE:
        return None
    return alignment(leader, follower, b[-1], a[-1], invert_joints=invert_joints)


def capture_episode(session, role, scene, task, leader, follower, manifest, read_key, *, recording, reference):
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

    def log(event):
        trace.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + "\n")

    def sample(row):
        log({"event": "tick", **row})
        if "a_feedback_at" in row:
            start, write, verified, feedback_at = (row[key] for key in (
                "b_read_started_at", "a_write_started_at", "a_verified_at", "a_feedback_at",
            ))
            desired, target, feedback = (row[key] for key in ("a_desired", "a_target", "a_feedback"))
            gap = max(abs(a - b) for a, b in zip(desired, row["a_bounded"]))
            tracking = max(abs(a - b) for a, b in zip(target, feedback))
            timings.append((1000 * (write - start), 1000 * (verified - write),
                            1000 * (feedback_at - start), gap, tracking))

    try:
        if trace is not None:
            print(f"逐轴日志：{path}", flush=True)
            log({"event": "start", "joints": JOINTS, "action_hz": manifest.data["action_hz"],
                 "a_reference": reference.a.tolist(), "b_reference": reference.b.tolist(),
                 "scale": reference.scale.tolist(), "gripper_control": "contact_hold"})
        print("正在录制，s 停止本条" if recording else "正在试跟随，s 停止", flush=True)
        follow(leader, follower, manifest, journal, task, read_key=read_key,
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
        if trace is not None:
            with trace:
                log({"event": "end", "complete": complete, "error": error})
    if timings:
        import numpy as np

        write, verify, total, gap, tracking = np.asarray(timings).T
        print(f"试跟随 {len(timings)} 拍 · P95 B 读起到 A 写前 {np.percentile(write, 95):.1f} ms"
              f" · 写入及回读 {np.percentile(verify, 95):.1f} ms"
              f" · 含 A 反馈 {np.percentile(total, 95):.1f} ms")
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


def operate(session, leader, follower, manifest, task, role, scene, read_key):
    leader.connect()
    leader_state(leader)
    follower.connect()
    follower.feedback()
    print("B 已确认零扭矩，A 已连接。托住 A 并确认工作区清空。v 看 A 的相机，e 启用 A，q 退出。", flush=True)
    while (key := read_key()) != "e":
        if key in {"q", "\x1b"}:
            return
        if key == "v":
            preview(session, follower.observe(task).images)
    leader_state(leader)
    follower.robot.enable_motion()
    reference = None
    invert_joints = manifest.data.get("leader_inverted_joints", ())
    try:
        while True:
            if reference is None:
                print("A 保持。手动将 B 摆到与 A 对应的姿态及夹爪开度，保持不动并按 a 登记，q 退出。", flush=True)
            else:
                print("已登记对齐：t 试跟随，r 录制，a 重新对齐，q 退出。", flush=True)
            key = read_key()
            if key in {"q", "\x1b"}:
                return
            if key == "a":
                reference = capture_alignment(leader, follower, invert_joints=invert_joints)
                if reference is None:
                    print("姿态仍在变化。托稳 B 后再按 a。", flush=True)
                continue
            if key not in {"r", "t"} or reference is None:
                continue
            goal = reference.target(leader_state(leader))
            if abs(goal - follower.feedback()).max() > ALIGNMENT_TOLERANCE:
                print("B 的映射目标与 A 当前姿态不一致。请将 B 移回 A 对应的姿态，或重新按 a 登记。", flush=True)
                continue
            journal = capture_episode(session, role, scene, task, leader, follower, manifest,
                                      read_key, recording=key == "r", reference=reference)
            if journal is None:
                continue
            if journal.index < 2:
                print("本条帧数不足。", flush=True)
            print_progress(session, role)
            print(f"本条 {journal.index} 帧，A 保持最后目标。v 看本条，k 保留，d 废弃，q 退出。", flush=True)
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
                if key == "k":
                    try:
                        keep_episode(journal.directory, manifest)
                    except (OSError, ValueError) as exc:
                        print(f"无法保留：{exc}；可按 d 废弃。")
                    else:
                        print_progress(session, role)
                        break
    except BaseException as exc:
        print(f"跟随已中止：{exc or type(exc).__name__}", file=sys.stderr, flush=True)
        raise
    finally:
        print("已停止发送 A 的新目标。托稳 A，按 x 释放扭矩并退出。", flush=True)
        while read_key() != "x":
            pass


def configured_pair(config, settings):
    return (
        arm_config(config, settings.get("follower", "arm_01")),
        arm_config(config, settings.get("leader", "arm_02")),
    )


def serial_present(arm):
    return bool(arm["port"] and Path(arm["port"]).is_char_device())


def require_serial_pair(a, b):
    for role, arm in (("A", a), ("B", b)):
        if not serial_present(arm):
            raise ValueError(f"未找到 {role} 臂串口，请接线并更新本机设备登记")
    ports = [Path(arm["port"]).resolve() for arm in (a, b)]
    # macOS exposes the same serial adapter as both a callout and a tty device.
    device_names = {path.name.removeprefix("cu.").removeprefix("tty.") for path in ports}
    if len(device_names) != 2 or ports[0].samefile(ports[1]):
        raise ValueError("A 和 B 必须使用不同的串口")


def probe_b(seconds):
    config = load_config()
    settings = config.get("teleop", {})
    arm = arm_config(config, settings.get("leader", "arm_02"))
    owner = HardwareOwner(None, arm)
    joints = ("shoulder_lift", "elbow_flex", "gripper")
    try:
        owner.connect()
        bus = owner.robot.bus
        if any(bus.read("Torque_Enable", name, normalize=False, num_retry=0) for name in JOINTS):
            raise RuntimeError("B 有舵机仍处于带扭矩状态，请先在上一会话退出释放")
        print("B 零扭矩。依次轻摆 2 号、3 号和夹爪。每列显示原始计数 / 遥操输入。", flush=True)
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
    a, b = configured_pair(config, settings)
    for role, arm in (("A 执行臂", a), ("B 输入臂", b)):
        serial = "存在" if serial_present(arm) else "未找到"
        print(f"{role}：六轴标定格式有效，登记的串口节点{serial}")
    if not args.devices:
        print("仅检查文件与设备节点。两臂接好后，可加 --devices 验证只读采样。")
        return
    require_serial_pair(a, b)
    a["cameras"] = follower_cameras(settings, require_dual=getattr(args, "dual_camera", False))
    manifest = capture_manifest(Path("manifest.json"), a, b, a["cameras"], getattr(args, "hz", None) or settings.get("action_hz", 15))
    budgets = Budgets(**settings.get("budgets", {}))
    leader, follower = HardwareOwner(None, b), HardwareOwner(manifest, a)
    with ExitStack() as devices:
        devices.callback(leader.close)
        leader.connect()
        leader_state(leader)
        devices.callback(follower.close)
        follower.connect()
        passive_state(follower, "A")
        elapsed = check_read_timing(leader, follower, manifest, budgets)
        passive_state(follower, "A")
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
            raise RuntimeError(f"A 侧 {stale} 相机在一个采样周期内未交付新帧")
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
    task = (args.task or settings.get("task", "Put the red cube in the blue box")).strip()
    scene = (args.scene_id or settings.get("scene_id", "table-01")).strip()
    if not task or len(task) > 4096 or not scene:
        raise ValueError("任务文字和场景名称不能为空")
    a, b = configured_pair(config, settings)
    require_serial_pair(a, b)
    a["cameras"] = follower_cameras(settings, require_dual=getattr(args, "dual_camera", False))
    invert_joints = configured_inversions(settings)
    manifest = capture_manifest(
        session / "manifest.json", a, b, a["cameras"], args.hz or settings.get("action_hz", 15),
        invert_joints=invert_joints,
    )
    manifest = setup_manifest(session, manifest)
    print(f"B → A | A 侧相机：{', '.join(a['cameras'])} | {task} | {scene}")
    print(f"B（手动输入）：{b['port']}；A（执行）：{a['port']}")
    if invert_joints:
        print(f"本机跟随方向修正：{', '.join(invert_joints)}")
    leader = HardwareOwner(None, b)
    follower = HardwareOwner(manifest, a)
    with session_lock(session), single_keys() as read_key:
        print_progress(session, args.split)
        try:
            operate(session, leader, follower, manifest, task, args.split, scene, read_key)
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
                print(f"{path.name}  {bucket}/{split}  {header.get('scene_id')}  {status}  {header.get('frames', 0)} samples{detail}")
            except (OSError, KeyError, ValueError) as exc:
                print(f"{path.name}  {bucket}/{split}  unreadable: {exc}")
    for role in SPLITS:
        print_progress(session, role)


def check(session, manifest, *, require_split=False):
    selected, problems = [], []
    for split, path in episodes(session, "episodes"):
        try:
            report = validate_episode(path, manifest, demonstrations=True, require_success=False)
            if report["header"]["outcome"] != "success":
                raise ValueError("通过数据校验，等待确认保留")
            scene = report["header"].get("scene_id")
            if not isinstance(scene, str) or not scene.strip():
                raise ValueError("Missing scene ID")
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
    for problem in problems:
        print(f"FAIL {problem}", file=sys.stderr)
    return selected, problems


def build(args, session, manifest):
    from eai_robot.policy.data.datasets import export_dataset

    if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_-]*", args.name) or args.name in {"episodes", "discarded"}:
        raise ValueError("Provide a new dataset directory name using letters, numbers, hyphens or underscores")
    target = session / args.name
    if target.exists() or target.is_symlink():
        raise FileExistsError(f"{target} already exists; choose another --name")
    selected, problems = check(session, manifest, require_split=True)
    if problems:
        raise ValueError("Resolve the listed episode or split issues before exporting")
    split = {role: [i for i, (part, _, _) in enumerate(selected) if part == role] for role in SPLITS}
    with TemporaryDirectory(dir=session, prefix=".dataset-") as staging:
        root = Path(staging) / "dataset"
        split_file = Path(staging) / "split.json"
        write_json(split_file, split)
        result = export_dataset([path for _, path, _ in selected], manifest, root=root, repo_id=args.repo_id, split_file=split_file)
        root.rename(target)
    print(json.dumps({**result, "root": str(target), "split": split}, indent=2))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    capture = commands.add_parser("record", help="连接 B 和 A，开始遥操录制")
    capture.add_argument("--task")
    capture.add_argument("--scene-id")
    capture.add_argument("--split", choices=SPLITS, default="train")
    preflight_parser = commands.add_parser("preflight", help="检查 A/B 配置和可选的只读采样")
    for command in (capture, preflight_parser):
        command.add_argument("--hz", type=int, help="覆盖本次 AB 控制频率，默认取本机配置")
        command.add_argument("--dual-camera", action="store_true", help="要求同时配置顶视 top 和腕部 wrist")
    preflight_parser.add_argument("--devices", action="store_true", help="读取两臂和 A 工位相机，保持扭矩关闭")
    probe = commands.add_parser("probe-b", help="零扭矩只读采样 B 的肩抬、肘和夹爪")
    probe.add_argument("--seconds", type=int, default=15)
    commands.add_parser("list", help="List active and discarded episodes")
    commands.add_parser("check", help="Report episode errors and check the train/evaluation split")
    for name in ("keep", "discard", "restore"):
        commands.add_parser(name).add_argument("episode")
    export = commands.add_parser("build", help="Export a new local LeRobot dataset")
    export.add_argument("--name", default="dataset")
    export.add_argument("--repo-id", default="local/ab_teleop")
    for cmd in commands.choices.values():
        cmd.add_argument("--session", type=Path, default=DEFAULT_SESSION)
    if argv is None:
        argv = sys.argv[1:]
    args = parser.parse_args(argv or ["record"])
    if getattr(args, "hz", None) is not None and args.hz <= 0:
        parser.error("--hz 必须是正整数")
    session = args.session.resolve()
    try:
        if args.command == "probe-b":
            if args.seconds <= 0:
                parser.error("--seconds 必须是正整数")
            probe_b(args.seconds)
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
                matches = [path for _, path in episodes(session, "episodes") if path.name == args.episode]
                if len(matches) != 1:
                    raise ValueError(f"Expected one active episode named {args.episode}")
                keep_episode(matches[0], manifest)
            elif args.command == "build":
                build(args, session, manifest)
        return 0
    except (EOFError, KeyboardInterrupt):
        print("\nRecording session stopped.", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"FAIL {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1
