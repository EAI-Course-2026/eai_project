"""One capture owner, atomic on-demand frames and generation-aware readers."""
from contextlib import contextmanager
import fcntl
import hashlib
import json
import os
from pathlib import Path
import time
import uuid

from eai_robot.config import ROOT

DIRECTORY = ROOT / "local_artifacts/tmp/camera-broker"
ROLES = ("top", "wrist")


class Unavailable(RuntimeError):
    pass


@contextmanager
def owner(directory=DIRECTORY):
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    with (directory / "owner.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise Unavailable("已有 Broker 或预览进程持有相机锁") from exc
        yield


def atomic(path, data):
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_bytes(data if isinstance(data, bytes) else json.dumps(data).encode())
    temp.replace(path)


def status(directory=DIRECTORY):
    try:
        state = json.loads((directory / "broker.json").read_bytes())
        if state["running"] is True and 0 <= time.monotonic() - state["heartbeat"] <= 3:
            return state
    except (OSError, ValueError, TypeError, KeyError):
        pass
    raise Unavailable("Broker 未运行或心跳已过期")


def publish(directory, role, run, spec, frame):
    jpeg, seq, stamp = frame
    meta = dict(spec, role=role, run=run, seq=seq, monotonic=stamp,
                captured_at=time.time() - (time.monotonic() - stamp),
                sha256=hashlib.sha256(jpeg).hexdigest())
    atomic(directory / f"{role}.jpg", jpeg)
    atomic(directory / f"{role}.json", meta)


class Observer:
    """Each consumer tracks its own last accepted sequence per camera."""
    def __init__(self, directory=DIRECTORY):
        self.directory = Path(directory)
        self.last = {}

    def read(self, role, *, max_age_ms=200, timeout=1.0, request=True):
        if role not in ROLES or not 0 < max_age_ms <= 1000 or not 0 <= timeout <= 5:
            raise ValueError("invalid observation parameters")
        root = self.directory
        state = status(root)
        start = time.monotonic()
        if request and not state.get("continuous"):
            (root / f"{role}.request").touch()
        while True:
            try:
                meta = json.loads((root / f"{role}.json").read_bytes())
                jpeg = (root / f"{role}.jpg").read_bytes()
                run, seq = meta["run"], meta["seq"]
                previous, last = self.last.get(role, (None, 0))
                if (run == state["run"] and meta["role"] == role
                        and type(seq) is int and seq > 0 and (run != previous or seq > last)
                        and (not request or meta["monotonic"] >= start)
                        and 0 <= time.monotonic() - meta["monotonic"] <= max_age_ms / 1000
                        and hashlib.sha256(jpeg).hexdigest() == meta["sha256"]
                        and status(root)["run"] == run):
                    self.last[role] = (run, seq)
                    return jpeg, meta
            except (OSError, ValueError, TypeError, KeyError):
                pass
            if time.monotonic() - start >= timeout:
                raise Unavailable(f"{role} 没有新鲜且匹配的帧")
            time.sleep(.01)

    def source(self, role):
        from eai_robot.core.snapshot import Snapshot

        def read():
            try:
                jpeg, meta = self.read(role)
            except (Unavailable, OSError):
                return None
            return Snapshot(jpeg, meta["monotonic"], meta["width"], meta["height"], meta["rotation"])
        return read


def view_rotation(config, role):
    spec = config.get("teleop", {}).get("cameras", {}).get(role, {})
    return config.get("camera_broker", {}).get(f"{role}_rotation", spec.get("rotation", 0))


def resolve(config, devices):
    from eai_robot.perception.capture.devices import is_internal
    views = {}
    for role in ROLES:
        spec = config["teleop"]["cameras"][role]
        matches = [d for d in devices if d["name"] == spec["device"] and not is_internal(d)]
        if len(matches) != 1:
            raise Unavailable(f"{role} 外接相机缺失或重名")
        rotation = view_rotation(config, role)
        views[role] = dict(device=spec["device"], index=matches[0]["index"],
                           rotation=rotation, width=spec["width"], height=spec["height"])
    if views["top"]["index"] == views["wrist"]["index"]:
        raise Unavailable("两路相机不能指向同一个设备")
    return views


def serve(stop, duration=0, continuous=False, directory=DIRECTORY):
    from eai_robot.runtime.camera import CameraService
    from eai_robot.config import load_config
    from eai_robot.perception.capture.devices import list_devices

    with owner(directory):
        views = resolve(load_config(), list_devices())
        run = uuid.uuid4().hex
        cameras, published, requests, pending = {}, {}, {}, {}
        state = dict(pid=os.getpid(), run=run, cameras=views, continuous=continuous, display_tap=True)
        display_stop = None
        path = directory / "broker.json"
        atomic(path, dict(state, running=False))
        try:
            for role, view in views.items():
                cam = cameras[role] = CameraService()
                cam.start(index=view["index"], width=view["width"], height=view["height"],
                          rotation=view["rotation"])
            from eai_robot.perception.capture.watch import watch_broker
            display_stop = watch_broker(cameras, views)
            start = time.monotonic()
            previous = 0
            ready = False
            while not stop.wait(.015):
                now = time.monotonic()
                if duration and now - start >= duration:
                    break
                stats = {}
                for role, cam in cameras.items():
                    info = cam.snapshot()
                    frame = cam.latest_frame()
                    if info["error"]:
                        raise Unavailable(f"{role} {info['error']}")
                    if frame is None or now - frame[2] > 2:
                        if now - start > 8:
                            raise Unavailable(f"{role} 启动失败或采集停滞")
                        continue
                    view = views[role]
                    view.update(width=info["frame_width"], height=info["frame_height"])
                    stats[role] = dict(seq=frame[1], fps=info["fps"], monotonic=frame[2])
                    marker = directory / f"{role}.request"
                    try:
                        key = marker.stat().st_mtime_ns
                    except FileNotFoundError:
                        key = None
                    if requests.get(role) != key:
                        requests[role] = key
                        pending[role] = now
                    due = continuous and now - published.get(role, 0) >= .1
                    if (role not in published or due or frame[2] >= pending.get(role, float("inf"))):
                        publish(directory, role, run, view, frame)
                        published[role] = now
                        if frame[2] >= pending.get(role, float("inf")):
                            pending.pop(role, None)
                if len(stats) == len(ROLES) and now - previous >= .5:
                    atomic(path, dict(state, running=True, heartbeat=now, stats=stats))
                    previous = now
                    if not ready:
                        print(json.dumps(dict(ready=True, **state)), flush=True)
                        ready = True
            if duration and not ready and not stop.is_set():
                raise Unavailable("测试结束前未收到两路相机画面")
        finally:
            if display_stop is not None:
                display_stop.set()
            atomic(path, dict(state, running=False))
            errors = []
            for cam in cameras.values():
                try:
                    cam.stop()
                except RuntimeError as exc:
                    errors.append(str(exc))
            for role in ROLES:
                for suffix in (".jpg", ".json", ".request"):
                    (directory / (role + suffix)).unlink(missing_ok=True)
            if errors:
                raise Unavailable(" / ".join(errors))
