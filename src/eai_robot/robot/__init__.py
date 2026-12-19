"""Clients of independently operated robot services."""
from dataclasses import dataclass
from typing import Protocol

from ..core.snapshot import Snapshot
from .projection import Point, project, unproject


@dataclass(frozen=True)
class JointState:
    name: str
    present_raw: int
    ratio: float
    voltage: float
    torque: bool
    status: int
    temperature: float
    goal_raw: int | None = None
    load: float | None = None


@dataclass(frozen=True)
class RobotState:
    arm: str
    run: str
    connected: bool
    motion: str
    joints: tuple[JointState, ...]
    feedback_age_ms: float | None
    error: str | None


@dataclass(frozen=True)
class CameraObservation(Snapshot):
    role: str = ""
    run: str = ""
    sequence: int = 0


class Reader(Protocol):
    def state(self) -> RobotState: ...
    def look(self, role: str, *, max_age_ms: int, timeout: float) -> CameraObservation: ...


class _BrokerReader:
    def __init__(self):
        from ..runtime.camera_broker import Observer
        self.camera = Observer()

    def state(self):
        from ..runtime.arm_broker import BrokerError, request
        reply = request("state", {})
        if not reply["ok"]:
            raise BrokerError(reply["error"])
        data = reply["state"]
        # Cached commands (targets) are not Goal_Position register reads.
        joints = tuple(JointState(j["name"], j["raw"], j["ratio"], j["voltage"],
                                  bool(j["torque"]), j["status"], j["temperature"],
                                  j.get("goal_raw"), j.get("load")) for j in data["joints"])
        return RobotState(reply["arm"], reply["run"], data["connected"], data["motion"],
                          joints, data["feedback_age_ms"], data["error"])

    def look(self, role, *, max_age_ms, timeout):
        jpeg, meta = self.camera.read(role, max_age_ms=max_age_ms, timeout=timeout)
        return CameraObservation(jpeg, meta["monotonic"], meta["width"], meta["height"],
                                 meta["rotation"], role, meta["run"], meta["seq"])


class Robot:
    """Read-only until acquire(). Each service is contacted on its first request."""
    def __init__(self, reader: Reader, *, workstation=None):
        self._station = workstation
        self._reader = reader
        self._closed = False
        self._lease = None

    @classmethod
    def connect(cls, model="so101", *, reader: Reader | None = None, workstation=None):
        if model != "so101":
            raise ValueError(f"Unsupported robot: {model}")
        return cls(_BrokerReader() if reader is None else reader, workstation=workstation)

    def __enter__(self):
        self._check_open()
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        """Release the lease without disabling torque."""
        try:
            if self._lease is not None:
                self.release()
        finally:
            self._closed = True

    def _rpc(self, action, **args):
        self._check_open()
        if not isinstance(self._reader, _BrokerReader):
            raise RuntimeError("reader does not support motion")
        from ..runtime.arm_broker import request, BrokerError
        from ..runtime.ownership import Preempted
        lease = self._lease
        if action != "acquire" and not lease:
            raise RuntimeError("acquire a motion lease first")
        result = request(action, args, lease=lease)
        if not result["ok"]:
            if result["error"].startswith("Preempted"):
                if self._lease is lease:
                    self._lease = None
                raise Preempted(result["error"])
            raise BrokerError(result["error"])
        return result

    def acquire(self, holder: str) -> int:
        self._lease = self._rpc("acquire", holder=holder)["lease"]
        return self._lease["lease_id"]

    def heartbeat(self):
        self._rpc("heartbeat")

    def release(self):
        self._rpc("release")
        self._lease = None

    def enable(self):
        self._rpc("enable")

    def pause(self):
        self._rpc("pause")

    def goto(self, x, y, z, *, pitch=None, roll=None, grasp_yaw=None,
             tcp="fixed_finger_tip", path="line", speed=10):
        return self._rpc("goto", xyz=[x, y, z], pitch=pitch, roll=roll, grasp_yaw=grasp_yaw,
                         tcp=tcp, path=path, speed=speed)["state"]

    def gripper(self, action=None, *, opening_mm=None, ratio=None):
        if sum(v is not None for v in (action, opening_mm, ratio)) != 1:
            raise ValueError("choose open, close, opening_mm or ratio")
        if action is not None:
            if action not in ("open", "close"):
                raise ValueError("invalid gripper action")
            ratio = 1 if action == "open" else 0
        args = dict(ratio=ratio) if opening_mm is None else dict(opening_mm=opening_mm)
        return self._rpc("gripper", **args)["state"]

    def home(self):
        """Return to Ready. The caller arranges an empty gripper."""
        return self._rpc("home")["state"]

    def _check_open(self):
        if self._closed:
            raise RuntimeError("Robot client is closed")

    def state(self) -> RobotState:
        self._check_open()
        return self._reader.state()

    def look(self, role="top", *, max_age_ms=200, timeout=1.0) -> CameraObservation:
        self._check_open()
        return self._reader.look(role, max_age_ms=max_age_ms, timeout=timeout)

    def _workstation(self):
        self._check_open()
        if self._station is None:
            from ..calibration.workstation import load_workstation
            self._station = load_workstation()
        return self._station

    def to_world(self, pixel, *, observation=None, camera=None, surface="mat",
                 plane_height_mm=None, depth_mm=None, frame="base_B") -> Point:
        """Raw pixel by default. Pass observation for displayed pixels."""
        return unproject(self._workstation(), pixel, observation=observation, camera=camera,
                         surface=surface, plane_height_mm=plane_height_mm,
                         depth_mm=depth_mm, frame=frame)

    def to_pixel(self, point, *, observation=None, camera=None, frame=None):
        """Project a Point or XYZ in millimetres onto the requested view."""
        return project(self._workstation(), point, observation=observation, camera=camera,
                       frame=frame)
