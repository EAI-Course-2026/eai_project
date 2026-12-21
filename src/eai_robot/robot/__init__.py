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
        self._camera = None

    @property
    def camera(self):
        if self._camera is None:
            from ..runtime.camera_broker import Observer
            self._camera = Observer()
        return self._camera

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


REAL_BACKENDS = frozenset({"real", "scs215"})
SIM_BACKENDS = frozenset({"sim", "libero"})
SUPPORTED_BACKENDS = REAL_BACKENDS | SIM_BACKENDS


class CameraHandle:
    """Read-only view of a calibrated camera bound to a Robot client."""

    def __init__(self, robot: "Robot", spec):
        self._robot = robot
        self._spec = spec

    @property
    def name(self) -> str:
        return self._spec.name

    @property
    def frame(self) -> str:
        return self._spec.frame

    @property
    def width(self) -> int:
        return self._spec.width

    @property
    def height(self) -> int:
        return self._spec.height

    @property
    def matrix(self):
        return self._spec.matrix

    @property
    def distortion(self):
        return self._spec.distortion

    @property
    def mount_kind(self) -> str:
        return self._spec.mount_kind

    @property
    def status(self) -> str:
        return self._spec.status

    @property
    def allow_world_measurement(self) -> bool:
        return self._spec.allow_world_measurement

    def look(self, *, max_age_ms=200, timeout=1.0) -> CameraObservation:
        return self._robot.look(self.name, max_age_ms=max_age_ms, timeout=timeout)

    def to_world(self, pixel, *, observation=None, surface="mat",
                 height_mm=None, plane_height_mm=None, depth_mm=None, frame="base_B",
                 allow_outside_valid_region=True) -> Point:
        return self._robot.to_world(
            pixel, observation=observation, camera=self.name, surface=surface,
            height_mm=height_mm, plane_height_mm=plane_height_mm, depth_mm=depth_mm,
            frame=frame, allow_outside_valid_region=allow_outside_valid_region,
        )

    def to_pixel(self, point, *, observation=None, frame=None):
        return self._robot.to_pixel(point, observation=observation, camera=self.name, frame=frame)


class _ConnectDescriptor:
    """Allow both Robot.connect('so101') and robot.connect() after from_config()."""

    def __get__(self, instance, owner):
        if instance is None:
            def class_connect(model="so101", *, reader: Reader | None = None, workstation=None):
                if model != "so101":
                    raise ValueError(f"Unsupported robot: {model}")
                return owner(reader, workstation=workstation, backend="real")
            return class_connect

        def instance_connect():
            instance._check_open()
            instance._connected = True
            return instance
        return instance_connect


class Robot:
    """Read-only until acquire(). Each service is contacted on its first request."""

    connect = _ConnectDescriptor()

    def __init__(
        self,
        reader: Reader | None = None,
        *,
        workstation=None,
        backend: str = "real",
        perception=None,
    ):
        if backend not in SUPPORTED_BACKENDS:
            raise ValueError(
                f"Unsupported backend: {backend} (supported: {', '.join(sorted(SUPPORTED_BACKENDS))})"
            )
        self._station = workstation
        self._backend = backend
        self._reader = reader
        self._perception = perception
        self._closed = False
        self._connected = reader is not None
        self._lease = None

    @classmethod
    def from_config(
        cls,
        profile_path=None,
        *,
        root=None,
        reader: Reader | None = None,
        backend: str | None = None,
        perception=None,
    ) -> "Robot":
        """Create a Robot client from a workstation profile without opening hardware."""
        from ..calibration.workstation import load_workstation
        station = load_workstation(profile_path, root=root)
        selected_backend = backend or (station.robot.backend if station.robot is not None else "real")
        if selected_backend not in SUPPORTED_BACKENDS:
            raise ValueError(
                f"Unsupported backend: {selected_backend} "
                f"(supported: {', '.join(sorted(SUPPORTED_BACKENDS))})"
            )
        if station.robot is not None and station.robot.type != "so101":
            raise ValueError(f"Unsupported robot: {station.robot.type}")
        return cls(reader, workstation=station, backend=selected_backend, perception=perception)

    @property
    def backend(self) -> str:
        return self._backend

    @property
    def workstation(self):
        return self._workstation()

    def _active_reader(self) -> Reader:
        self._check_open()
        if self._reader is None:
            if self._backend in SIM_BACKENDS:
                raise RuntimeError(f"Backend '{self._backend}' requires an explicit simulator reader")
            self._reader = _BrokerReader()
        return self._reader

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
        reader = self._active_reader()
        if not isinstance(reader, _BrokerReader):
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
        return self._active_reader().state()

    def look(self, role="top", *, max_age_ms=200, timeout=1.0) -> CameraObservation:
        return self._active_reader().look(role, max_age_ms=max_age_ms, timeout=timeout)

    def camera(self, role="top") -> CameraHandle:
        """Return a calibrated camera handle for ``role``."""
        return CameraHandle(self, self._workstation().camera(role))

    def _workstation(self):
        self._check_open()
        if self._station is None:
            from ..calibration.workstation import load_workstation
            self._station = load_workstation()
        return self._station

    def to_world(self, pixel, *, observation=None, camera=None, surface="mat",
                 plane_height_mm=None, height_mm=None, depth_mm=None, frame="base_B",
                 allow_outside_valid_region=True) -> Point:
        """Raw pixel by default. Pass observation for displayed pixels."""
        if height_mm is not None and plane_height_mm is not None:
            raise ValueError("provide either height_mm or plane_height_mm, not both")
        resolved_height = height_mm if plane_height_mm is None else plane_height_mm
        return unproject(self._workstation(), pixel, observation=observation, camera=camera,
                         surface=surface, plane_height_mm=resolved_height,
                         depth_mm=depth_mm, frame=frame,
                         allow_outside_valid_region=allow_outside_valid_region)

    def to_pixel(self, point, *, observation=None, camera=None, frame=None):
        """Project a Point or XYZ in millimetres onto the requested view."""
        return project(self._workstation(), point, observation=observation, camera=camera,
                       frame=frame)

    @property
    def perception(self):
        """Lazily initialize the attached PerceptionService (honors RUA_PERCEPTION_ENDPOINT)."""
        self._check_open()
        if self._perception is None:
            from ..perception.client import (
                HttpPerceptionClient,
                resolve_perception_endpoint,
                resolve_perception_timeout_s,
            )
            from ..perception.service import PerceptionService
            url = resolve_perception_endpoint()
            if url:
                client = HttpPerceptionClient(url, name="sam3", timeout_s=resolve_perception_timeout_s())
                self._perception = PerceptionService(
                    backends={"sam3": client},
                    default_detector="sam3",
                    default_segmenter="sam3",
                )
            else:
                self._perception = PerceptionService()
        return self._perception

    @property
    def things(self):
        """Unexpired detections cached by this Robot's PerceptionService."""
        return self.perception.things

    def find(self, query: str, *, observation=None, camera: str = "top",
             backend: str | None = None, max_results: int = 5, threshold: float | None = None):
        """Detect objects matching ``query`` in ``observation`` or a fresh camera frame."""
        return self.perception.find(
            query,
            observation=observation,
            robot=self if observation is None else None,
            camera=camera,
            backend=backend,
            max_results=max_results,
            threshold=threshold,
        )

    def segment(self, prompt: str | None = None, *, observation=None, camera: str = "top",
                point_px=None, box_px=None, backend: str | None = None):
        """Segment one object by text, point, or box prompt."""
        return self.perception.segment(
            prompt,
            observation=observation,
            robot=self if observation is None else None,
            camera=camera,
            point_px=point_px,
            box_px=box_px,
            backend=backend,
        )

    def measure(self, target, *, observation=None, plane_height_mm: float | None = None,
                surface: str = "mat", frame: str = "base_B",
                allow_outside_valid_region: bool = True):
        """Project a detection or cached ``object_id`` onto a known height plane."""
        return self.perception.measure(
            target,
            robot=self,
            observation=observation,
            plane_height_mm=plane_height_mm,
            surface=surface,
            frame=frame,
            allow_outside_valid_region=allow_outside_valid_region,
        )
