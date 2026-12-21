"""Typed Agent proxies for the Python kernel worker, tiered by tool profile.

Tool profiles for controlled ablations:
- ``minimal`` (:class:`MinimalRobot`): observe + state + relative step/gripper + pause/stop.
- ``geo`` (:class:`GeoRobot`): ``minimal`` + calibrated ``to_world`` / ``to_pixel``.
- ``rua`` (:class:`Robot`): full RUA proxy adding ``find``, ``segment``, ``measure``,
  ``things``, ``goto``, ``home``, and ``task``.
"""
from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Any, ClassVar

TOOL_PROFILES = ("minimal", "geo", "rua")


class ToolError(RuntimeError):
    """A robot or perception call was rejected or failed; catch it if you have a fallback."""

    def __init__(self, code: str, message: str = ""):
        self.code = code
        self.message = message or code
        super().__init__(f"{code}: {message}" if message and message != code else code)


@dataclass(frozen=True)
class RobotState:
    """State snapshot from the unified Robot SDK (or dry-run backend)."""

    arm: str
    run: str
    connected: bool
    motion: str
    mode: str = "dry_run"
    enabled: bool = False
    torque: bool = False
    tcp_mm: tuple[float, float, float] | None = None
    feedback_age_ms: float | None = None
    error: str | None = None
    joints: tuple[dict[str, Any], ...] = ()
    ownership: dict[str, Any] | None = None
    last_endpoint: dict[str, Any] | None = None
    last_command_id: str | None = None
    active_command_id: str | None = None
    last_gripper: dict[str, Any] | None = None


@dataclass(frozen=True)
class Frame:
    """Metadata of an observed camera frame. Image bytes are attached after the tool batch."""

    frame_id: str
    camera: str
    captured_at: float
    width: int
    height: int
    rotation_deg: int
    run: str = ""
    sequence: int = 0


@dataclass(frozen=True)
class Detection:
    """A detected or segmented object in display-frame pixel coordinates."""

    object_id: str
    label: str
    score: float
    box_px: tuple[float, float, float, float]
    center_px: tuple[float, float]
    area_px: float
    has_mask: bool = False
    camera: str | None = None
    frame_id: tuple[str, int] | None = None
    rotation_deg: int | None = None
    captured_at: float | None = None
    backend: str | None = None


@dataclass(frozen=True)
class Measurement:
    """Calibrated 3D position estimate on a known plane (never fabricated depth)."""

    object_id: str | None
    label: str
    position_mm: tuple[float, float, float]
    frame: str
    height_source: str
    workspace_id: str
    camera: str
    frame_id: tuple[str, int] | None = None
    captured_at: float | None = None
    extent_mm: tuple[float, float] | None = None
    calibration_status: str | None = None
    in_valid_region: bool | None = None
    warning: str | None = None


@dataclass(frozen=True)
class Point:
    """A calibrated 3D point returned by ``to_world``."""

    xyz_mm: tuple[float, float, float]
    frame: str
    source: str
    workspace_id: str
    camera: str
    frame_id: tuple[str, int] | None = None
    calibration_status: str | None = None
    in_valid_region: bool | None = None
    warning: str | None = None


@dataclass(frozen=True)
class TaskInfo:
    """Session-tracked task or command receipt."""

    task_id: str
    task_type: str
    state: str
    command_id: str | None = None
    detail: dict[str, Any] | None = None
    error_code: str | None = None


def _tuple_floats(value: Any) -> tuple[float, ...] | None:
    if value is None:
        return None
    return tuple(float(v) for v in value)


def _frame_id(value: Any) -> tuple[str, int] | None:
    if value is None:
        return None
    return (str(value[0]), int(value[1]))


def _build(cls: type, data: dict[str, Any], **overrides: Any):
    names = {item.name for item in fields(cls)}
    values = {name: overrides[name] for name in overrides if name in names}
    for name in names:
        if name not in values and name in data:
            values[name] = data[name]
    return cls(**values)


def _state_from_dict(data: dict[str, Any]) -> RobotState:
    return _build(
        RobotState,
        data,
        tcp_mm=_tuple_floats(data.get("tcp_mm")),
        joints=tuple(data.get("joints") or ()),
    )


def _detection_from_dict(data: dict[str, Any]) -> Detection:
    return _build(
        Detection,
        data,
        box_px=_tuple_floats(data["box_px"]),
        center_px=_tuple_floats(data["center_px"]),
        frame_id=_frame_id(data.get("frame_id")),
    )


def _measurement_from_dict(data: dict[str, Any]) -> Measurement:
    return _build(
        Measurement,
        data,
        position_mm=_tuple_floats(data["position_mm"]),
        extent_mm=_tuple_floats(data.get("extent_mm")),
        frame_id=_frame_id(data.get("frame_id")),
    )


class MinimalRobot:
    """Minimal baseline proxy: observe, read state, relative step, gripper, pause/stop."""

    __slots__ = ("_request",)

    RESULT_TYPES: ClassVar[tuple[type, ...]] = (RobotState, Frame)
    ALLOWED_METHODS: ClassVar[frozenset[str]] = frozenset({
        "capabilities", "state", "look", "step", "gripper", "pause", "stop",
    })

    def __init__(self, request):
        self._request = request

    def _call(self, name: str, arguments: dict[str, Any]) -> Any:
        result = self._request(name, arguments)
        if not result["ok"]:
            code = result.get("error_code") or result.get("status") or "error"
            msg = ""
            if isinstance(result.get("data"), dict):
                msg = str(result["data"].get("error", ""))
            raise ToolError(code, msg)
        return result["data"]

    def capabilities(self) -> dict[str, Any]:
        """查询当前模式、可用相机、标定范围与运动权限。"""
        return dict(self._call("capabilities", {}))

    def state(self) -> RobotState:
        """读取机械臂连接、关节、扭矩、TCP 与租约状态。"""
        return _state_from_dict(self._call("state", {}))

    def look(self, camera: str = "top") -> Frame:
        """观察指定视角（top 或 wrist）。图片在本批工具结束后发给模型，每视角保留最新一张。"""
        return _build(Frame, self._call("look", {"camera": camera}))

    def step(self, axis: str, mm: int) -> RobotState:
        """在基座坐标系下沿 x/y/z 微调 TCP（±1/5/10 mm）。"""
        return _state_from_dict(self._call("step", {"axis": axis, "mm": int(mm)}))

    def gripper(
        self,
        action: str | None = None,
        *,
        opening_mm: float | None = None,
        ratio: float | None = None,
    ) -> RobotState:
        """控制夹爪：open/close、ratio (0..1) 或标定毫米 opening_mm。"""
        return _state_from_dict(self._call("gripper", {
            "action": action,
            "opening_mm": opening_mm,
            "ratio": ratio,
        }))

    def pause(self) -> RobotState:
        """中断当前运动并保持扭矩。"""
        return _state_from_dict(self._call("pause", {}))

    def stop(self) -> None:
        """终止本轮任务并请求保持停止，后续代码不再执行。"""
        self._call("stop", {})


class GeoRobot(MinimalRobot):
    """Minimal proxy + calibrated pixel/world coordinate projection."""

    __slots__ = ()

    RESULT_TYPES: ClassVar[tuple[type, ...]] = (*MinimalRobot.RESULT_TYPES, Point)
    ALLOWED_METHODS: ClassVar[frozenset[str]] = MinimalRobot.ALLOWED_METHODS | frozenset({
        "to_world", "to_pixel",
    })

    def to_world(
        self,
        pixel: tuple[float, float],
        *,
        camera: str = "top",
        surface: str = "mat",
        plane_height_mm: float | None = None,
        frame: str = "base_B",
    ) -> Point:
        """将显示帧像素坐标投影到标定坐标系（毫米）。"""
        data = self._call("to_world", {
            "pixel": [float(pixel[0]), float(pixel[1])],
            "camera": camera,
            "surface": surface,
            "plane_height_mm": plane_height_mm,
            "frame": frame,
        })
        return _build(
            Point,
            data,
            xyz_mm=_tuple_floats(data["xyz_mm"]),
            frame_id=_frame_id(data.get("frame_id")),
        )

    def to_pixel(
        self,
        point: Point | tuple[float, float, float],
        *,
        camera: str = "top",
        frame: str = "base_B",
    ) -> tuple[float, float]:
        """将毫米三维坐标反投影到指定相机显示帧像素坐标。"""
        xyz = list(point.xyz_mm) if isinstance(point, Point) else [float(v) for v in point]
        resolved_frame = point.frame if isinstance(point, Point) else frame
        data = self._call("to_pixel", {
            "xyz_mm": xyz,
            "camera": camera,
            "frame": resolved_frame,
        })
        return (float(data["pixel"][0]), float(data["pixel"][1]))


class Robot(GeoRobot):
    """Full RUA proxy over the unified Robot SDK and PerceptionService."""

    __slots__ = ()

    RESULT_TYPES: ClassVar[tuple[type, ...]] = (
        *GeoRobot.RESULT_TYPES, Detection, Measurement, TaskInfo,
    )
    ALLOWED_METHODS: ClassVar[frozenset[str]] = GeoRobot.ALLOWED_METHODS | frozenset({
        "find", "segment", "measure", "things", "goto", "home", "task",
    })

    def find(
        self,
        query: str,
        *,
        camera: str = "top",
        backend: str | None = None,
        max_results: int = 5,
    ) -> list[Detection]:
        """在指定视角中查找目标，返回 Detection 列表并登记到 ``robo.things``。"""
        data = self._call("find", {
            "query": query,
            "camera": camera,
            "backend": backend,
            "max_results": max_results,
        })
        return [_detection_from_dict(item) for item in data["detections"]]

    def segment(
        self,
        prompt: str | None = None,
        *,
        camera: str = "top",
        point_px: tuple[float, float] | None = None,
        box_px: tuple[float, float, float, float] | None = None,
        backend: str | None = None,
    ) -> Detection | None:
        """按文本、点或框提示分割单个目标，返回带掩膜的 Detection 或 None。"""
        data = self._call("segment", {
            "prompt": prompt,
            "camera": camera,
            "point_px": None if point_px is None else list(point_px),
            "box_px": None if box_px is None else list(box_px),
            "backend": backend,
        })
        item = data.get("detection")
        return None if item is None else _detection_from_dict(item)

    def measure(
        self,
        target: Detection | str,
        *,
        plane_height_mm: float | None = None,
        surface: str = "mat",
        frame: str = "base_B",
    ) -> Measurement:
        """将 Detection 或 object_id 投影到已知高度平面，返回标定空间坐标（不虚构深度）。"""
        object_id = target.object_id if isinstance(target, Detection) else str(target)
        data = self._call("measure", {
            "object_id": object_id,
            "plane_height_mm": plane_height_mm,
            "surface": surface,
            "frame": frame,
        })
        return _measurement_from_dict(data)

    @property
    def things(self) -> dict[str, Detection]:
        """本会话中尚未过期的目标检测表，按 object_id 索引。"""
        data = self._call("things", {})
        return {oid: _detection_from_dict(item) for oid, item in data["things"].items()}

    def goto(
        self,
        x: float,
        y: float,
        z: float,
        *,
        pitch: float | None = None,
        roll: float | None = None,
        grasp_yaw: float | None = None,
        tcp: str = "fixed_finger_tip",
        path: str = "line",
        speed: float = 10.0,
    ) -> RobotState:
        """将 B 臂 TCP 移动到 base_B 毫米坐标；dry_run 下仅记录演练，不驱动硬件。"""
        return _state_from_dict(self._call("goto", {
            "xyz": [float(x), float(y), float(z)],
            "pitch": pitch,
            "roll": roll,
            "grasp_yaw": grasp_yaw,
            "tcp": tcp,
            "path": path,
            "speed": float(speed),
        }))

    def home(self) -> RobotState:
        """回到固定 Ready 姿态（调用前需确认空爪与净空）。"""
        return _state_from_dict(self._call("home", {}))

    def task(self, task_id: str) -> TaskInfo:
        """查询本会话内任务或运动回执的状态。"""
        return _build(TaskInfo, self._call("task", {"task_id": task_id}))


def proxy_class_for_profile(profile: str) -> type[MinimalRobot]:
    if profile == "minimal":
        return MinimalRobot
    if profile == "geo":
        return GeoRobot
    if profile == "rua":
        return Robot
    raise ValueError(f"tool_profile must be one of {TOOL_PROFILES}, got {profile!r}")
