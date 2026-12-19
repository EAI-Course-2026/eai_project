"""Typed proxy for the episode worker. All dispatch and validation live in the host."""
from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Any, ClassVar


class ToolError(RuntimeError):
    """A robot call was rejected or failed; catch it if you have a fallback."""

    def __init__(self, code: str):
        self.code = code
        super().__init__(code)


@dataclass(frozen=True)
class RobotState:
    """State snapshot: connection, tracking, torque and motion counters."""

    mode: str
    connected: bool
    tracking: str
    hardware_sent: bool
    feedback_available: bool = False
    error_code: str | None = None
    torque_enabled: bool | None = None
    requires_operator_release: bool | None = None
    motion_command_count: int | None = None
    motion_confirmed_count: int | None = None
    hold_reason: str | None = None


@dataclass(frozen=True)
class Detection:
    """A target seen by the wrist camera; `start_tracking` needs its unexpired `object_id`."""

    object_id: str
    label: str
    target_type: str
    bbox_px: tuple[float, ...]
    confidence: float
    detector: str | None = None
    center_px: tuple[float, ...] | None = None
    expires_in_s: float | None = None
    camera_observed: bool = False
    hardware_sent: bool = False


@dataclass(frozen=True)
class TaskInfo:
    """A tracking task created by `start_tracking` and its latest known state."""

    task_id: str
    task_type: str
    state: str
    mode: str = "unknown"
    object_id: str | None = None
    target_type: str | None = None
    hardware_sent: bool = False
    connected: bool | None = None
    torque_enabled: bool | None = None
    requires_operator_release: bool | None = None
    motion_command_count: int | None = None
    motion_confirmed_count: int | None = None
    hold_reason: str | None = None
    error_code: str | None = None


@dataclass(frozen=True)
class StopOutcome:
    """The result of `stop_tracking` or `stop_motion`."""

    mode: str
    stopped_task_id: str | None = None
    hardware_sent: bool = False
    torque_enabled: bool | None = None
    requires_operator_release: bool | None = None
    hold_reason: str | None = None
    error_code: str | None = None


_RESULT_TYPES = (RobotState, Detection, TaskInfo, StopOutcome)


def _sequence(value: Any) -> tuple[Any, ...] | None:
    return None if value is None else tuple(value)


def _build(cls: type, data: dict[str, Any], **overrides: Any):
    names = {item.name for item in fields(cls)}
    values = {name: overrides[name] for name in overrides if name in names}
    for name in names:
        if name not in values and name in data:
            values[name] = data[name]
    return cls(**values)


def _task_info(data: dict[str, Any]) -> TaskInfo:
    state = data.get("state", data.get("tracking", data.get("status")))
    return _build(TaskInfo, data, state=str(state) if state is not None else "unknown")


class Robot:
    """Drive the arm through this object; every method is one call on the authorised tracking adapter."""

    __slots__ = ("_request",)

    #: Frozen dataclasses returned by the methods (rendered in the API reference).
    RESULT_TYPES: ClassVar[tuple[type, ...]] = _RESULT_TYPES

    def __init__(self, request):
        self._request = request

    def _call(self, name, arguments):
        result = self._request(name, arguments)
        if not result["ok"]:
            raise ToolError(result["error_code"] or result["status"])
        return result["data"]

    def state(self) -> RobotState:
        """读取当前机器人状态：连接、追踪、扭矩与运动计数。"""
        return _build(RobotState, self._call("state", {}))

    def detect(self, description: str) -> Detection:
        """使用当前后端检测 ArUco marker；只读，不发送电机命令。

        description: 目标描述；当前只接受 ArUco marker（固定 ID 0）。
        """
        data = self._call("detect", {"description": description})
        return _build(Detection, data, bbox_px=_sequence(data.get("bbox_px")),
                      center_px=_sequence(data.get("center_px")))

    def start_tracking(self, object_id: str) -> TaskInfo:
        """用本会话中未过期的 object_id 启动中央区域跟随；真机模式会连接串口并启用扭矩。"""
        return _task_info(self._call("start_tracking", {"object_id": object_id}))

    def task(self, task_id: str) -> TaskInfo:
        """查询追踪任务的状态。"""
        return _task_info(self._call("task", {"task_id": task_id}))

    def stop_tracking(self) -> StopOutcome:
        """只停止追踪指令并保持扭矩；必须由现场操作者托住机械臂后本地确认释放。"""
        data = self._call("stop_tracking", {})
        return _build(StopOutcome, data, stopped_task_id=data.get("stopped_task_id"))

    def stop_motion(self) -> None:
        """终止本轮并请求停止运动，后续代码不会执行。"""
        self._call("stop", {})


@dataclass(frozen=True)
class Frame:
    frame_id: str
    camera: str
    captured_at: float
    width: int
    height: int
    rotation_deg: int


class VisualRobot(Robot):
    RESULT_TYPES = (*Robot.RESULT_TYPES, Frame)

    def look(self, camera: str) -> Frame:
        """请求指定相机的图像。图片在本批工具执行完后发给模型，每个视角仅保留最新一张。"""
        return Frame(**self._call("look", {"camera": camera}))
