"""Application-owned episode: unified Robot SDK bridge, perception, camera feedback, and tasks."""
from __future__ import annotations

import base64
from dataclasses import asdict, is_dataclass
import math
import time
from typing import Any
import uuid

from eai_robot.core.snapshot import Snapshot
from eai_robot.harness.agents.contracts import ToolInterrupted, ToolResult, TurnResult
from eai_robot.harness.agents.loop import AgentSession
from eai_robot.harness.agents.tools import Tool, ToolRegistry
from eai_robot.harness.model_io.contracts import ProviderError
from eai_robot.perception.contracts import PerceptionError
from eai_robot.perception.service import PerceptionService
from eai_robot.robot import CameraObservation, Robot as SdkRobot

from .capabilities import RobotCapabilities
from .harness import finish_definition, python_definition
from .kernel import Kernel
from .prompts import build_layered_prompt
from .robot import Frame, TOOL_PROFILES, proxy_class_for_profile


class DryRunRobot:
    """Offline rehearsal backend exposing the unified Robot SDK surface without hardware."""

    def __init__(self, *, frame_sources: dict[str, Any] | None = None, workstation=None):
        self._sources = dict(frame_sources or {})
        self._station = workstation
        self._seq = {role: 0 for role in self._sources}
        self._run = f"dry-{uuid.uuid4().hex[:8]}"
        self._tcp_mm: tuple[float, float, float] = (200.0, 0.0, 120.0)
        self._gripper_ratio: float = 1.0
        self._motion = "idle"
        self._last_command_id: str | None = None

    @property
    def workstation(self):
        if self._station is None:
            from eai_robot.calibration.workstation import load_workstation
            self._station = load_workstation()
        return self._station

    def state(self) -> dict[str, Any]:
        return {
            "arm": "so101_dry_run",
            "run": self._run,
            "connected": False,
            "motion": self._motion,
            "mode": "dry_run",
            "enabled": False,
            "torque": False,
            "tcp_mm": list(self._tcp_mm),
            "feedback_age_ms": None,
            "error": None,
            "joints": [],
            "ownership": None,
            "last_endpoint": None,
            "last_command_id": self._last_command_id,
            "active_command_id": None,
        }

    def look(self, role: str = "top", *, max_age_ms: int = 200, timeout: float = 1.0) -> CameraObservation:
        if role not in self._sources:
            raise RuntimeError(f"camera {role!r} unavailable")
        snap = self._sources[role]()
        if snap is None:
            raise RuntimeError("no_frame")
        if isinstance(snap, CameraObservation):
            return snap
        self._seq[role] = self._seq.get(role, 0) + 1
        return CameraObservation(
            jpeg=snap.jpeg,
            captured_at=snap.captured_at,
            width=snap.width,
            height=snap.height,
            rotation_deg=snap.rotation_deg,
            role=role,
            run=self._run,
            sequence=self._seq[role],
        )

    def to_world(self, pixel, *, observation=None, camera=None, surface="mat",
                 plane_height_mm=None, depth_mm=None, frame="base_B",
                 allow_outside_valid_region=True):
        from eai_robot.robot.projection import unproject
        return unproject(
            self.workstation, pixel, observation=observation, camera=camera,
            surface=surface, plane_height_mm=plane_height_mm, depth_mm=depth_mm,
            frame=frame, allow_outside_valid_region=allow_outside_valid_region,
        )

    def to_pixel(self, point, *, observation=None, camera=None, frame=None):
        from eai_robot.robot.projection import project
        return project(
            self.workstation, point, observation=observation, camera=camera, frame=frame,
        )

    def goto(self, x, y, z, *, pitch=None, roll=None, grasp_yaw=None,
             tcp="fixed_finger_tip", path="line", speed=10):
        self._tcp_mm = (float(x), float(y), float(z))
        self._motion = "simulated"
        self._last_command_id = uuid.uuid4().hex[:12]
        return self.state()

    def step(self, axis: str, mm: int):
        idx = {"x": 0, "y": 1, "z": 2}.get(axis)
        if idx is None or int(mm) not in (-10, -5, -1, 1, 5, 10):
            raise ValueError("step expects axis in x/y/z and mm in ±1/5/10")
        coords = list(self._tcp_mm)
        coords[idx] += float(mm)
        self._tcp_mm = (coords[0], coords[1], coords[2])
        self._motion = "simulated"
        self._last_command_id = uuid.uuid4().hex[:12]
        return self.state()

    def gripper(self, action=None, *, opening_mm=None, ratio=None):
        if sum(v is not None for v in (action, opening_mm, ratio)) != 1:
            raise ValueError("choose open, close, opening_mm or ratio")
        if action == "open":
            self._gripper_ratio = 1.0
        elif action == "close":
            self._gripper_ratio = 0.0
        elif ratio is not None:
            self._gripper_ratio = float(ratio)
        self._motion = "simulated"
        self._last_command_id = uuid.uuid4().hex[:12]
        return self.state()

    def home(self):
        self._tcp_mm = (200.0, 0.0, 120.0)
        self._motion = "simulated"
        self._last_command_id = uuid.uuid4().hex[:12]
        return self.state()

    def pause(self):
        self._motion = "paused"
        return self.state()

    def stop(self):
        self._motion = "paused"
        return self.state()


def _serialize_state(raw: Any, *, mode: str) -> dict[str, Any]:
    """Normalize either a typed SDK RobotState or a broker dict into the proxy schema."""
    if is_dataclass(raw):
        data = asdict(raw)
    elif isinstance(raw, dict):
        data = dict(raw)
    else:
        raise TypeError("unexpected robot state object")
    joints = []
    for j in data.get("joints") or ():
        joints.append(asdict(j) if is_dataclass(j) else dict(j))
    tcp = data.get("tcp_mm")
    if tcp is None and isinstance(data.get("tcp"), dict):
        tcp = data["tcp"].get("xyz_mm")
    elif tcp is None and isinstance(data.get("tcp"), (list, tuple)) and len(data["tcp"]) == 3:
        tcp = list(data["tcp"])
    return {
        "arm": str(data.get("arm", "so101")),
        "run": str(data.get("run", "")),
        "connected": bool(data.get("connected", False)),
        "motion": str(data.get("motion", "unknown")),
        "mode": mode,
        "enabled": bool(data.get("enabled", False)),
        "torque": bool(data.get("torque", False)),
        "tcp_mm": list(tcp) if tcp is not None else None,
        "feedback_age_ms": data.get("feedback_age_ms"),
        "error": data.get("error"),
        "joints": joints,
        "ownership": data.get("ownership"),
        "last_endpoint": data.get("last_endpoint"),
        "last_gripper": data.get("last_gripper"),
        "last_command_id": data.get("last_command_id"),
        "active_command_id": data.get("active_command_id"),
    }


def _error_code(exc: Exception, default: str = "robot_error") -> str:
    code = getattr(exc, "code", None)
    if isinstance(code, str) and code:
        return code
    try:
        from eai_robot.runtime.arm_broker import classify_error
        classified = classify_error(exc)
        if classified and classified != "error":
            return classified
    except Exception:
        pass
    return default


class Episode:
    """Per-task execution scope binding one Kernel, one Robot client, and one PerceptionService."""

    def __init__(
        self,
        robot: Any,
        perception: PerceptionService,
        capabilities: RobotCapabilities,
        strict: bool | None,
        max_calls: int,
        *,
        tool_profile: str = "rua",
        recorder: Any = None,
    ):
        if tool_profile not in TOOL_PROFILES:
            raise ValueError(f"tool_profile must be one of {TOOL_PROFILES}")
        self.robot = robot
        self.perception = perception
        self.capabilities = capabilities
        self.tool_profile = tool_profile
        self._allowed_methods = proxy_class_for_profile(tool_profile).ALLOWED_METHODS
        self.recorder = recorder
        self.kernel = Kernel(profile=tool_profile)
        self.remaining = max_calls
        self.pending: dict[str, tuple[Frame, bytes]] = {}
        self.previous: dict[str, tuple[int, int]] = {}
        self.last_observations: dict[str, CameraObservation] = {}
        self.tasks: dict[str, dict[str, Any]] = {}
        self.report: TurnResult | None = None
        self.tools = ToolRegistry([
            Tool(python_definition(strict), self.python),
            Tool(finish_definition(strict), self.finish),
        ])

    def check_batch(self, calls):
        if len(calls) > 1 and any(call.name == "finish" for call in calls):
            raise ProviderError("finish_must_be_alone")

    def python(self, args, context):
        return self.kernel.run(args["code"], context, self.dispatch)

    def _record_task(self, task_type: str, state: str, *, command_id: str | None = None,
                     detail: dict[str, Any] | None = None, error_code: str | None = None) -> str:
        task_id = f"task_{uuid.uuid4().hex[:10]}"
        self.tasks[task_id] = {
            "task_id": task_id,
            "task_type": task_type,
            "state": state,
            "command_id": command_id,
            "detail": detail,
            "error_code": error_code,
        }
        return task_id

    def _ensure_motion_allowed(self) -> ToolResult | None:
        if self.capabilities.mode == "readonly":
            return ToolResult(False, "rejected", {"error": "motion not authorized in readonly mode"},
                              error_code="motion_not_authorized")
        if self.capabilities.mode == "broker_motion" and not self.capabilities.allow_motion:
            return ToolResult(False, "rejected", {"error": "motion not authorized"},
                              error_code="motion_not_authorized")
        return None

    def dispatch(self, name: str, args: dict[str, Any], context) -> ToolResult:
        context.check_active()
        started = time.perf_counter()
        if name == "stop":
            if self.capabilities.mode == "broker_motion":
                try:
                    self.robot.pause()
                except Exception:
                    pass
            if self.recorder is not None:
                self.recorder.on_robot_call("stop", {}, ok=True, status="cancelled",
                                            elapsed_ms=(time.perf_counter() - started) * 1000.0)
            raise ToolInterrupted("cancelled")
        if name not in self._allowed_methods:
            res = ToolResult(False, "rejected",
                             {"error": f"method {name!r} is disabled in tool_profile={self.tool_profile!r}"},
                             error_code="tool_profile_restricted")
            if self.recorder is not None:
                self.recorder.on_robot_call(name, args, ok=False, status=res.status,
                                            error_code=res.error_code,
                                            elapsed_ms=(time.perf_counter() - started) * 1000.0)
            return res
        if self.remaining <= 0:
            raise ProviderError("robot_call_budget")
        self.remaining -= 1

        result = self._dispatch_inner(name, args, context)
        if self.recorder is not None:
            self.recorder.on_robot_call(
                name, args,
                ok=result.ok,
                status=result.status,
                error_code=result.error_code,
                elapsed_ms=(time.perf_counter() - started) * 1000.0,
                is_motion=name in ("goto", "step", "gripper", "home", "pause"),
            )
        return result

    def _dispatch_inner(self, name: str, args: dict[str, Any], context) -> ToolResult:
        try:
            if name == "capabilities":
                return self._capabilities()
            if name == "state":
                return ToolResult(True, "observed", _serialize_state(self.robot.state(), mode=self.capabilities.mode))
            if name == "look":
                return self._look(str(args.get("camera", "top")), context)
            if name == "find":
                return self._find(args, context)
            if name == "segment":
                return self._segment(args, context)
            if name == "measure":
                return self._measure(args)
            if name == "to_world":
                return self._to_world(args)
            if name == "to_pixel":
                return self._to_pixel(args)
            if name == "things":
                things = {oid: det.describe() for oid, det in self.perception.things.items()}
                return ToolResult(True, "observed", {"things": things})
            if name == "task":
                tid = str(args.get("task_id", ""))
                info = self.tasks.get(tid)
                if info is None:
                    return ToolResult(False, "rejected", {"error": f"unknown task: {tid}"}, error_code="unknown_task")
                return ToolResult(True, info["state"], dict(info))
            if name in ("goto", "step", "gripper", "home", "pause"):
                return self._motion(name, args)
            return ToolResult(False, "rejected", {"error": f"unknown method: {name}"}, error_code="unknown_method")
        except ToolInterrupted:
            raise
        except PerceptionError as exc:
            return ToolResult(False, "rejected", {"error": str(exc)}, error_code=exc.code)
        except ValueError as exc:
            return ToolResult(False, "rejected", {"error": str(exc)}, error_code="invalid_args")
        except Exception as exc:
            return ToolResult(False, "failed", {"error": str(exc)}, error_code=_error_code(exc))

    def _capabilities(self) -> ToolResult:
        payload: dict[str, Any] = self.capabilities.describe()
        payload["perception"] = self.perception.describe()
        if hasattr(self.robot, "capabilities"):
            try:
                sdk_caps = self.robot.capabilities()
                payload["robot"] = asdict(sdk_caps) if is_dataclass(sdk_caps) else sdk_caps
            except Exception:
                pass
        return ToolResult(True, "observed", payload)

    def _look(self, camera: str, context) -> ToolResult:
        if camera not in self.capabilities.cameras:
            return ToolResult(False, "rejected", {"error": f"camera {camera!r} not enabled"},
                              error_code="camera_unavailable")
        obs = self.robot.look(camera)
        context.check_active()
        age = time.monotonic() - obs.captured_at
        if not math.isfinite(age) or not 0 <= age <= 2.0:
            return ToolResult(False, "rejected", {"error": "frame is stale"}, error_code="stale_frame")
        if (not obs.jpeg.startswith(b"\xff\xd8") or len(obs.jpeg) > 350_000
                or obs.rotation_deg not in (0, 90, 180, 270)):
            return ToolResult(False, "rejected", {"error": "invalid JPEG or rotation"}, error_code="invalid_frame")
        self.last_observations[camera] = obs
        frame = Frame(
            frame_id=f"{obs.run}:{obs.sequence}" if obs.run else uuid.uuid4().hex,
            camera=camera,
            captured_at=obs.captured_at,
            width=obs.width,
            height=obs.height,
            rotation_deg=obs.rotation_deg,
            run=obs.run,
            sequence=obs.sequence,
        )
        self.pending[camera] = (frame, obs.jpeg)
        if self.recorder is not None:
            self.recorder.save_frame(camera, obs.jpeg, frame_id=frame.frame_id)
        return ToolResult(True, "observed", asdict(frame))

    def _get_observation(self, camera: str, context) -> CameraObservation:
        if camera not in self.capabilities.cameras:
            raise PerceptionError(f"camera {camera!r} not enabled", code="camera_unavailable")
        obs = self.robot.look(camera)
        context.check_active()
        self.last_observations[camera] = obs
        return obs

    def _find(self, args: dict[str, Any], context) -> ToolResult:
        camera = str(args.get("camera", "top"))
        obs = self._get_observation(camera, context)
        found = self.perception.find(
            str(args["query"]),
            observation=obs,
            backend=args.get("backend"),
            max_results=int(args.get("max_results", 5)),
        )
        return ToolResult(True, "observed", {"detections": [d.describe() for d in found]})

    def _segment(self, args: dict[str, Any], context) -> ToolResult:
        camera = str(args.get("camera", "top"))
        obs = self._get_observation(camera, context)
        point_px = tuple(args["point_px"]) if args.get("point_px") is not None else None
        box_px = tuple(args["box_px"]) if args.get("box_px") is not None else None
        hit = self.perception.segment(
            args.get("prompt"),
            observation=obs,
            point_px=point_px,
            box_px=box_px,
            backend=args.get("backend"),
        )
        return ToolResult(True, "observed", {"detection": None if hit is None else hit.describe()})

    def _measure(self, args: dict[str, Any]) -> ToolResult:
        measurement = self.perception.measure(
            str(args["object_id"]),
            robot=self.robot,
            plane_height_mm=args.get("plane_height_mm"),
            surface=str(args.get("surface", "mat")),
            frame=str(args.get("frame", "base_B")),
            allow_outside_valid_region=True,
        )
        return ToolResult(True, "observed", measurement.describe())

    def _to_world(self, args: dict[str, Any]) -> ToolResult:
        camera = str(args.get("camera", "top"))
        obs = self.last_observations.get(camera)
        pixel = tuple(float(v) for v in args["pixel"])
        point = self.robot.to_world(
            pixel,
            observation=obs,
            camera=None if obs is not None else camera,
            surface=str(args.get("surface", "mat")),
            plane_height_mm=args.get("plane_height_mm"),
            frame=str(args.get("frame", "base_B")),
            allow_outside_valid_region=True,
        )
        data = {
            "xyz_mm": list(point.xyz_mm),
            "frame": point.frame,
            "source": point.source,
            "workspace_id": point.workspace_id,
            "camera": point.camera,
            "frame_id": None if point.frame_id is None else [point.frame_id[0], int(point.frame_id[1])],
            "calibration_status": getattr(point, "calibration_status", None),
            "in_valid_region": getattr(point, "in_valid_region", None),
            "warning": getattr(point, "warning", None),
        }
        return ToolResult(True, "observed", data)

    def _to_pixel(self, args: dict[str, Any]) -> ToolResult:
        camera = str(args.get("camera", "top"))
        obs = self.last_observations.get(camera)
        xyz = tuple(float(v) for v in args["xyz_mm"])
        uv = self.robot.to_pixel(
            xyz,
            observation=obs,
            camera=None if obs is not None else camera,
            frame=str(args.get("frame", "base_B")),
        )
        return ToolResult(True, "observed", {"pixel": [float(uv[0]), float(uv[1])]})

    def _motion(self, name: str, args: dict[str, Any]) -> ToolResult:
        blocked = self._ensure_motion_allowed()
        if blocked is not None:
            return blocked
        if name == "goto":
            x, y, z = args["xyz"]
            raw = self.robot.goto(
                x, y, z,
                pitch=args.get("pitch"),
                roll=args.get("roll"),
                grasp_yaw=args.get("grasp_yaw"),
                tcp=args.get("tcp", "fixed_finger_tip"),
                path=args.get("path", "line"),
                speed=args.get("speed", 10.0),
            )
        elif name == "step":
            if hasattr(self.robot, "step"):
                raw = self.robot.step(str(args["axis"]), int(args["mm"]))
            else:
                raw = self.robot._rpc("step", axis=str(args["axis"]), mm=int(args["mm"]))["state"]
        elif name == "gripper":
            raw = self.robot.gripper(
                args.get("action"),
                opening_mm=args.get("opening_mm"),
                ratio=args.get("ratio"),
            )
        elif name == "home":
            raw = self.robot.home()
        elif name == "pause":
            raw = self.robot.pause()
        else:
            return ToolResult(False, "rejected", error_code="unknown_method")
        state = _serialize_state(raw, mode=self.capabilities.mode)
        self._record_task(name, state["motion"], command_id=state.get("last_command_id"), detail=args)
        status = "simulated" if self.capabilities.mode == "dry_run" else "completed"
        return ToolResult(True, status, state)

    def finish(self, args, context):
        context.check_active()
        self.report = TurnResult("completed", f"{args['status']} · {args['summary']}")
        return ToolResult(True, "completed", args)

    def after_batch(self, messages):
        if self.pending:
            parts = []
            for camera, (frame, jpeg) in self.pending.items():
                if camera in self.previous:
                    index, slot = self.previous[camera]
                    old = messages[index]
                    content = list(old["content"])
                    content[slot] = {"type": "text", "text": "[旧图已移除]"}
                    messages[index] = {**old, "content": content}
                parts.append({
                    "type": "text",
                    "text": (f"{camera} frame_id={frame.frame_id} "
                             f"captured_at={frame.captured_at} rotation_deg={frame.rotation_deg}"),
                })
                self.previous[camera] = (len(messages), len(parts))
                url = "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii")
                parts.append({"type": "image_url", "image_url": {"url": url}})
            messages.append({"role": "user", "content": parts})
            self.pending.clear()
        return self.report

    def close(self):
        self.kernel.close()
        self.pending.clear()
        self.previous.clear()
        self.last_observations.clear()


def create_harness_session(
    provider,
    *,
    robot: Any = None,
    perception: PerceptionService | None = None,
    capabilities: RobotCapabilities | None = None,
    frame_sources: dict[str, Any] | None = None,
    strict: bool | None = None,
    tool_profile: str = "rua",
    embodiment: str = "so101",
    task_notes: str = "",
    recorder: Any = None,
    **options,
) -> AgentSession:
    """Create an AgentSession backed by the unified Robot SDK (or DryRunRobot) and PerceptionService."""
    sources = dict(frame_sources or {})
    if not set(sources) <= {"top", "wrist"} or not all(map(callable, sources.values())):
        raise ValueError("Expected top/wrist snapshot callbacks")

    if capabilities is None:
        cams = tuple(sorted(sources)) if sources else ("top", "wrist")
        capabilities = RobotCapabilities(mode="dry_run", physical_execution=False, allow_motion=False, cameras=cams)

    if robot is None:
        if capabilities.mode == "dry_run":
            robot = DryRunRobot(frame_sources=sources)
        else:
            robot = SdkRobot.connect("so101")

    perception_service = perception or PerceptionService()
    budget = options.get("max_calls", 16)
    prompt = build_layered_prompt(
        capabilities,
        tool_profile=tool_profile,
        embodiment=embodiment,
        task_notes=task_notes,
        max_rounds=options.get("max_rounds", 8),
        max_calls=budget,
        timeout_s=options.get("timeout_s", 60.0),
    )
    if not capabilities.physical_execution:
        prompt += "\n当前为 dry_run：运动调用仅在本地演练，不会驱动真实机械臂。"

    user_emit = options.pop("emit", None)

    def _emit(event):
        if recorder is not None:
            recorder.on_agent_event(event)
        if user_emit is not None:
            user_emit(event)

    def _on_cancel():
        if capabilities.mode == "broker_motion":
            try:
                robot.pause()
            except Exception:
                return ToolResult(False, "failed", error_code="pause_failed")
        return ToolResult(True, "cancelled")

    options["history_turns"] = 0
    return AgentSession(
        provider,
        None,
        system_prompt=prompt,
        emit=_emit,
        on_cancel=_on_cancel,
        episode_factory=lambda: Episode(
            robot, perception_service, capabilities, strict, budget,
            tool_profile=tool_profile, recorder=recorder,
        ),
        **options,
    )
