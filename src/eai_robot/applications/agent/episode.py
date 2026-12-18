"""Application-owned episode, camera feedback and validated skill dispatch."""
import base64
from dataclasses import asdict, dataclass, replace
import math
import time
import uuid

from eai_robot.policy.agents.contracts import ToolInterrupted, ToolResult, TurnResult
from eai_robot.policy.agents.loop import AgentSession
from eai_robot.policy.agents.tools import Tool, ToolRegistry
from eai_robot.policy.model_io.contracts import ProviderError, ToolCall

from .harness import build_prompt, finish_definition, python_definition
from .kernel import Kernel
from .robot import Frame, Robot, VisualRobot

_SKILLS = {"state": "get_robot_state", "detect": "detect_object",
           "start_tracking": "start_tracking", "task": "get_task_status",
           "stop_tracking": "stop_tracking", "stop": "stop_motion"}


@dataclass(frozen=True)
class Snapshot:
    """A JPEG from an application-owned source. Timestamp uses the host monotonic clock."""
    jpeg: bytes
    captured_at: float
    width: int
    height: int
    rotation_deg: int = 0


def shared_source(path):
    """Use the existing preview protocol without opening or owning a capture device."""
    import cv2
    from eai_robot.applications.visual_servo.shared_camera import SharedPreviewCamera, PreviewFrameUnavailable

    camera = SharedPreviewCamera(path)

    def read():
        try:
            if not camera.is_connected:
                camera.connect()
            rgb = camera.async_read(timeout_ms=350)
        except (PreviewFrameUnavailable, TimeoutError, OSError):
            return None
        ok, data = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                                [cv2.IMWRITE_JPEG_QUALITY, 82])
        return Snapshot(data.tobytes(), camera.last_stamp, rgb.shape[1], rgb.shape[0]) if ok else None

    return read


class Episode:
    def __init__(self, host, profile, sources, strict, max_calls):
        self.host, self.profile, self.sources = host, profile, sources
        self.kernel = Kernel(bool(sources))
        self.remaining = max_calls
        self.pending = {}
        self.previous = {}
        self.report = None
        self.tools = ToolRegistry([Tool(python_definition(strict), self.python),
                                   Tool(finish_definition(strict), self.finish)])

    def check_batch(self, calls):
        if len(calls) > 1 and any(call.name == "finish" for call in calls):
            raise ProviderError("finish_must_be_alone")

    def python(self, args, context):
        return self.kernel.run(args["code"], context, self.dispatch)

    def dispatch(self, name, args, context):
        context.check_active()
        if name == "stop":
            # Abort the whole turn through AgentSession.cancel, even inside a cell.
            raise ToolInterrupted("cancelled")
        if self.remaining <= 0:
            raise ProviderError("robot_call_budget")
        self.remaining -= 1
        if name == "look":
            camera = args.get("camera")
            if set(args) != {"camera"} or not isinstance(camera, str) or camera not in self.sources:
                return ToolResult(False, "rejected", error_code="camera_unavailable")
            return self.observe(camera, context)
        if name not in _SKILLS:
            return ToolResult(False, "rejected", error_code="unknown_method")
        call = ToolCall(uuid.uuid4().hex, _SKILLS[name], args)
        # Scope object handles to this task even when a CLI session is reused.
        scoped = replace(context, session_id=f"{context.session_id}:{context.generation}")
        return self.host.invoke(call, scoped, before=self.profile.before_tool)

    def observe(self, camera, context):
        image = self.sources[camera]()
        context.check_active()
        if image is None:
            return ToolResult(False, "rejected", error_code="no_frame")
        age = time.monotonic() - image.captured_at
        if not math.isfinite(age) or not 0 <= age <= 2:
            return ToolResult(False, "rejected", error_code="stale_frame")
        if (not image.jpeg.startswith(b"\xff\xd8") or len(image.jpeg) > 350_000
                or image.rotation_deg not in (0, 90, 180, 270)):
            return ToolResult(False, "rejected", error_code="invalid_frame")
        frame = Frame(uuid.uuid4().hex, camera, image.captured_at, image.width, image.height,
                      image.rotation_deg)
        self.pending[camera] = (frame, image.jpeg)
        return ToolResult(True, "observed", asdict(frame))

    def finish(self, args, context):
        context.check_active()
        self.report = TurnResult("completed", f"{args['status']} · {args['summary']}")
        return ToolResult(True, "completed", args)

    def after_batch(self, messages):
        if self.pending:
            parts = []
            for camera, (frame, jpeg) in self.pending.items():
                # Replace historical image bytes, never mutate an earlier provider request.
                if camera in self.previous:
                    index, slot = self.previous[camera]
                    old = messages[index]
                    content = list(old["content"])
                    content[slot] = {"type": "text", "text": "[旧图已移除]"}
                    messages[index] = {**old, "content": content}
                parts.append({"type": "text", "text": f"{camera} frame_id={frame.frame_id} "
                              f"captured_at={frame.captured_at} rotation_deg={frame.rotation_deg}"})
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


def create_harness_session(provider, skills, *, capabilities, frame_sources=None, strict=None, **options):
    sources = dict(frame_sources or {})
    if not set(sources) <= {"top", "wrist"} or not all(map(callable, sources.values())):
        raise ValueError("Expected top/wrist snapshot callbacks")
    host = skills.registry(capabilities.allowed_tools)
    if not set(_SKILLS.values()) <= set(capabilities.allowed_tools):
        raise ValueError("The tracking harness requires the complete tracking API")
    budget = options.get("max_calls", 16)
    prompt = build_prompt(VisualRobot if sources else Robot, capabilities,
                          max_rounds=options.get("max_rounds", 8), max_calls=budget,
                          timeout_s=options.get("timeout_s", 60.0))
    prompt += f"\n本任务最多调用 {budget} 次机器人方法。停止运动会直接终止本轮。"
    if not capabilities.physical_execution:
        prompt += "\n检测和动作来自模拟数据，与图片内容无关，不能作为真机证据。"
    if sources:
        prompt += "\n可用相机 " + ", ".join(sorted(sources)) + "。检测与图像独立采样，不能假定同帧。"
    options["history_turns"] = 0
    return AgentSession(provider, None, system_prompt=prompt, on_cancel=lambda: skills.stop({}),
                        episode_factory=lambda: Episode(host, capabilities, sources, strict, budget),
                        **options)
