"""Explicit offline fixture: scripted tabletop perception + dry-run replay, no model inference."""
from __future__ import annotations

import json
import time

from eai_robot.core.snapshot import Snapshot
from eai_robot.harness.model_io.contracts import ChatReply, ModelEvent, ProviderError, ToolCall


class HarnessDemoProvider:
    """Scripted two-view tabletop replay. Never opens cameras, serial ports, or a model API."""

    def __init__(self):
        import cv2
        import numpy as np

        self.index = 0

        def frame():
            image = np.full((480, 640, 3), (120, 120, 120), dtype=np.uint8)
            # Blue cube near center and white box to the right (RGB -> BGR for cv2.imencode)
            image[220:260, 300:340] = (230, 80, 30)
            image[200:280, 440:520] = (245, 245, 245)
            return Snapshot(cv2.imencode(".jpg", image)[1].tobytes(), time.monotonic(), 640, 480)

        self.sources = {"top": frame, "wrist": frame}

    def describe(self):
        return {"adapter": "offline_demo", "execution": "in_process", "real_model": False}

    def complete(self, request, *, cancel):
        steps = [
            'robo.look("top"); cubes = robo.find("blue cube", camera="top"); print(cubes[0])',
            'm = robo.measure(cubes[0].object_id, plane_height_mm=20, frame="mat"); print(m)',
            'state = robo.goto(200, 0, 100); print(state.motion, state.tcp_mm)',
        ]
        if self.index:
            result = next(m for m in reversed(request.messages) if m["role"] == "tool")
            payload = json.loads(result["content"])
            if not payload["ok"] or "exception" in payload["data"]:
                raise ProviderError("demo_cell_failed")
        if self.index < len(steps):
            call = ToolCall(str(self.index), "python", {"code": steps[self.index]})
        else:
            call = ToolCall("end", "finish", {
                "status": "success",
                "summary": "离线回放完成：在合成顶视图中定位蓝块、计算垫面+20mm 坐标并演练 goto，未连接真机。",
            })
        self.index += 1
        return ChatReply(request.request_id, request.session_id, request.generation,
                         tool_calls=(call,), finish_reason="tool_calls")

    def stream(self, request, *, cancel):
        yield ModelEvent("done", reply=self.complete(request, cancel=cancel))

    def close(self):
        pass
