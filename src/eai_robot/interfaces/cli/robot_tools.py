"""Local stdio MCP server for camera observations, perception primitives, and optional motion.

Default mode (``CameraTools``) exposes only read-only camera observations.
Pass ``--perception`` (or instantiate ``RobotTools``) to add read-only
``robot_capabilities``, ``robot_state``, ``find_objects``, ``measure_object``,
and ``pixel_to_world``. Pass ``--enable-motion`` to additionally expose
lease-backed Arm Broker motion tools (never opens serial ports directly).
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import sys
import time

from eai_robot.runtime.camera_broker import Observer, ROLES, Unavailable, status


class CameraTools:
    """Minimal read-only camera observation MCP server (2 tools)."""

    def __init__(self, roles, observer=None):
        self.roles = sorted(set(roles))
        self.observer = observer or Observer()
        self.phase = "new"

    def tools(self):
        return [
            {"name": "camera_status", "description": "Check broker heartbeat and shared camera statistics.",
             "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False}},
            {"name": "get_observation", "description": "Return a fresh oriented JPEG from one shared camera.",
             "inputSchema": {"type": "object", "properties": {
                 "camera": {"type": "string", "enum": self.roles}},
                 "required": ["camera"], "additionalProperties": False}},
        ]

    def call(self, params):
        name, args = params["name"], params.get("arguments", {})
        if not isinstance(args, dict):
            raise ValueError
        try:
            if name == "camera_status" and not args:
                state = status(self.observer.directory)
                info = {r: state["stats"][r] for r in self.roles}
                return {"content": [{"type": "text", "text": json.dumps(info)}]}
            if (name != "get_observation" or set(args) != {"camera"}
                    or args["camera"] not in self.roles):
                raise ValueError
            jpeg, meta = self.observer.read(args["camera"])
            data = {key: meta[key] for key in ("run", "role", "seq", "rotation", "width", "height", "captured_at")}
            data["age_ms"] = round(1000 * (time.monotonic() - meta["monotonic"]), 1)
            return {"content": [{"type": "text", "text": json.dumps(data)},
                                {"type": "image", "mimeType": "image/jpeg",
                                 "data": base64.b64encode(jpeg).decode("ascii")}]}
        except (Unavailable, OSError):
            return {"isError": True, "content": [{"type": "text", "text": "Camera observation unavailable"}]}

    def handle(self, message):
        response = {"jsonrpc": "2.0", "id": None}
        if not isinstance(message, dict) or message.get("jsonrpc") != "2.0" or not isinstance(message.get("method"), str):
            return dict(response, error={"code": -32600, "message": "Invalid request"})
        method = message["method"]
        if "id" not in message:
            if method == "notifications/initialized" and self.phase == "negotiated":
                self.phase = "ready"
            return None
        response["id"] = message["id"]
        params = message.get("params", {})
        if method == "initialize" and self.phase == "new":
            self.phase = "negotiated"
            result = {"protocolVersion": "2025-06-18", "capabilities": {"tools": {}},
                      "serverInfo": {"name": "eai-camera", "version": "0.2.0"}}
        elif method == "ping":
            result = {}
        elif self.phase != "ready":
            return dict(response, error={"code": -32600, "message": "Session not ready"})
        elif method == "tools/list":
            result = {"tools": self.tools()}
        elif method == "tools/call":
            try:
                result = self.call(params)
            except (KeyError, ValueError, TypeError):
                return dict(response, error={"code": -32602, "message": "Unknown tool or invalid arguments"})
        else:
            return dict(response, error={"code": -32601, "message": "Method not found"})
        return dict(response, result=result)


class RobotTools(CameraTools):
    """Extended RUA MCP server exposing perception primitives and optional Broker motion."""

    def __init__(
        self,
        roles,
        observer=None,
        *,
        perception=None,
        workstation=None,
        broker_request=None,
        enable_motion: bool = False,
        lease=None,
    ):
        super().__init__(roles, observer=observer)
        self._perception = perception
        self._workstation = workstation
        self._broker_request = broker_request
        self._enable_motion = bool(enable_motion)
        self._lease = lease

    def _get_perception(self):
        if self._perception is None:
            from eai_robot.perception.service import PerceptionService
            self._perception = PerceptionService()
        return self._perception

    def _get_workstation(self):
        if self._workstation is None:
            from eai_robot.calibration.workstation import load_workstation
            self._workstation = load_workstation()
        return self._workstation

    def _request_broker(self, action, args):
        from eai_robot.interfaces.cli.robot import parse_lease
        from eai_robot.runtime import arm_broker
        req = self._broker_request or arm_broker.request
        lease = self._lease
        if lease is None and action != "state":
            lease = parse_lease(os.environ.get("RUA_LEASE"))
        return req(action, args, lease=lease)

    def tools(self):
        items = list(super().tools())
        items.extend([
            {
                "name": "robot_capabilities",
                "description": "Report workstation cameras, perception backends, and motion authorization.",
                "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
            },
            {
                "name": "robot_state",
                "description": "Read Arm Broker connection, joints, torque, TCP, and lease status.",
                "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
            },
            {
                "name": "find_objects",
                "description": "Detect objects matching a query in one shared camera and return detections + annotated JPEG.",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "query": {"type": "string"},
                        "camera": {"type": "string", "enum": self.roles},
                        "backend": {"type": "string"},
                        "max_results": {"type": "integer", "minimum": 1, "maximum": 20},
                    },
                    "required": ["query"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "measure_object",
                "description": "Project a previously detected object_id onto a known height plane (no fabricated depth).",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "object_id": {"type": "string"},
                        "plane_height_mm": {"type": "number"},
                        "surface": {"type": "string"},
                        "frame": {"type": "string"},
                    },
                    "required": ["object_id"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "pixel_to_world",
                "description": "Project a display-frame pixel (u, v) onto a known plane in base_B or mat mm.",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "u": {"type": "number"},
                        "v": {"type": "number"},
                        "camera": {"type": "string", "enum": self.roles},
                        "plane_height_mm": {"type": "number"},
                        "surface": {"type": "string"},
                        "frame": {"type": "string"},
                    },
                    "required": ["u", "v"],
                    "additionalProperties": False,
                },
            },
        ])
        if self._enable_motion:
            items.extend([
                {
                    "name": "robot_goto",
                    "description": "Move B arm TCP to base_B mm coordinates via Arm Broker (requires lease).",
                    "inputSchema": {
                        "type": "object",
                        "properties": {
                            "x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"},
                            "pitch": {"type": "number"}, "roll": {"type": "number"},
                            "grasp_yaw": {"type": "number"},
                            "path": {"type": "string", "enum": ["line", "joint"]},
                            "speed": {"type": "number"},
                        },
                        "required": ["x", "y", "z"],
                        "additionalProperties": False,
                    },
                },
                {
                    "name": "robot_gripper",
                    "description": "Control B arm gripper via Arm Broker (open, close, ratio, or opening_mm).",
                    "inputSchema": {
                        "type": "object",
                        "properties": {
                            "action": {"type": "string", "enum": ["open", "close"]},
                            "ratio": {"type": "number"},
                            "opening_mm": {"type": "number"},
                        },
                        "additionalProperties": False,
                    },
                },
                {
                    "name": "robot_home",
                    "description": "Return B arm to Ready pose via Arm Broker (empty gripper required).",
                    "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
                },
                {
                    "name": "robot_pause",
                    "description": "Interrupt motion and hold position with torque via Arm Broker.",
                    "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
                },
            ])
        return items

    def _error(self, code: str, message: str):
        return {
            "isError": True,
            "content": [{"type": "text", "text": json.dumps({"ok": False, "code": code, "error": message},
                                                           ensure_ascii=False)}],
        }

    def call(self, params):
        name, args = params["name"], params.get("arguments", {})
        if not isinstance(args, dict):
            raise ValueError
        if name in ("camera_status", "get_observation"):
            return super().call(params)

        try:
            if name == "robot_capabilities" and not args:
                station = self._get_workstation()
                cams = {
                    role: {
                        "status": getattr(station.camera(role), "status", "unknown"),
                        "allow_world_measurement": getattr(station.camera(role), "allow_world_measurement", True),
                    }
                    for role in self.roles if role in station.cameras
                }
                payload = {
                    "ok": True,
                    "workspace_id": station.workspace_id,
                    "cameras": cams,
                    "perception": self._get_perception().describe(),
                    "motion_enabled": self._enable_motion,
                }
                return {"content": [{"type": "text", "text": json.dumps(payload, ensure_ascii=False)}]}

            if name == "robot_state" and not args:
                reply = self._request_broker("state", {})
                return {"isError": not reply.get("ok", False),
                        "content": [{"type": "text", "text": json.dumps(reply, ensure_ascii=False)}]}

            if name == "find_objects":
                from eai_robot.perception.service import annotate_detections, decode_observation_rgb
                from eai_robot.robot import CameraObservation
                camera = args.get("camera", self.roles[0])
                if camera not in self.roles:
                    raise ValueError
                jpeg, meta = self.observer.read(camera)
                obs = CameraObservation(jpeg, meta["monotonic"], meta["width"], meta["height"],
                                        meta["rotation"], camera, meta["run"], meta["seq"])
                found = self._get_perception().find(
                    args["query"],
                    observation=obs,
                    backend=args.get("backend"),
                    max_results=int(args.get("max_results", 5)),
                )
                overlay = annotate_detections(decode_observation_rgb(obs), found)
                payload = {
                    "ok": True,
                    "camera": camera,
                    "frame_id": [meta["run"], meta["seq"]],
                    "detections": [d.describe() for d in found],
                }
                return {"content": [
                    {"type": "text", "text": json.dumps(payload, ensure_ascii=False)},
                    {"type": "image", "mimeType": "image/jpeg",
                     "data": base64.b64encode(overlay).decode("ascii")},
                ]}

            if name == "measure_object":
                measurement = self._get_perception().measure(
                    args["object_id"],
                    workstation=self._get_workstation(),
                    plane_height_mm=args.get("plane_height_mm"),
                    surface=args.get("surface", "mat"),
                    frame=args.get("frame", "base_B"),
                    allow_outside_valid_region=True,
                )
                return {"content": [{"type": "text", "text": json.dumps(
                    {"ok": True, "measurement": measurement.describe()}, ensure_ascii=False)}]}

            if name == "pixel_to_world":
                from eai_robot.robot.projection import unproject
                camera = args.get("camera", self.roles[0])
                if camera not in self.roles:
                    raise ValueError
                point = unproject(
                    self._get_workstation(),
                    (float(args["u"]), float(args["v"])),
                    camera=camera,
                    surface=args.get("surface", "mat"),
                    plane_height_mm=args.get("plane_height_mm"),
                    frame=args.get("frame", "base_B"),
                    allow_outside_valid_region=True,
                )
                payload = {
                    "ok": True,
                    "xyz_mm": list(point.xyz_mm),
                    "frame": point.frame,
                    "source": point.source,
                    "workspace_id": point.workspace_id,
                    "camera": point.camera,
                    "calibration_status": getattr(point, "calibration_status", None),
                    "in_valid_region": getattr(point, "in_valid_region", None),
                    "warning": getattr(point, "warning", None),
                }
                return {"content": [{"type": "text", "text": json.dumps(payload, ensure_ascii=False)}]}

            if self._enable_motion and name in ("robot_goto", "robot_gripper", "robot_home", "robot_pause"):
                if name == "robot_goto":
                    b_args = {"xyz": [args["x"], args["y"], args["z"]],
                              "pitch": args.get("pitch"), "roll": args.get("roll"),
                              "grasp_yaw": args.get("grasp_yaw"),
                              "path": args.get("path", "line"), "speed": args.get("speed", 10)}
                    reply = self._request_broker("goto", b_args)
                elif name == "robot_gripper":
                    b_args = {}
                    if "action" in args:
                        b_args["ratio"] = 1 if args["action"] == "open" else 0
                    elif "ratio" in args:
                        b_args["ratio"] = args["ratio"]
                    elif "opening_mm" in args:
                        b_args["opening_mm"] = args["opening_mm"]
                    else:
                        raise ValueError
                    reply = self._request_broker("gripper", b_args)
                elif name == "robot_home":
                    reply = self._request_broker("home", {})
                else:
                    reply = self._request_broker("pause", {})
                return {"isError": not reply.get("ok", False),
                        "content": [{"type": "text", "text": json.dumps(reply, ensure_ascii=False)}]}

            raise ValueError
        except (Unavailable, OSError) as exc:
            return self._error("unavailable", str(exc))
        except Exception as exc:
            code = getattr(exc, "code", None)
            if code:
                return self._error(code, str(exc))
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--view", action="append", choices=ROLES, required=True,
                        help="Camera that the MCP client may read. Repeat for both.")
    parser.add_argument("--perception", action="store_true",
                        help="Expose read-only perception & projection tools (find_objects, measure_object, pixel_to_world)")
    parser.add_argument("--enable-motion", action="store_true",
                        help="Expose lease-backed Arm Broker motion tools (implies --perception)")
    parser.add_argument("--perception-endpoint",
                        help="Optional HTTP perception microservice URL (e.g. http://127.0.0.1:8100)")
    args = parser.parse_args()

    if args.perception or args.enable_motion:
        from eai_robot.perception.service import PerceptionService
        perc = PerceptionService()
        if args.perception_endpoint:
            from eai_robot.perception.client import HttpPerceptionClient
            perc.register_backend("http-perception",
                                  HttpPerceptionClient(args.perception_endpoint, name="http-perception"))
        server = RobotTools(args.view, perception=perc, enable_motion=args.enable_motion)
    else:
        server = CameraTools(args.view)

    for line in sys.stdin:
        try:
            reply = server.handle(json.loads(line))
        except json.JSONDecodeError:
            reply = {"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "Parse error"}}
        if reply is not None:
            print(json.dumps(reply, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
