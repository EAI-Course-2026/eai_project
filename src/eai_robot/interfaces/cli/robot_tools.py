"""Local stdio MCP server for camera observations, perception primitives, and optional motion.

Default mode (``CameraTools``) exposes only read-only camera observations.
Pass ``--perception`` (or instantiate ``RobotTools``) to add read-only
observation/perception tools tiered by ``--profile minimal | geo | rua``.
Pass ``--enable-motion`` to additionally expose lease-backed Arm Broker motion
tools (with optional ``--auto-lease`` background heartbeat; never opens serial
ports directly).
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import sys
from threading import Event, Lock, Thread
import time

from eai_robot.runtime.camera_broker import Observer, ROLES, Unavailable, status, view_rotation

MCP_PROFILES = ("minimal", "geo", "rua")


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
                      "serverInfo": {"name": "eai-camera", "version": "0.3.0"}}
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

    def close(self):
        pass


class RobotTools(CameraTools):
    """Extended RUA MCP server supporting ablation profiles and optional auto-lease heartbeat."""

    def __init__(
        self,
        roles,
        observer=None,
        *,
        perception=None,
        workstation=None,
        broker_request=None,
        profile: str = "rua",
        enable_motion: bool = False,
        lease=None,
        auto_lease: bool = False,
        lease_holder: str = "mcp-agent",
        heartbeat_s: float = 15.0,
    ):
        if profile not in MCP_PROFILES:
            raise ValueError(f"profile must be one of {MCP_PROFILES}")
        if heartbeat_s <= 0:
            raise ValueError("heartbeat_s must be positive")
        super().__init__(roles, observer=observer)
        self._perception = perception
        self._workstation = workstation
        self._broker_request = broker_request
        self._profile = profile
        self._enable_motion = bool(enable_motion)
        self._lease_lock = Lock()
        self._lease = lease
        self._owned_lease = False
        self._stop_hb = Event()
        self._hb_thread: Thread | None = None
        self._camera_rotations: dict[str, int] = {}
        if self._enable_motion and auto_lease:
            self._start_auto_lease(lease_holder, float(heartbeat_s))

    def _start_auto_lease(self, holder: str, interval_s: float) -> None:
        from eai_robot.interfaces.cli.robot import parse_lease
        from eai_robot.runtime import arm_broker
        req = self._broker_request or arm_broker.request
        with self._lease_lock:
            if self._lease is None:
                env_lease = parse_lease(os.environ.get("RUA_LEASE"))
                if env_lease is not None:
                    hb = req("heartbeat", {}, lease=env_lease)
                    if hb.get("ok"):
                        self._lease = env_lease
            if self._lease is None:
                acquired = req("acquire", {"holder": holder}, lease=None)
                if not acquired.get("ok"):
                    raise RuntimeError(f"MCP auto-lease acquire failed: {acquired.get('error')}")
                self._lease = acquired["lease"]
                self._owned_lease = True

        def _loop():
            while not self._stop_hb.wait(interval_s):
                with self._lease_lock:
                    lease = self._lease
                if lease is None:
                    continue
                try:
                    reply = req("heartbeat", {}, lease=lease)
                except Exception:
                    continue
                if not reply.get("ok") and reply.get("code") in ("lease_revoked", "motion_blocked", "lease_missing"):
                    with self._lease_lock:
                        if self._lease == lease:
                            self._lease = None

        self._hb_thread = Thread(target=_loop, name="mcp-lease-heartbeat", daemon=True)
        self._hb_thread.start()

    def close(self):
        self._stop_hb.set()
        if self._hb_thread is not None:
            self._hb_thread.join(timeout=2.0)
            self._hb_thread = None
        with self._lease_lock:
            lease = self._lease if self._owned_lease else None
            self._lease = None
            self._owned_lease = False
        if lease is not None:
            from eai_robot.runtime import arm_broker
            req = self._broker_request or arm_broker.request
            try:
                req("release", {}, lease=lease)
            except Exception:
                pass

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
        with self._lease_lock:
            lease = self._lease
        if lease is None and action != "state":
            lease = parse_lease(os.environ.get("RUA_LEASE"))
        if req is arm_broker.request and action == "run_policy":
            timeout = max(45.0, float(args.get("duration_s", 25.0)) + 25.0)
            return req(action, args, lease=lease, timeout=timeout)
        return req(action, args, lease=lease)

    def tools(self):
        items = list(super().tools())
        items.extend([
            {
                "name": "robot_capabilities",
                "description": "Report workstation cameras, perception backends, profile, and motion authorization.",
                "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
            },
            {
                "name": "robot_state",
                "description": "Read Arm Broker connection, joints, torque, TCP, and lease status.",
                "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
            },
        ])
        if self._profile in ("geo", "rua"):
            items.append({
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
            })
        if self._profile == "rua":
            items.extend([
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
                    "name": "segment_object",
                    "description": "Segment one object by text prompt, point_px [u, v], or box_px [x, y, w, h] and return mask overlay.",
                    "inputSchema": {
                        "type": "object",
                        "properties": {
                            "prompt": {"type": "string"},
                            "point_px": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2},
                            "box_px": {"type": "array", "items": {"type": "number"}, "minItems": 4, "maxItems": 4},
                            "camera": {"type": "string", "enum": self.roles},
                            "backend": {"type": "string"},
                        },
                        "additionalProperties": False,
                    },
                },
                {
                    "name": "list_things",
                    "description": "List unexpired object_ids cached by find_objects or segment_object.",
                    "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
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
            ])
        if self._enable_motion:
            items.extend([
                {
                    "name": "robot_step",
                    "description": "Relative TCP nudge in base frame (-10, -5, -1, 1, 5, 10 mm) via Arm Broker.",
                    "inputSchema": {
                        "type": "object",
                        "properties": {
                            "axis": {"type": "string", "enum": ["x", "y", "z"]},
                            "mm": {"type": "integer", "enum": [-10, -5, -1, 1, 5, 10]},
                        },
                        "required": ["axis", "mm"],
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
                    "name": "robot_pause",
                    "description": "Interrupt motion and hold position with torque via Arm Broker.",
                    "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
                },
            ])
            if self._profile == "rua":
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
                        "name": "robot_home",
                        "description": "Return B arm to Ready pose via Arm Broker (empty gripper required).",
                        "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
                    },
                    {
                        "name": "run_policy",
                        "description": (
                            "Execute a closed-loop learned policy (e.g. ACT 10k) on B arm under the active "
                            "Arm Broker lease without dropping torque. Supports pause/stop preemption."
                        ),
                        "inputSchema": {
                            "type": "object",
                            "properties": {
                                "task": {"type": "string"},
                                "duration_s": {"type": "number", "minimum": 0.5, "maximum": 60.0},
                                "manifest": {"type": "string"},
                                "limits": {"type": "string"},
                                "chunk_steps": {"type": "integer", "minimum": 1, "maximum": 100},
                                "prefetch_steps": {"type": "integer", "minimum": 0, "maximum": 20},
                                "device": {"type": "string", "enum": ["mps", "cpu", "cuda"]},
                                "remote": {"type": "string"},
                            },
                            "required": ["task"],
                            "additionalProperties": False,
                        },
                    },
                ])
        return items

    def _allowed_tool_names(self) -> set[str]:
        return {spec["name"] for spec in self.tools()}

    def _resolve_camera_rotation(self, camera: str) -> int:
        if camera in self._camera_rotations:
            return self._camera_rotations[camera]
        directory = getattr(self.observer, "directory", None)
        if directory is not None:
            try:
                state = status(directory)
                cam = (state.get("cameras") or {}).get(camera)
                if isinstance(cam, dict) and "rotation" in cam:
                    return int(cam["rotation"]) % 360
            except Exception:
                pass
        try:
            from eai_robot.config import load_config

            return int(view_rotation(load_config(), camera)) % 360
        except Exception:
            pass
        return 0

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
        if name not in self._allowed_tool_names():
            raise ValueError
        if name in ("camera_status", "get_observation"):
            result = super().call(params)
            if name == "get_observation" and not result.get("isError"):
                try:
                    meta = json.loads(result["content"][0]["text"])
                    self._camera_rotations[meta["role"]] = int(meta["rotation"]) % 360
                except (KeyError, ValueError, TypeError, IndexError):
                    pass
            return result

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
                    "profile": self._profile,
                    "workspace_id": station.workspace_id,
                    "cameras": cams,
                    "perception": self._get_perception().describe() if self._profile == "rua" else None,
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
                self._camera_rotations[camera] = int(meta["rotation"]) % 360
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

            if name == "segment_object":
                from eai_robot.perception.service import annotate_detections, decode_observation_rgb
                from eai_robot.robot import CameraObservation
                if not any(args.get(k) is not None for k in ("prompt", "point_px", "box_px")):
                    raise ValueError
                camera = args.get("camera", self.roles[0])
                if camera not in self.roles:
                    raise ValueError
                jpeg, meta = self.observer.read(camera)
                self._camera_rotations[camera] = int(meta["rotation"]) % 360
                obs = CameraObservation(jpeg, meta["monotonic"], meta["width"], meta["height"],
                                        meta["rotation"], camera, meta["run"], meta["seq"])
                hit = self._get_perception().segment(
                    args.get("prompt"),
                    observation=obs,
                    point_px=tuple(args["point_px"]) if args.get("point_px") is not None else None,
                    box_px=tuple(args["box_px"]) if args.get("box_px") is not None else None,
                    backend=args.get("backend"),
                )
                if hit is None:
                    return self._error("not_found", "no object matched segment prompt")
                overlay = annotate_detections(decode_observation_rgb(obs), [hit])
                payload = {
                    "ok": True,
                    "camera": camera,
                    "frame_id": [meta["run"], meta["seq"]],
                    "detection": hit.describe(),
                }
                return {"content": [
                    {"type": "text", "text": json.dumps(payload, ensure_ascii=False)},
                    {"type": "image", "mimeType": "image/jpeg",
                     "data": base64.b64encode(overlay).decode("ascii")},
                ]}

            if name == "list_things" and not args:
                things = {oid: det.describe() for oid, det in self._get_perception().things.items()}
                return {"content": [{"type": "text", "text": json.dumps(
                    {"ok": True, "things": things}, ensure_ascii=False)}]}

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
                rotation = self._resolve_camera_rotation(camera)
                point = unproject(
                    self._get_workstation(),
                    (float(args["u"]), float(args["v"])),
                    camera=camera,
                    rotation_deg=rotation,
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
                    "rotation_deg": rotation,
                    "calibration_status": getattr(point, "calibration_status", None),
                    "in_valid_region": getattr(point, "in_valid_region", None),
                    "warning": getattr(point, "warning", None),
                }
                return {"content": [{"type": "text", "text": json.dumps(payload, ensure_ascii=False)}]}

            if self._enable_motion and name in ("robot_step", "robot_goto", "robot_gripper", "robot_home", "robot_pause", "run_policy"):
                if name == "robot_step":
                    reply = self._request_broker("step", {"axis": args["axis"], "mm": int(args["mm"])})
                elif name == "robot_goto":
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
                elif name == "run_policy":
                    b_args = {k: v for k, v in args.items() if v is not None}
                    reply = self._request_broker("run_policy", b_args)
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
                        help="Expose read-only perception & projection tools")
    parser.add_argument("--profile", choices=MCP_PROFILES, default="rua",
                        help="Tool profile for ablation (minimal, geo, rua; default: rua)")
    parser.add_argument("--enable-motion", action="store_true",
                        help="Expose lease-backed Arm Broker motion tools")
    parser.add_argument("--auto-lease", action="store_true",
                        help="Automatically acquire and heartbeat a Broker motion lease on startup")
    parser.add_argument("--lease-holder", default="mcp-agent",
                        help="Holder name when --auto-lease is set")
    parser.add_argument("--heartbeat", type=float, default=15.0,
                        help="Auto-lease heartbeat interval in seconds (default: 15)")
    parser.add_argument("--perception-endpoint",
                        help="Optional HTTP perception microservice URL (e.g. http://127.0.0.1:8100)")
    args = parser.parse_args()

    if args.perception or args.enable_motion:
        from eai_robot.perception.client import (
            HttpPerceptionClient,
            resolve_perception_endpoint,
            resolve_perception_timeout_s,
        )
        from eai_robot.perception.service import PerceptionService
        url = resolve_perception_endpoint(args.perception_endpoint)
        if url:
            client = HttpPerceptionClient(url, name="sam3", timeout_s=resolve_perception_timeout_s())
            perc = PerceptionService(backends={"sam3": client}, default_detector="sam3", default_segmenter="sam3")
        else:
            perc = PerceptionService()
        server = RobotTools(
            args.view,
            perception=perc,
            profile=args.profile,
            enable_motion=args.enable_motion,
            auto_lease=args.auto_lease,
            lease_holder=args.lease_holder,
            heartbeat_s=args.heartbeat,
        )
    else:
        server = CameraTools(args.view)

    try:
        for line in sys.stdin:
            try:
                reply = server.handle(json.loads(line))
            except json.JSONDecodeError:
                reply = {"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "Parse error"}}
            if reply is not None:
                print(json.dumps(reply, allow_nan=False), flush=True)
    finally:
        server.close()


if __name__ == "__main__":
    main()
