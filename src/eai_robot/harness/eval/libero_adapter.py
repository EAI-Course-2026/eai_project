"""LIBERO simulator adapter exposing the unified Robot SDK surface for Harness ablations.

Importing this module does not import ``libero``, ``robosuite``, or ``mujoco`` so the
macOS control environment and offline CI stay free of simulation dependencies.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Any
import uuid

import cv2
import numpy as np

from eai_robot.robot import CameraObservation
from eai_robot.robot.projection import Point

_CAMERA_ALIASES = {
    "top": "agentview",
    "agentview": "agentview",
    "wrist": "robot0_eye_in_hand",
    "robot0_eye_in_hand": "robot0_eye_in_hand",
}


@dataclass(frozen=True)
class LiberoCameraCalibration:
    """Pinhole intrinsics and world_T_cam extrinsics (metres) for one LIBERO camera."""

    name: str
    width: int
    height: int
    matrix: np.ndarray        # 3x3
    world_T_cam: np.ndarray   # 4x4 (OpenCV optical frame: +X right, +Y down, +Z forward)


class LiberoRobotAdapter:
    """Adapter wrapping a LIBERO OffScreenRenderEnv for Minimal / Geo / RUA ablations.

    Units at the RobotProxy boundary follow ``eai_robot.robot`` conventions (mm for
    positions/steps) while internally converting to LIBERO's OSC_POSE action space
    (metres + gripper command in [-1, 1]). Every simulator step is counted in
    ``env_steps`` regardless of tool profile.
    """

    def __init__(
        self,
        env: Any,
        *,
        task_name: str = "libero_object",
        step_budget: int = 300,
        max_step_m: float = 0.02,
        calibrations: dict[str, LiberoCameraCalibration] | None = None,
    ) -> None:
        self._env = env
        self.task_name = task_name
        self.step_budget = int(step_budget)
        self.max_step_m = float(max_step_m)
        self._calibrations = dict(calibrations or {})
        self._run = f"libero-{uuid.uuid4().hex[:8]}"
        self._seq: dict[str, int] = {}
        self._obs: dict[str, Any] = {}
        self._last_depths: dict[str, np.ndarray] = {}
        self._env_steps = 0
        self._gripper_cmd = -1.0  # -1 = open, +1 = close in LIBERO OSC_POSE
        self._home_eef_m: np.ndarray | None = None
        self._last_motion = "idle"
        self._last_command_id: str | None = None

    @property
    def env_steps(self) -> int:
        return self._env_steps

    @property
    def steps_left(self) -> int:
        return max(0, self.step_budget - self._env_steps)

    def reset(self, init_state: Any = None) -> dict[str, Any]:
        obs = self._env.reset()
        if init_state is not None and hasattr(self._env, "set_init_state"):
            obs = self._env.set_init_state(init_state)
        self._obs = dict(obs)
        self._env_steps = 0
        self._gripper_cmd = -1.0
        self._last_motion = "idle"
        self._home_eef_m = self._eef_pos_m().copy()
        return self._obs

    def check_success(self) -> bool:
        if hasattr(self._env, "check_success"):
            return bool(self._env.check_success())
        return False

    def _eef_pos_m(self) -> np.ndarray:
        pos = self._obs.get("robot0_eef_pos")
        if pos is None:
            return np.zeros(3, dtype=float)
        return np.asarray(pos, dtype=float).reshape(3)

    def _step_env(self, delta_pos_m: np.ndarray, delta_rot: np.ndarray | None = None,
                  gripper: float | None = None) -> bool:
        if self._env_steps >= self.step_budget:
            self._last_motion = "budget_exhausted"
            return False
        if gripper is not None:
            self._gripper_cmd = float(gripper)
        dpos = np.clip(np.asarray(delta_pos_m, dtype=float).reshape(3) / self.max_step_m, -1.0, 1.0)
        drot = np.zeros(3, dtype=float) if delta_rot is None else np.clip(
            np.asarray(delta_rot, dtype=float).reshape(3), -1.0, 1.0
        )
        action = np.concatenate([dpos, drot, [self._gripper_cmd]]).astype(float)
        obs, _reward, done, _info = self._env.step(action)
        self._obs = dict(obs)
        self._env_steps += 1
        return bool(done)

    def _resolve_camera(self, role: str) -> str:
        resolved = _CAMERA_ALIASES.get(role)
        if resolved is None:
            raise ValueError(f"unsupported LIBERO camera {role!r}")
        return resolved

    def state(self) -> dict[str, Any]:
        eef_mm = (self._eef_pos_m() * 1000.0).tolist()
        return {
            "arm": "libero_panda",
            "run": self._run,
            "connected": True,
            "motion": self._last_motion,
            "mode": "libero_sim",
            "enabled": True,
            "torque": True,
            "tcp_mm": [round(v, 2) for v in eef_mm],
            "feedback_age_ms": 0.0,
            "error": None,
            "joints": [],
            "ownership": {
                "holder": "libero",
                "env_steps": self._env_steps,
                "steps_left": self.steps_left,
                "success": self.check_success(),
            },
            "last_endpoint": None,
            "last_command_id": self._last_command_id,
            "active_command_id": None,
        }

    def look(self, role: str = "top", *, max_age_ms: int = 200, timeout: float = 1.0) -> CameraObservation:
        cam_key = self._resolve_camera(role)
        img_key = f"{cam_key}_image"
        rgb = self._obs.get(img_key)
        if rgb is None:
            raise RuntimeError(f"LIBERO observation missing {img_key!r}")
        rgb_arr = np.asarray(rgb, dtype=np.uint8)
        # LIBERO/MuJoCo images are vertically flipped relative to standard top-left origin.
        if getattr(self._env, "flip_images", True):
            rgb_arr = np.flipud(rgb_arr).copy()
        depth = self._obs.get(f"{cam_key}_depth")
        if depth is not None:
            depth_arr = np.asarray(depth, dtype=float)
            if depth_arr.ndim == 3:
                depth_arr = depth_arr[..., 0]
            depth_arr = self._convert_depth_to_metres(depth_arr)
            if getattr(self._env, "flip_images", True):
                depth_arr = np.flipud(depth_arr).copy()
            self._last_depths[cam_key] = depth_arr

        h, w = rgb_arr.shape[:2]
        bgr = cv2.cvtColor(rgb_arr, cv2.COLOR_RGB2BGR)
        ok, encoded = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise RuntimeError("failed to encode LIBERO observation JPEG")
        self._seq[role] = self._seq.get(role, 0) + 1
        return CameraObservation(
            jpeg=encoded.tobytes(),
            captured_at=time.monotonic(),
            width=w,
            height=h,
            rotation_deg=0,
            role=role,
            run=self._run,
            sequence=self._seq[role],
        )

    def _sim(self):
        """Resolve the underlying MuJoCo sim from a LIBERO OffScreenRenderEnv."""
        inner = getattr(self._env, "env", self._env)
        return getattr(inner, "sim", None)

    def _convert_depth_to_metres(self, depth_arr: np.ndarray) -> np.ndarray:
        """Convert MuJoCo normalized [0, 1] depth buffer to metric metres when sim is present."""
        sim = self._sim()
        if sim is None:
            return depth_arr
        try:
            from robosuite.utils import camera_utils
            real = camera_utils.get_real_depth_map(sim, depth_arr)
            return np.asarray(real, dtype=float).squeeze()
        except Exception:
            return depth_arr

    def _get_calibration(self, cam_key: str) -> LiberoCameraCalibration:
        if cam_key in self._calibrations:
            return self._calibrations[cam_key]
        if hasattr(self._env, "get_camera_calibration"):
            return self._env.get_camera_calibration(cam_key)
        sim = self._sim()
        if sim is not None:
            from robosuite.utils import camera_utils
            img = self._obs.get(f"{cam_key}_image")
            h, w = (int(img.shape[0]), int(img.shape[1])) if img is not None else (256, 256)
            k = np.asarray(camera_utils.get_camera_intrinsic_matrix(sim, cam_key, h, w), dtype=float)
            # robosuite returns world_T_cam in OpenCV optical convention (+X right, +Y down, +Z forward)
            w_t_c = np.asarray(camera_utils.get_camera_extrinsic_matrix(sim, cam_key), dtype=float)
            return LiberoCameraCalibration(cam_key, w, h, k, w_t_c)
        raise RuntimeError(f"no camera calibration available for {cam_key!r}")

    def to_world(
        self,
        pixel,
        *,
        observation=None,
        camera=None,
        surface: str = "mat",
        plane_height_mm: float | None = None,
        depth_mm: float | None = None,
        frame: str = "base_B",
        allow_outside_valid_region: bool = True,
    ) -> Point:
        role = getattr(observation, "role", None) or camera or "top"
        cam_key = self._resolve_camera(role)
        cal = self._get_calibration(cam_key)
        u, v = float(pixel[0]), float(pixel[1])
        fx, fy = float(cal.matrix[0, 0]), float(cal.matrix[1, 1])
        cx, cy = float(cal.matrix[0, 2]), float(cal.matrix[1, 2])
        ray_cam = np.array([(u - cx) / fx, (v - cy) / fy, 1.0], dtype=float)

        if depth_mm is not None:
            z_m = float(depth_mm) / 1000.0
            p_cam = ray_cam * z_m
            p_world = cal.world_T_cam[:3, :3] @ p_cam + cal.world_T_cam[:3, 3]
            source = "depth_arg"
        elif plane_height_mm is None and cam_key in self._last_depths:
            depth_map = self._last_depths[cam_key]
            ix = int(np.clip(round(u), 0, depth_map.shape[1] - 1))
            iy = int(np.clip(round(v), 0, depth_map.shape[0] - 1))
            z_m = float(depth_map[iy, ix])
            if not math.isfinite(z_m) or z_m <= 0:
                raise ValueError("invalid LIBERO depth at pixel")
            p_cam = ray_cam * z_m
            p_world = cal.world_T_cam[:3, :3] @ p_cam + cal.world_T_cam[:3, 3]
            source = "sim_depth"
        else:
            z_plane_m = 0.0 if plane_height_mm is None else float(plane_height_mm) / 1000.0
            origin = cal.world_T_cam[:3, 3]
            direction = cal.world_T_cam[:3, :3] @ ray_cam
            if abs(direction[2]) < 1e-9:
                raise ValueError("camera ray is parallel to target plane")
            t = (z_plane_m - origin[2]) / direction[2]
            if t <= 0:
                raise ValueError("plane intersection lies behind the camera")
            p_world = origin + t * direction
            source = f"plane:{surface}+{z_plane_m * 1000.0:g}mm"

        return Point(
            xyz_mm=tuple(float(v * 1000.0) for v in p_world),
            frame=frame,
            source=source,
            workspace_id=self.task_name,
            camera=role,
            frame_id=(observation.run, observation.sequence) if observation else None,
        )

    def to_pixel(self, point, *, observation=None, camera=None, frame=None) -> tuple[float, float]:
        role = getattr(observation, "role", None) or camera or "top"
        cam_key = self._resolve_camera(role)
        cal = self._get_calibration(cam_key)
        xyz_mm = point.xyz_mm if isinstance(point, Point) else point
        p_world = np.asarray(xyz_mm, dtype=float).reshape(3) / 1000.0
        cam_T_world = np.linalg.inv(cal.world_T_cam)
        p_cam = cam_T_world[:3, :3] @ p_world + cam_T_world[:3, 3]
        if p_cam[2] <= 1e-6:
            raise ValueError("point lies behind the camera")
        uv_h = cal.matrix @ (p_cam / p_cam[2])
        return (float(uv_h[0]), float(uv_h[1]))

    def goto(
        self,
        x: float,
        y: float,
        z: float,
        *,
        pitch=None,
        roll=None,
        grasp_yaw=None,
        tcp="fixed_finger_tip",
        path="line",
        speed: float = 10.0,
        max_substeps: int = 40,
    ) -> dict[str, Any]:
        target_m = np.array([float(x), float(y), float(z)], dtype=float) / 1000.0
        self._last_command_id = uuid.uuid4().hex[:12]
        for _ in range(max_substeps):
            err = target_m - self._eef_pos_m()
            if float(np.linalg.norm(err)) <= 0.005:
                self._last_motion = "reached"
                return self.state()
            if self.steps_left <= 0:
                self._last_motion = "budget_exhausted"
                return self.state()
            done = self._step_env(err)
            if done or self.check_success():
                self._last_motion = "reached" if self.check_success() else "settled"
                return self.state()
        final_err_mm = float(np.linalg.norm(target_m - self._eef_pos_m()) * 1000.0)
        self._last_motion = "reached" if final_err_mm <= 5.0 else "settled" if final_err_mm <= 15.0 else "not_reached"
        return self.state()

    def step(self, axis: str, mm: int) -> dict[str, Any]:
        idx = {"x": 0, "y": 1, "z": 2}.get(axis)
        if idx is None or int(mm) not in (-10, -5, -1, 1, 5, 10):
            raise ValueError("step expects axis in x/y/z and mm in ±1/5/10")
        delta = np.zeros(3, dtype=float)
        delta[idx] = float(mm) / 1000.0
        self._last_command_id = uuid.uuid4().hex[:12]
        self._step_env(delta)
        self._last_motion = "reached"
        return self.state()

    def gripper(self, action=None, *, opening_mm=None, ratio=None) -> dict[str, Any]:
        if sum(v is not None for v in (action, opening_mm, ratio)) != 1:
            raise ValueError("choose open, close, opening_mm or ratio")
        if action == "open" or (ratio is not None and float(ratio) >= 0.5):
            cmd = -1.0
        elif action == "close" or (ratio is not None and float(ratio) < 0.5):
            cmd = 1.0
        else:
            cmd = -1.0 if float(opening_mm) >= 24.0 else 1.0
        self._last_command_id = uuid.uuid4().hex[:12]
        for _ in range(8):
            if self.steps_left <= 0:
                break
            self._step_env(np.zeros(3), gripper=cmd)
            if self.check_success():
                break
        self._last_motion = "reached"
        return self.state()

    def home(self) -> dict[str, Any]:
        if self._home_eef_m is None:
            return self.state()
        x, y, z = (self._home_eef_m * 1000.0).tolist()
        return self.goto(x, y, z)

    def pause(self) -> dict[str, Any]:
        self._last_motion = "paused"
        return self.state()

    def stop(self) -> dict[str, Any]:
        self._last_motion = "paused"
        return self.state()
