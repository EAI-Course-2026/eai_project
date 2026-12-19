"""Read-only workstation profile, frame graph and planar camera geometry.

The loader uses only standard library, numpy and calibration readers.  It never
opens a serial port, camera or hardware backend.  All lengths are SI metres;
pixels are raw camera pixels in the camera's stored resolution.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import tomllib
from typing import Any, Mapping

import numpy as np

from eai_robot.calibration.vision.intrinsics import load_intrinsics
from eai_robot.calibration.workstation.transforms import invert, make_transform, validate_transform
from eai_robot.config import ROOT

WORKSPACE_SCHEMA_VERSION = 1
PROFILE_SCHEMA_VERSION = 1
DISTORTION_ORDER = ("k1", "k2", "p1", "p2", "k3")


def _merge(base: Mapping[str, Any], overlay: Mapping[str, Any]) -> dict[str, Any]:
    result = dict(base)
    for key, value in overlay.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = _merge(result[key], value)
        else:
            result[key] = value
    return result


def _read_json(path: Path, label: str) -> dict[str, Any]:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"{label} 无法读取: {path.name}") from exc
    if not isinstance(data, dict):
        raise ValueError(f"{label} 必须是 JSON 对象")
    return data


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def _resolve_file(root: Path, value: Any, label: str) -> Path:
    if not isinstance(value, str) or not value:
        raise ValueError(f"{label} 必须是仓库相对路径")
    relative = Path(value)
    if relative.is_absolute():
        raise ValueError(f"{label} 不能使用绝对路径: {value}")
    resolved_root = root.resolve()
    path = (resolved_root / relative).resolve()
    if not path.is_relative_to(resolved_root):
        raise ValueError(f"{label} 超出工作区根目录: {value}")
    if not path.is_file():
        raise ValueError(f"{label} 文件不存在: {value}")
    return path


def _finite_number(value: Any, label: str, *, minimum: float | None = None) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{label} 必须是数值")
    number = float(value)
    if not np.isfinite(number):
        raise ValueError(f"{label} 必须是有限数值")
    if minimum is not None and number < minimum:
        raise ValueError(f"{label} 不能小于 {minimum}")
    return number


def _vector(value: Any, size: int, label: str) -> np.ndarray:
    array = np.asarray(value, dtype=float)
    if array.shape != (size,) or not np.all(np.isfinite(array)):
        raise ValueError(f"{label} 必须是 {size} 个有限数值")
    return array


def _distortion_coefficients(distortion: Any) -> tuple[float, float, float, float, float]:
    values = np.asarray(distortion, dtype=float)
    if values.shape == (4,):
        return float(values[0]), float(values[1]), float(values[2]), float(values[3]), 0.0
    if values.shape == (5,):
        return tuple(float(value) for value in values)  # type: ignore[return-value]
    raise ValueError("仅支持 4 或 5 个 OpenCV 畸变系数 (k1, k2, p1, p2[, k3])")


def _distort_normalized(x: float, y: float, distortion: Any) -> tuple[float, float]:
    k1, k2, p1, p2, k3 = _distortion_coefficients(distortion)
    r2 = x * x + y * y
    radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
    xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
    yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
    return xd, yd


def _undistort_normalized(xd: float, yd: float, distortion: Any) -> tuple[float, float]:
    k1, k2, p1, p2, k3 = _distortion_coefficients(distortion)
    x, y = float(xd), float(yd)
    for _ in range(50):
        r2 = x * x + y * y
        radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
        if abs(radial) < 1e-12:
            raise ValueError("畸变模型奇异，无法去畸变")
        dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
        dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
        nx = (xd - dx) / radial
        ny = (yd - dy) / radial
        if max(abs(nx - x), abs(ny - y)) <= 1e-14:
            return nx, ny
        x, y = nx, ny
    raise ValueError("畸变反演未收敛")


@dataclass(frozen=True)
class ValidRegion:
    """Axis-aligned validated calibration patch in a declared frame (metres)."""

    frame: str
    x_range_m: tuple[float, float]
    y_range_m: tuple[float, float]
    z_range_m: tuple[float, float] | None = None

    def contains(self, point_m: Any) -> bool:
        p = np.asarray(point_m, dtype=float)
        if p.shape != (3,) or not np.all(np.isfinite(p)):
            return False
        if not (self.x_range_m[0] <= float(p[0]) <= self.x_range_m[1]):
            return False
        if not (self.y_range_m[0] <= float(p[1]) <= self.y_range_m[1]):
            return False
        if self.z_range_m is not None and not (self.z_range_m[0] <= float(p[2]) <= self.z_range_m[1]):
            return False
        return True

    def validate(self, point_m: Any, label: str = "") -> None:
        if not self.contains(point_m):
            p = np.asarray(point_m, dtype=float)
            prefix = f"{label}: " if label else ""
            raise ValueError(
                f"{prefix}目标点 ({p[0]*1000:.1f}, {p[1]*1000:.1f}) mm 超出已验证局部标定区域 "
                f"({self.frame}: x=[{self.x_range_m[0]*1000:g}, {self.x_range_m[1]*1000:g}] mm, "
                f"y=[{self.y_range_m[0]*1000:g}, {self.y_range_m[1]*1000:g}] mm)，拒绝外推"
            )


@dataclass(frozen=True)
class RobotSpec:
    """Validated robot model, backend and calibration references (read-only)."""

    type: str
    backend: str
    model: Path | None = None
    arm: str | None = None
    joints_calibration: Path | None = None
    mapping_calibration: Path | None = None
    tcp_path: Path | None = None
    tcp_offset_mm: tuple[float, float, float] | None = None
    tcp_frame: str | None = None
    sha256: Mapping[str, str] = ()  # type: ignore[assignment]


@dataclass(frozen=True)
class CompensationSpec:
    """Local empirical contact compensation with explicit validity domain."""

    path: Path
    sha256: str
    valid_region: ValidRegion | None
    pose: str | None
    gripper_opening: str | None
    data: Mapping[str, Any]

    def check_point(self, point_m: Any) -> None:
        if self.valid_region is not None:
            self.valid_region.validate(point_m, label="compensation")


@dataclass(frozen=True)
class Camera:
    """Loaded camera intrinsics and static/dynamic mounting kind."""

    name: str
    frame: str
    width: int
    height: int
    matrix: np.ndarray
    distortion: np.ndarray
    mount_kind: str
    status: str = "candidate"
    allow_world_measurement: bool = True
    intrinsics_path: Path | None = None
    transform_path: Path | None = None


class Workstation:
    """Validated workstation frames, surfaces and cameras.

    ``frame_transform(destination, source)`` returns ``T_destination_source``
    in metres.  Pixel methods require an explicit surface height and reject
    points behind the camera or missing calibration links.
    """

    def __init__(
        self,
        *,
        root: Path,
        profile_path: Path,
        workstation_id: str,
        workspace_id: str,
        status: str,
        workspace_path: Path,
        frames: Mapping[str, str],
        surfaces: Mapping[str, Mapping[str, Any]],
        mounts: Mapping[str, Mapping[str, Any]],
        cameras: Mapping[str, Camera],
        adjacency: Mapping[str, Mapping[str, np.ndarray]],
        world_frame: str = "table",
        robot: RobotSpec | None = None,
        hardware_path: Path | None = None,
        compensation: CompensationSpec | None = None,
        valid_regions: Mapping[tuple[str, str], ValidRegion] | None = None,
    ):
        self.root = root
        self.profile_path = profile_path
        self.workstation_id = workstation_id
        self.workspace_id = workspace_id
        self.status = status
        self.workspace_path = workspace_path
        self.world_frame = world_frame
        self.robot = robot
        self.hardware_path = hardware_path
        self.compensation = compensation
        self.frames = dict(frames)
        self.surfaces = {name: dict(spec) for name, spec in surfaces.items()}
        self.mounts = {name: dict(spec) for name, spec in mounts.items()}
        self.cameras = dict(cameras)
        self._valid_regions = dict(valid_regions or {})
        self._adjacency = {
            frame: {neighbor: matrix.copy() for neighbor, matrix in neighbours.items()}
            for frame, neighbours in adjacency.items()
        }

    @property
    def surface_names(self) -> tuple[str, ...]:
        return tuple(self.surfaces)

    def surface_frame(self, surface: str) -> str:
        if surface not in self.surfaces:
            raise ValueError(
                f"未知表面: {surface}（可用: {', '.join(self.surfaces)}）"
            )
        return str(self.surfaces[surface]["frame"])

    def camera(self, name: str) -> Camera:
        if name not in self.cameras:
            raise ValueError(f"未知相机: {name}（可用: {', '.join(self.cameras)}）")
        return self.cameras[name]

    def _find_path(self, destination: str, source: str) -> list[tuple[str, str, np.ndarray]]:
        for name in (destination, source):
            if name not in self.frames:
                raise ValueError(f"未知坐标系: {name}（可用: {', '.join(self.frames)}）")
        if destination == source:
            return []
        parent: dict[str, tuple[str, np.ndarray] | None] = {source: None}
        queue = deque([source])
        while queue:
            current = queue.popleft()
            for neighbor, neighbor_T_current in self._adjacency.get(current, {}).items():
                if neighbor in parent:
                    continue
                parent[neighbor] = (current, neighbor_T_current)
                if neighbor == destination:
                    steps: list[tuple[str, str, np.ndarray]] = []
                    node = destination
                    while parent[node] is not None:
                        prev, mat = parent[node]  # type: ignore[misc]
                        steps.append((node, prev, mat))
                        node = prev
                    steps.reverse()
                    return steps
                queue.append(neighbor)
        connected = ", ".join(sorted(name for name in parent if name != source)) or "无"
        raise ValueError(
            f"缺少坐标变换: {destination} <- {source}；"
            f"从 {source} 可达: {connected}"
        )

    def frame_transform(self, destination: str, source: str) -> np.ndarray:
        """Return ``T_destination_source`` for two declared frame names."""
        result = np.eye(4)
        for _dst, _src, mat in self._find_path(destination, source):
            result = mat @ result
        return validate_transform(result)

    def check_valid_region(self, destination: str, source: str, point_m: Any) -> None:
        """Validate ``point_m`` (in ``source`` frame) against any local patch along the path."""
        p = np.asarray(point_m, dtype=float)
        for dst, src, mat in self._find_path(destination, source):
            region = self._valid_regions.get((dst, src))
            if region is not None and region.frame == src:
                region.validate(p, label=f"{dst} <- {src}")
            p = mat[:3, :3] @ p + mat[:3, 3]
            if region is not None and region.frame == dst:
                region.validate(p, label=f"{dst} <- {src}")

    def in_valid_region(self, destination: str, source: str, point_m: Any) -> bool:
        try:
            self.check_valid_region(destination, source, point_m)
            return True
        except ValueError:
            return False

    def _pixel_ray(self, camera: Camera, pixel: Any) -> np.ndarray:
        point = np.asarray(pixel, dtype=float)
        if point.shape != (2,) or not np.all(np.isfinite(point)):
            raise ValueError("像素必须是有限的 (u, v)")
        u, v = float(point[0]), float(point[1])
        if not (0.0 <= u < camera.width and 0.0 <= v < camera.height):
            raise ValueError(
                f"像素超出图像范围: ({u:g}, {v:g}) 不在 {camera.width}x{camera.height}"
            )
        x = (u - float(camera.matrix[0, 2])) / float(camera.matrix[0, 0])
        y = (v - float(camera.matrix[1, 2])) / float(camera.matrix[1, 1])
        xu, yu = _undistort_normalized(x, y, camera.distortion)
        return np.array([xu, yu, 1.0])

    def to_surface(
        self,
        pixel: Any,
        camera: str,
        surface: str,
        *,
        height_m: float,
    ) -> np.ndarray:
        """Intersect a raw pixel ray with ``surface`` at ``height_m`` above it.

        Returns ``[x, y, height_m]`` in the surface frame.  ``height_m`` is
        mandatory and must be non-negative; there is no implicit zero height.
        """
        cam = self.camera(camera)
        height = _finite_number(height_m, "height_m", minimum=0.0)
        frame = self.surface_frame(surface)
        ray = self._pixel_ray(cam, pixel)
        surface_T_camera = self.frame_transform(frame, cam.frame)
        origin = surface_T_camera[:3, 3]
        direction = surface_T_camera[:3, :3] @ ray
        if abs(float(direction[2])) <= 1e-12:
            raise ValueError("相机射线与目标表面平行，无法求交")
        distance = (height - float(origin[2])) / float(direction[2])
        if distance <= 0:
            raise ValueError("目标表面位于相机后方或射线不相交")
        return origin + distance * direction

    def to_world(
        self,
        pixel: Any,
        camera: str,
        surface: str,
        *,
        height_m: float,
        allow_outside_valid_region: bool = False,
    ) -> np.ndarray:
        """Return the surface intersection point in the workstation world frame."""
        cam = self.camera(camera)
        if not cam.allow_world_measurement:
            raise ValueError(
                f"相机 {cam.name} 当前状态为 {cam.status}，仅用于观察，未开放世界坐标测量"
            )
        frame = self.surface_frame(surface)
        point = self.to_surface(pixel, camera, surface, height_m=height_m)
        if not allow_outside_valid_region:
            self.check_valid_region(self.world_frame, frame, point)
        world_T_surface = self.frame_transform(self.world_frame, frame)
        return world_T_surface[:3, :3] @ point + world_T_surface[:3, 3]

    def to_pixel(
        self,
        point: Any,
        camera: str,
        *,
        frame: str | None = None,
    ) -> np.ndarray:
        """Project a 3D point in ``frame`` (default world) to a raw pixel."""
        cam = self.camera(camera)
        source = self.world_frame if frame is None else frame
        coordinates = np.asarray(point, dtype=float)
        if coordinates.shape != (3,) or not np.all(np.isfinite(coordinates)):
            raise ValueError("三维点必须是三个有限数值")
        camera_T_source = self.frame_transform(cam.frame, source)
        in_camera = camera_T_source[:3, :3] @ coordinates + camera_T_source[:3, 3]
        depth = float(in_camera[2])
        if depth <= 1e-12:
            raise ValueError("点在相机后方，无法投影")
        x, y = float(in_camera[0]) / depth, float(in_camera[1]) / depth
        xd, yd = _distort_normalized(x, y, cam.distortion)
        u = float(cam.matrix[0, 0]) * xd + float(cam.matrix[0, 2])
        v = float(cam.matrix[1, 1]) * yd + float(cam.matrix[1, 2])
        return np.array([u, v])


def _parse_range(value: Any, label: str) -> tuple[float, float]:
    vec = _vector(value, 2, label)
    lo, hi = float(vec[0]), float(vec[1])
    if lo > hi:
        raise ValueError(f"{label} 下界不能大于上界")
    return lo, hi


def _parse_valid_region(spec: Any, frames: Mapping[str, str], label: str) -> ValidRegion:
    if not isinstance(spec, dict):
        raise ValueError(f"{label} 必须是对象")
    frame = spec.get("frame")
    if frame not in frames:
        raise ValueError(f"{label}.frame 未在 frame_descriptions 中声明")
    x_key = "x_range" if "x_range" in spec else "x_range_m"
    y_key = "y_range" if "y_range" in spec else "y_range_m"
    z_key = "z_range" if "z_range" in spec else "z_range_m"
    x_range = _parse_range(spec.get(x_key), f"{label}.{x_key}")
    y_range = _parse_range(spec.get(y_key), f"{label}.{y_key}")
    z_range = _parse_range(spec[z_key], f"{label}.{z_key}") if z_key in spec and spec[z_key] is not None else None
    return ValidRegion(str(frame), x_range, y_range, z_range)


def _check_sha256(path: Path, expected: Any, label: str) -> str:
    actual = _sha256(path)
    if expected is not None:
        if not isinstance(expected, str) or actual != expected:
            raise ValueError(f"{label} 摘要不匹配")
    return actual


def _load_robot(root: Path, spec: Any, frames: Mapping[str, str]) -> RobotSpec:
    if not isinstance(spec, dict):
        raise ValueError("profile.robot 必须是表")
    robot_type = spec.get("type")
    backend = spec.get("backend", "scs215")
    if not isinstance(robot_type, str) or not robot_type:
        raise ValueError("profile.robot.type 必须是非空字符串")
    if not isinstance(backend, str) or not backend:
        raise ValueError("profile.robot.backend 必须是非空字符串")
    arm = spec.get("arm")
    if arm is not None and (not isinstance(arm, str) or not arm):
        raise ValueError("profile.robot.arm 必须是非空字符串")

    hashes: dict[str, str] = {}
    model_path: Path | None = None
    if "model" in spec and spec["model"] is not None:
        model_path = _resolve_file(root, spec["model"], "robot.model")
        hashes["model"] = _check_sha256(model_path, spec.get("model_sha256"), "robot.model")

    cal_raw = spec.get("calibration", {})
    if not isinstance(cal_raw, dict):
        raise ValueError("profile.robot.calibration 必须是表")

    joints_path: Path | None = None
    if "joints" in cal_raw and cal_raw["joints"] is not None:
        joints_path = _resolve_file(root, cal_raw["joints"], "robot.calibration.joints")
        hashes["joints"] = _check_sha256(joints_path, cal_raw.get("joints_sha256"), "robot.calibration.joints")

    mapping_path: Path | None = None
    mapping_data: dict[str, Any] | None = None
    if "mapping" in cal_raw and cal_raw["mapping"] is not None:
        mapping_path = _resolve_file(root, cal_raw["mapping"], "robot.calibration.mapping")
        hashes["mapping"] = _check_sha256(mapping_path, cal_raw.get("mapping_sha256"), "robot.calibration.mapping")
        mapping_data = _read_json(mapping_path, "robot.calibration.mapping")
        prov = mapping_data.get("provenance") if isinstance(mapping_data.get("provenance"), dict) else {}
        if model_path is not None and isinstance(prov.get("urdf_sha256"), str):
            if hashes["model"] != prov["urdf_sha256"]:
                raise ValueError("robot.calibration.mapping 的 urdf_sha256 与 robot.model 不匹配")
        if joints_path is not None and isinstance(prov.get("calibration_sha256"), str):
            if hashes["joints"] != prov["calibration_sha256"]:
                raise ValueError("robot.calibration.mapping 的 calibration_sha256 与 robot.calibration.joints 不匹配")

    tcp_path: Path | None = None
    tcp_offset_mm: tuple[float, float, float] | None = None
    tcp_frame: str | None = None
    if "tcp" in cal_raw and cal_raw["tcp"] is not None:
        tcp_path = _resolve_file(root, cal_raw["tcp"], "robot.calibration.tcp")
        hashes["tcp"] = _check_sha256(tcp_path, cal_raw.get("tcp_sha256"), "robot.calibration.tcp")
        tcp_data = _read_json(tcp_path, "robot.calibration.tcp")
        if tcp_data.get("schema_version") != 1:
            raise ValueError("robot.calibration.tcp schema_version 必须为 1")
        offset = _vector(tcp_data.get("offset_mm"), 3, "robot.calibration.tcp.offset_mm")
        parent = tcp_data.get("parent_frame", "gripper_frame_link")
        if parent not in frames:
            raise ValueError(f"robot.calibration.tcp.parent_frame 未在 frame_descriptions 中声明: {parent}")
        tcp_offset_mm = (float(offset[0]), float(offset[1]), float(offset[2]))
        tcp_frame = str(parent)
    elif mapping_data is not None and "fixed_finger_tip_mm" in mapping_data:
        offset = _vector(mapping_data["fixed_finger_tip_mm"], 3, "mapping.fixed_finger_tip_mm")
        tcp_offset_mm = (float(offset[0]), float(offset[1]), float(offset[2]))
        tcp_frame = str(mapping_data.get("tip_frame", "gripper_frame_link"))

    return RobotSpec(
        type=robot_type,
        backend=backend,
        model=model_path,
        arm=arm,
        joints_calibration=joints_path,
        mapping_calibration=mapping_path,
        tcp_path=tcp_path,
        tcp_offset_mm=tcp_offset_mm,
        tcp_frame=tcp_frame,
        sha256=hashes,
    )


def _load_compensation(root: Path, spec: Any, frames: Mapping[str, str]) -> CompensationSpec:
    if isinstance(spec, str):
        spec = {"file": spec}
    if not isinstance(spec, dict):
        raise ValueError("profile.compensation 必须是表或路径")
    path = _resolve_file(root, spec.get("file"), "compensation.file")
    digest = _check_sha256(path, spec.get("sha256"), "compensation.file")
    data = _read_json(path, "compensation")
    region: ValidRegion | None = None
    if "frame" in spec and ("x_range_m" in spec or "x_range" in spec):
        region = _parse_valid_region(spec, frames, "compensation")
    return CompensationSpec(
        path=path,
        sha256=digest,
        valid_region=region,
        pose=spec.get("pose") if isinstance(spec.get("pose"), str) else None,
        gripper_opening=spec.get("gripper_opening") if isinstance(spec.get("gripper_opening"), str) else None,
        data=data,
    )


def _parse_workspace(path: Path) -> dict[str, Any]:
    data = _read_json(path, "workspace")
    if data.get("schema_version") != WORKSPACE_SCHEMA_VERSION:
        raise ValueError("workspace schema_version 必须为 1")
    if data.get("units") != "m":
        raise ValueError("workspace units 必须为 m")
    if data.get("transform_convention") != "destination_T_source":
        raise ValueError("workspace transform_convention 必须为 destination_T_source")
    asset_id = data.get("asset_id")
    status = data.get("status")
    if not isinstance(asset_id, str) or not asset_id:
        raise ValueError("workspace 必须提供 asset_id")
    if not isinstance(status, str) or not status:
        raise ValueError("workspace 必须提供 status")
    frames_raw = data.get("frame_descriptions")
    if (not isinstance(frames_raw, dict) or not frames_raw
            or not all(isinstance(key, str) and isinstance(value, str)
                       for key, value in frames_raw.items())):
        raise ValueError("workspace.frame_descriptions 必须是坐标系到说明的映射")
    if "table" not in frames_raw:
        raise ValueError("workspace 必须声明 table 坐标系")
    frames = dict(frames_raw)

    surfaces_raw = data.get("surfaces")
    if not isinstance(surfaces_raw, dict) or not surfaces_raw:
        raise ValueError("workspace.surfaces 必须是非空对象")
    surfaces: dict[str, dict[str, Any]] = {}
    for name, spec in surfaces_raw.items():
        if not isinstance(name, str) or not name or not isinstance(spec, dict):
            raise ValueError("workspace.surfaces 条目必须是对象")
        frame = spec.get("frame")
        if frame not in frames:
            raise ValueError(f"surfaces.{name}.frame 未在 frame_descriptions 中声明")
        surfaces[name] = dict(spec)

    mounts_raw = data.get("mounts")
    if not isinstance(mounts_raw, dict) or not mounts_raw:
        raise ValueError("workspace.mounts 必须是非空对象")
    edges: list[tuple[str, str, np.ndarray]] = []
    mounts: dict[str, dict[str, Any]] = {}
    for mount_name, spec in mounts_raw.items():
        if not isinstance(mount_name, str) or not mount_name or not isinstance(spec, dict):
            raise ValueError("workspace.mounts 条目必须是对象")
        bottom = spec.get("base_bottom_frame")
        link = spec.get("base_link_frame")
        for label, frame in (("base_bottom_frame", bottom), ("base_link_frame", link)):
            if frame not in frames:
                raise ValueError(
                    f"mounts.{mount_name}.{label} 未在 frame_descriptions 中声明"
                )
        height = _finite_number(
            spec.get("base_bottom_above_table_m"),
            f"mounts.{mount_name}.base_bottom_above_table_m",
            minimum=0.0,
        )
        xy = _vector(spec.get("table_offset_xy_m", [0.0, 0.0]), 2,
                     f"mounts.{mount_name}.table_offset_xy_m")
        yaw = _finite_number(spec.get("table_yaw_rad", 0.0),
                             f"mounts.{mount_name}.table_yaw_rad")
        link_offset = _vector(spec.get("base_bottom_to_base_link_m", [0.0, 0.0, 0.0]), 3,
                              f"mounts.{mount_name}.base_bottom_to_base_link_m")
        link_rpy = _vector(spec.get("base_bottom_to_base_link_rpy_rad", [0.0, 0.0, 0.0]), 3,
                           f"mounts.{mount_name}.base_bottom_to_base_link_rpy_rad")
        edges.append((
            "table",
            bottom,
            make_transform([float(xy[0]), float(xy[1]), height], rpy_rad=[0.0, 0.0, yaw]),
        ))
        edges.append((
            bottom,
            link,
            make_transform(link_offset, rpy_rad=link_rpy),
        ))
        mounts[mount_name] = dict(spec)

    transforms_raw = data.get("transforms", [])
    if not isinstance(transforms_raw, list):
        raise ValueError("workspace.transforms 必须是数组")
    valid_regions: dict[tuple[str, str], ValidRegion] = {}
    for index, item in enumerate(transforms_raw):
        if not isinstance(item, dict):
            raise ValueError(f"workspace.transforms[{index}] 必须是对象")
        destination = item.get("destination")
        source = item.get("source")
        if destination not in frames or source not in frames:
            raise ValueError(
                f"workspace.transforms[{index}] 引用了未声明的坐标系"
            )
        edges.append((destination, source, validate_transform(item.get("transform"))))
        if "valid_region_m" in item and item["valid_region_m"] is not None:
            region = _parse_valid_region(
                item["valid_region_m"], frames, f"workspace.transforms[{index}].valid_region_m"
            )
            valid_regions[(str(destination), str(source))] = region
            valid_regions[(str(source), str(destination))] = region

    return {
        "asset_id": asset_id,
        "status": status,
        "frames": frames,
        "surfaces": surfaces,
        "mounts": mounts,
        "edges": edges,
        "valid_regions": valid_regions,
    }


def _load_camera(
    root: Path,
    name: str,
    spec: Any,
    frames: Mapping[str, str],
) -> tuple[Camera, tuple[str, str, np.ndarray]]:
    if not isinstance(name, str) or not name or not isinstance(spec, dict):
        raise ValueError("profile.cameras 条目必须是命名对象")
    frame = spec.get("frame")
    if frame not in frames:
        raise ValueError(f"cameras.{name}.frame 未在 frame_descriptions 中声明")
    intrinsics_path = _resolve_file(
        root, spec.get("intrinsics"), f"cameras.{name}.intrinsics"
    )
    if "intrinsics_sha256" in spec:
        expected = spec["intrinsics_sha256"]
        if not isinstance(expected, str) or _sha256(intrinsics_path) != expected:
            raise ValueError(f"cameras.{name}.intrinsics 摘要不匹配")
    size, matrix, distortion = load_intrinsics(intrinsics_path)
    _distortion_coefficients(distortion)

    has_extrinsics = "extrinsics" in spec
    has_hand_eye = "hand_eye" in spec
    if has_extrinsics == has_hand_eye:
        raise ValueError(
            f"cameras.{name} 必须且只能指定 extrinsics 或 hand_eye 之一"
        )
    key = "extrinsics" if has_extrinsics else "hand_eye"
    mount_kind = "fixed" if has_extrinsics else "gripper"
    transform_path = _resolve_file(root, spec.get(key), f"cameras.{name}.{key}")
    if f"{key}_sha256" in spec:
        expected = spec[f"{key}_sha256"]
        if not isinstance(expected, str) or _sha256(transform_path) != expected:
            raise ValueError(f"cameras.{name}.{key} 摘要不匹配")
    transform_data = _read_json(transform_path, f"cameras.{name}.{key}")
    if transform_data.get("schema_version") != 1:
        raise ValueError(f"cameras.{name}.{key} schema_version 必须为 1")
    if transform_data.get("units") != "m":
        raise ValueError(f"cameras.{name}.{key} units 必须为 m")
    if transform_data.get("transform_convention") != "destination_T_source":
        raise ValueError(
            f"cameras.{name}.{key} transform_convention 必须为 destination_T_source"
        )
    if transform_data.get("source_frame") != frame:
        raise ValueError(
            f"cameras.{name}.{key}.source_frame 必须等于 cameras.{name}.frame ({frame})"
        )
    destination = transform_data.get("destination_frame")
    if destination not in frames:
        raise ValueError(
            f"cameras.{name}.{key}.destination_frame 未在 frame_descriptions 中声明"
        )
    transform = validate_transform(transform_data.get("transform"))
    cam_status = str(transform_data.get("status", spec.get("status", "candidate")))
    allow_world = spec.get("allow_world_measurement")
    if allow_world is None:
        allow_world = not (mount_kind == "gripper" and cam_status != "active")
    else:
        allow_world = bool(allow_world)
    camera = Camera(
        name=name,
        frame=str(frame),
        width=int(size[0]),
        height=int(size[1]),
        matrix=matrix,
        distortion=distortion,
        mount_kind=mount_kind,
        status=cam_status,
        allow_world_measurement=allow_world,
        intrinsics_path=intrinsics_path,
        transform_path=transform_path,
    )
    return camera, (str(destination), str(frame), transform)


def load_workstation(profile_path=None, *, root=None) -> Workstation:
    """Load the active workstation profile without touching any hardware.

    With no ``profile_path``, merge ``configs/workstation.example.toml`` with
    ``configs/workstation.local.toml`` when the local file exists.
    """
    workspace_root = Path(root).resolve() if root is not None else ROOT.resolve()
    if profile_path is None:
        example = workspace_root / "configs/workstation.example.toml"
        local = workspace_root / "configs/workstation.local.toml"
        profile_path = local if local.is_file() else example
        if not profile_path.is_file():
            raise ValueError("缺少 configs/workstation.example.toml")
        data: dict[str, Any] = {}
        if example.is_file():
            with example.open("rb") as stream:
                data = tomllib.load(stream)
        if local.is_file():
            with local.open("rb") as stream:
                data = _merge(data, tomllib.load(stream))
    else:
        profile = Path(profile_path)
        if not profile.is_absolute():
            profile = workspace_root / profile
        profile = profile.resolve()
        if not profile.is_file():
            raise ValueError(f"workstation profile 不存在: {profile_path}")
        profile_path = profile
        with profile_path.open("rb") as stream:
            data = tomllib.load(stream)

    if data.get("schema_version") != PROFILE_SCHEMA_VERSION:
        raise ValueError("profile schema_version 必须为 1")
    workspace_entry = data.get("workspace")
    workspace_table = workspace_entry if isinstance(workspace_entry, dict) else {}
    workspace_ref = workspace_table.get("file") if workspace_table else workspace_entry
    workspace_path = _resolve_file(
        workspace_root, workspace_ref, "profile.workspace"
    )
    if "workspace_sha256" in data:
        _check_sha256(workspace_path, data["workspace_sha256"], "profile.workspace")
    workspace = _parse_workspace(workspace_path)
    frames = workspace["frames"]
    edges = list(workspace["edges"])

    hardware_path: Path | None = None
    if "hardware" in data and data["hardware"] is not None:
        hardware_path = _resolve_file(workspace_root, data["hardware"], "profile.hardware")

    robot_spec: RobotSpec | None = None
    if "robot" in data and data["robot"] is not None:
        robot_spec = _load_robot(workspace_root, data["robot"], frames)

    comp_raw = data.get("compensation") or workspace_table.get("compensation")
    compensation: CompensationSpec | None = None
    if comp_raw is not None:
        compensation = _load_compensation(workspace_root, comp_raw, frames)

    cameras: dict[str, Camera] = {}
    cameras_raw = data.get("cameras", {})
    if not isinstance(cameras_raw, dict):
        raise ValueError("profile.cameras 必须是表")
    for name, spec in cameras_raw.items():
        camera, edge = _load_camera(workspace_root, name, spec, frames)
        cameras[name] = camera
        edges.append(edge)

    adjacency: dict[str, dict[str, np.ndarray]] = {frame: {} for frame in frames}
    for destination, source, transform in edges:
        if destination not in frames or source not in frames:
            raise ValueError(f"坐标系变换引用了未声明帧: {destination} <- {source}")
        matrix = validate_transform(transform)
        if (destination in adjacency[source]
                and not np.allclose(adjacency[source][destination], matrix, atol=1e-9)):
            raise ValueError(f"坐标系变换重复且不一致: {destination} <- {source}")
        # adjacency[current][neighbor] is neighbor_T_current.
        adjacency[source][destination] = matrix
        adjacency[destination][source] = invert(matrix)

    workstation_id = data.get("workstation_id") or workspace["asset_id"]
    if not isinstance(workstation_id, str) or not workstation_id:
        raise ValueError("workstation_id 必须是非空字符串")
    return Workstation(
        root=workspace_root,
        profile_path=profile_path,
        workstation_id=workstation_id,
        workspace_id=workspace["asset_id"],
        status=workspace["status"],
        workspace_path=workspace_path,
        frames=frames,
        surfaces=workspace["surfaces"],
        mounts=workspace["mounts"],
        cameras=cameras,
        adjacency=adjacency,
        robot=robot_spec,
        hardware_path=hardware_path,
        compensation=compensation,
        valid_regions=workspace["valid_regions"],
    )
