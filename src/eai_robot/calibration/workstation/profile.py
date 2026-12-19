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
class Camera:
    """Loaded camera intrinsics and static/dynamic mounting kind."""

    name: str
    frame: str
    width: int
    height: int
    matrix: np.ndarray
    distortion: np.ndarray
    mount_kind: str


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
    ):
        self.root = root
        self.profile_path = profile_path
        self.workstation_id = workstation_id
        self.workspace_id = workspace_id
        self.status = status
        self.workspace_path = workspace_path
        self.world_frame = world_frame
        self.frames = dict(frames)
        self.surfaces = {name: dict(spec) for name, spec in surfaces.items()}
        self.mounts = {name: dict(spec) for name, spec in mounts.items()}
        self.cameras = dict(cameras)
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

    def frame_transform(self, destination: str, source: str) -> np.ndarray:
        """Return ``T_destination_source`` for two declared frame names."""
        for name in (destination, source):
            if name not in self.frames:
                raise ValueError(f"未知坐标系: {name}（可用: {', '.join(self.frames)}）")
        if destination == source:
            return np.eye(4)
        seen: dict[str, np.ndarray] = {source: np.eye(4)}
        queue = deque([source])
        while queue:
            current = queue.popleft()
            for neighbor, neighbor_T_current in self._adjacency.get(current, {}).items():
                if neighbor in seen:
                    continue
                seen[neighbor] = neighbor_T_current @ seen[current]
                if neighbor == destination:
                    return validate_transform(seen[neighbor])
                queue.append(neighbor)
        connected = ", ".join(sorted(name for name in seen if name != source)) or "无"
        raise ValueError(
            f"缺少坐标变换: {destination} <- {source}；"
            f"从 {source} 可达: {connected}"
        )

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
    ) -> np.ndarray:
        """Return the surface intersection point in the workstation world frame."""
        frame = self.surface_frame(surface)
        point = self.to_surface(pixel, camera, surface, height_m=height_m)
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

    return {
        "asset_id": asset_id,
        "status": status,
        "frames": frames,
        "surfaces": surfaces,
        "mounts": mounts,
        "edges": edges,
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
    camera = Camera(
        name=name,
        frame=str(frame),
        width=int(size[0]),
        height=int(size[1]),
        matrix=matrix,
        distortion=distortion,
        mount_kind=mount_kind,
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
    workspace_path = _resolve_file(
        workspace_root, data.get("workspace"), "profile.workspace"
    )
    workspace = _parse_workspace(workspace_path)
    frames = workspace["frames"]
    edges = list(workspace["edges"])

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
    )
