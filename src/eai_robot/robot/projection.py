"""Conversions between displayed pixels and calibrated base coordinates."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Point:
    xyz_mm: tuple[float, float, float]
    frame: str
    source: str
    workspace_id: str
    camera: str
    frame_id: tuple[str, int] | None


def _view(station, observation, camera):
    if observation is None:
        return station.camera(camera or "top"), 0
    if camera is not None and camera != observation.role:
        raise ValueError("camera does not match source frame")
    cam = station.camera(observation.role)
    angle = observation.rotation_deg % 360
    if angle not in (0, 90, 180, 270):
        raise ValueError("unsupported frame rotation")
    size = (cam.width, cam.height)
    if (observation.width, observation.height) != (size[::-1] if angle % 180 else size):
        raise ValueError("calibration and source frame dimensions differ")
    return cam, angle


def _rotate(pixel, width, height, angle):
    u, v = pixel
    for _ in range(int(angle % 360) // 90):
        u, v = height - 1 - v, u
        width, height = height, width
    return float(u), float(v)


def unproject(station, pixel, *, camera=None, observation=None, surface="mat",
              plane_height_mm=None, depth_mm=None, frame="base_B",
              allow_outside_valid_region=False):
    cam, angle = _view(station, observation, camera)
    if not cam.allow_world_measurement and frame != cam.frame:
        raise ValueError(
            f"相机 {cam.name} 当前为 {cam.status}，仅用于观察，未开放 {frame} 坐标测量"
        )
    raw = _rotate(pixel, observation.width, observation.height, -angle) if observation else pixel
    if depth_mm is not None:
        if plane_height_mm is not None or not math.isfinite(depth_mm) or depth_mm <= 0:
            raise ValueError("provide either positive optical depth or a plane height")
        # The calibrated ray has camera Z = 1, not unit Euclidean length.
        local = station._pixel_ray(cam, raw) * (depth_mm / 1000)
        origin = cam.frame
        source = "depth"
    else:
        height = 0 if plane_height_mm is None else plane_height_mm
        local = station.to_surface(raw, cam.name, surface, height_m=height / 1000)
        origin = station.surface_frame(surface)
        source = f"{surface}+{height:g}mm"
    if not allow_outside_valid_region:
        station.check_valid_region(frame, origin, local)
    transform = station.frame_transform(frame, origin)
    xyz = (transform[:3, :3] @ local + transform[:3, 3]) * 1000
    return Point(tuple(map(float, xyz)), frame, source, station.workspace_id, cam.name,
                 (observation.run, observation.sequence) if observation else None)


def project(station, point, *, camera=None, observation=None, frame=None):
    import numpy as np
    if isinstance(point, Point):
        if point.workspace_id != station.workspace_id or frame not in (None, point.frame):
            raise ValueError("point belongs to another workspace or frame")
        frame, point = point.frame, point.xyz_mm
    cam, angle = _view(station, observation, camera)
    raw = station.to_pixel(np.asarray(point, dtype=float) / 1000, cam.name, frame=frame or "base_B")
    return _rotate(raw, cam.width, cam.height, angle)
