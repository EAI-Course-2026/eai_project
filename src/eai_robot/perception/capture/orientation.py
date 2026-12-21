"""Rotate and mirror a captured frame without touching the camera.

A wrist camera is bolted to the arm at whatever angle the mount allows, so the
picture is right-side up only by luck. Fixing that in software keeps one mount
usable and keeps the preview readable without recalibrating the rig.
"""

from __future__ import annotations

import cv2

ROTATIONS = (0, 90, 180, 270)
MIRRORS = ("none", "horizontal", "vertical")

_ROTATE = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180,
           270: cv2.ROTATE_90_COUNTERCLOCKWISE}
_FLIP = {"horizontal": 1, "vertical": 0}


def normalize_rotation(value) -> int:
    """Accept any multiple of 90 in [-360, 360) and fold it into 0/90/180/270."""
    if type(value) is not int or value % 90 or not -360 <= value < 360:
        raise ValueError(f"旋转角度需为 0/90/180/270，收到 {value!r}")
    return value % 360


def normalize_mirror(value) -> str:
    if value not in MIRRORS:
        raise ValueError(f"未知的镜像方式：{value!r}；可选 {'/'.join(MIRRORS)}")
    return value


def describe(rotation: int = 0, mirror: str = "none") -> str:
    label = {0: "0°", 90: "顺时针 90°", 180: "180°", 270: "逆时针 90°"}[normalize_rotation(rotation)]
    return label if mirror == "none" else f"{label} · 镜像 {'左右' if mirror == 'horizontal' else '上下'}"


def apply_orientation(frame, rotation: int = 0, mirror: str = "none"):
    """Rotate first, then mirror, so the two controls stay independent."""
    rotation = normalize_rotation(rotation)
    mirror = normalize_mirror(mirror)
    if rotation:
        frame = cv2.rotate(frame, _ROTATE[rotation])
    if mirror != "none":
        frame = cv2.flip(frame, _FLIP[mirror])
    return frame
