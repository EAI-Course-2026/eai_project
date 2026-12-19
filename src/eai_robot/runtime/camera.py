"""OpenCV camera preview streamed to the local workbench as MJPEG.

One capture session owns the device at a time. Modes only change the overlay;
the device is opened once per start and released on stop. Nothing here opens a
serial port, enables torque or moves the arm.
"""

from __future__ import annotations

import sys
import threading
import time

import cv2
import numpy as np

from eai_robot.perception.capture.devices import (
    CameraUnavailable, list_devices, open_capture, parse_device_list, resolve_device,
)
from eai_robot.perception.capture.diagnosis import SETTINGS_PATH
from eai_robot.perception.capture.orientation import (
    MIRRORS, ROTATIONS, apply_orientation, describe, normalize_mirror, normalize_rotation,
)

MODES = ("raw", "aruco")
MAX_INDEX = 8
MIN_DIMENSION = 160
MAX_DIMENSION = 1920
JPEG_QUALITY = 80
MAX_CONSECUTIVE_FAILURES = 10


class CameraBusy(RuntimeError):
    """A capture session is already running."""


def _validate(index, mode, width, height):
    if index is None:
        raise ValueError("未选择相机设备")
    if type(index) is not int or not 0 <= index <= MAX_INDEX:
        raise ValueError(f"相机序号需为 0–{MAX_INDEX} 的整数")
    if mode not in MODES:
        raise ValueError(f"未知的相机模式：{mode}")
    for name, value in (("宽", width), ("高", height)):
        if type(value) is not int or not MIN_DIMENSION <= value <= MAX_DIMENSION:
            raise ValueError(f"{name}度需为 {MIN_DIMENSION}–{MAX_DIMENSION} 的整数")
    return index, mode, width, height


class ArucoOverlay:
    """Draw every detected ArUco marker. Preview only; no pose estimate."""

    def __init__(self, dictionary: str = "DICT_4X4_50") -> None:
        if not hasattr(cv2, "aruco"):
            raise CameraUnavailable("当前 OpenCV 不含 aruco 模块")
        preset = getattr(cv2.aruco, dictionary, None)
        if preset is None:
            raise ValueError(f"未知的 ArUco 字典：{dictionary}")
        self.dictionary_name = dictionary
        self._detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(preset), cv2.aruco.DetectorParameters()
        )

    def draw(self, frame_bgr: np.ndarray) -> tuple[np.ndarray, list[int]]:
        corners, ids, _ = self._detector.detectMarkers(
            cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        )
        if ids is None or not len(ids):
            return frame_bgr, []
        cv2.aruco.drawDetectedMarkers(frame_bgr, corners, ids)
        found = [int(value) for value in np.asarray(ids).reshape(-1)]
        for corner, marker_id in zip(corners, found):
            x, y = np.asarray(corner).reshape(4, 2).mean(axis=0)
            cv2.putText(
                frame_bgr, f"ID {marker_id}", (int(x) - 22, int(y) - 12),
                cv2.FONT_HERSHEY_SIMPLEX, .6, (54, 106, 229), 2, cv2.LINE_AA,
            )
        return frame_bgr, found


class CameraService:
    """Threaded capture with a latest-frame buffer and a stop/start lifecycle."""

    def __init__(self, capture_factory=None, overlay_factory=None, device_resolver=None) -> None:
        self._capture_factory = capture_factory or open_capture
        self._overlay_factory = overlay_factory or ArucoOverlay
        self._device_resolver = device_resolver or list_devices
        self._condition = threading.Condition()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._jpeg: bytes | None = None
        self._stamp: float | None = None
        self._generation = 0
        self._frames = 0
        self._fps = 0.0
        self._markers: list[int] = []
        self._error: str | None = None
        self._index: int | None = None
        self._name: str | None = None
        self._mode: str | None = None
        self._width = 0
        self._height = 0
        self._rotation = 0
        self._mirror = "none"

    def devices(self) -> list[dict]:
        return self._device_resolver()

    def snapshot(self) -> dict:
        with self._condition:
            running = self._thread is not None and self._thread.is_alive()
            return {
                "running": running,
                "index": self._index,
                "name": self._name,
                "mode": self._mode,
                "width": self._width,
                "height": self._height,
                "frame_width": self._height if self._rotation in (90, 270) else self._width,
                "frame_height": self._width if self._rotation in (90, 270) else self._height,
                "fps": round(self._fps, 1),
                "frames": self._frames,
                "markers": list(self._markers),
                "frame_age_s": None if self._stamp is None else round(time.monotonic() - self._stamp, 3),
                "error": self._error,
                "modes": list(MODES),
                "rotation": self._rotation,
                "mirror": self._mirror,
                "orientation": describe(self._rotation, self._mirror),
                "rotations": list(ROTATIONS),
                "mirrors": list(MIRRORS),
            }

    def set_orientation(self, rotation=None, mirror=None) -> dict:
        """Turn the picture without reopening the device; applies to the next frame."""
        if rotation is None and mirror is None:
            raise ValueError("未指定旋转或镜像")
        with self._condition:
            self._rotation = self._rotation if rotation is None else normalize_rotation(rotation)
            self._mirror = self._mirror if mirror is None else normalize_mirror(mirror)
            self._condition.notify_all()
            return self.snapshot()

    def start(self, index=None, mode: str = "raw", width: int = 640, height: int = 480,
              name: str | None = None, rotation=None, mirror=None) -> dict:
        if rotation is not None or mirror is not None:
            self.set_orientation(rotation, mirror)
        if name is not None:
            index = resolve_device(name, self._device_resolver())["index"]
        index, mode, width, height = _validate(index, mode, width, height)
        with self._condition:
            if self._thread is not None and self._thread.is_alive():
                raise CameraBusy("相机已在运行；先停止再切换")
            self._thread = None
            self._stop = threading.Event()
            self._jpeg = None
            self._stamp = None
            self._frames = 0
            self._fps = 0.0
            self._markers = []
            self._error = None
            self._index, self._mode = index, mode
            self._name = name
            self._width, self._height = width, height
            self._thread = threading.Thread(
                target=self._run, args=(index, mode, width, height),
                name="desk-camera", daemon=True,
            )
            self._thread.start()
            self._condition.notify_all()
            return self.snapshot()

    def stop(self, timeout: float = 3.0) -> dict:
        thread = self._thread
        with self._condition:
            self._stop.set()
            self._condition.notify_all()
        if thread is not None and thread.is_alive():
            thread.join(timeout)
        with self._condition:
            if thread is not None and thread.is_alive():
                raise CameraBusy("相机线程未在超时内退出")
            self._thread = None
            self._jpeg = None
            self._stamp = None
            self._generation += 1
            self._condition.notify_all()
            return self.snapshot()

    def latest_frame(self):
        """Return one consistent publication without waiting for another frame."""
        with self._condition:
            if self._error or self._jpeg is None or self._stop.is_set():
                return None
            return self._jpeg, self._generation, self._stamp

    def wait_frame(self, after: int, timeout: float = 1.0) -> tuple[bytes | None, int]:
        """Return the newest JPEG newer than `after`, or (None, generation)."""
        deadline = time.monotonic() + timeout
        with self._condition:
            while True:
                if self._generation > after and self._jpeg is not None:
                    return self._jpeg, self._generation
                if self._error is not None or self._thread is None:
                    return None, self._generation
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None, self._generation
                self._condition.wait(min(remaining, .5))

    def _run(self, index: int, mode: str, width: int, height: int) -> None:
        capture = None
        try:
            overlay = self._overlay_factory() if mode == "aruco" else None
            capture = self._capture_factory(index)
            if capture is None or not capture.isOpened():
                hint = (f'；macOS 未授权该进程访问相机，在“{SETTINGS_PATH}”里允许终端或编辑器'
                        if sys.platform == 'darwin' else '')
                raise CameraUnavailable(f"无法打开相机 {self._name or f'序号 {index}'}{hint}")
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            with self._condition:
                self._width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)) or width
                self._height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)) or height
                self._condition.notify_all()
            previous = time.monotonic()
            failures = 0
            while not self._stop.is_set():
                ok, frame = capture.read()
                if not ok or frame is None:
                    failures += 1
                    if failures >= MAX_CONSECUTIVE_FAILURES:
                        raise CameraUnavailable("相机连续读帧失败")
                    time.sleep(.02)
                    continue
                failures = 0
                frame = apply_orientation(frame, self._rotation, self._mirror)
                markers: list[int] = []
                if overlay is not None:
                    frame, markers = overlay.draw(frame)
                encoded, buffer = cv2.imencode(
                    ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]
                )
                if not encoded:
                    raise CameraUnavailable("JPEG 编码失败")
                now = time.monotonic()
                interval = now - previous
                previous = now
                with self._condition:
                    self._jpeg = buffer.tobytes()
                    self._stamp = now
                    self._generation += 1
                    self._frames += 1
                    self._markers = markers
                    if interval > 0:
                        instant = 1 / interval
                        self._fps = instant if not self._fps else self._fps * .8 + instant * .2
                    self._condition.notify_all()
        except BaseException as exc:  # surfaced through snapshot, never swallowed
            with self._condition:
                self._error = str(exc) or type(exc).__name__
                self._condition.notify_all()
        finally:
            if capture is not None:
                capture.release()
            with self._condition:
                self._condition.notify_all()
