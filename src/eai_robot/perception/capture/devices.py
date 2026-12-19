"""Camera enumeration and OpenCV capture probing.

On macOS the list mirrors OpenCV's AVFoundation backend, including muxed
devices and its unique-ID ordering. ffmpeg's listing uses different indices.

Names are the selection key because indices shift when a camera is plugged,
unplugged or handed over to another app, and a silent index fallback opens the
wrong lens.
"""

from __future__ import annotations

import re
import subprocess
import sys
import time

import cv2

DEVICE_LIST_TIMEOUT_S = 8.0
DEVICE_LIST_COMMAND = (
    "ffmpeg", "-hide_banner", "-f", "avfoundation", "-list_devices", "true", "-i", "",
)
# Match OpenCV 4.13.0's CvCaptureCAM::startCaptureDevice in cap_avfoundation_mac.mm.
AVFOUNDATION_LISTING = """
import AVFoundation
let devices = AVCaptureDevice.devices(for: .video) + AVCaptureDevice.devices(for: .muxed)
let ordered = devices.sorted {
    ($0.uniqueID as NSString).compare($1.uniqueID) == .orderedAscending
}
for (i, d) in ordered.enumerated() {
    print("\\(i)\\t\\(d.localizedName)\\t\\(d.uniqueID)")
}
"""
AVFOUNDATION_LIST_COMMAND = ("swift", "-")
# OpenCV writes this on the C++ stderr stream when macOS denies TCC access.
PERMISSION_WARNING = re.compile(r"not authorized to capture video", re.I)
# OpenCV writes this when the index is past the end of its own device array.
OUT_OF_RANGE_WARNING = re.compile(r"out device of bound \(0-(\d+)\):\s*(-?\d+)", re.I)
# Built-in, Continuity and virtual lenses are ranked after external USB cameras,
# so an unqualified run lands on the wrist camera instead of the laptop lid.
INTERNAL_HINTS = ("macbook", "facetime", "built-in", "builtin", "continuity",
                  "iphone", "内置", "虚拟")


class CameraUnavailable(RuntimeError):
    """The camera could not be enumerated, resolved or opened."""


def parse_device_list(text: str) -> list[dict]:
    """Parse ffmpeg's AVFoundation listing into [{index, name}].

    Screen capture is dropped: it is not a camera and cannot be opened as one.
    """
    devices: list[dict] = []
    in_video = False
    for line in text.splitlines():
        if "AVFoundation video devices" in line:
            in_video = True
            continue
        if "AVFoundation audio devices" in line:
            break
        match = re.search(r"\[(\d+)\]\s+(.+?)\s*$", line)
        if in_video and match:
            name = match.group(2).strip()
            if name.lower().startswith("capture screen"):
                continue
            devices.append({"index": int(match.group(1)), "name": name})
    return devices


def parse_avfoundation_listing(text: str) -> list[dict]:
    """Parse the Swift listing into [{index, name}] in OpenCV's device order."""
    devices: list[dict] = []
    for line in text.splitlines():
        fields = line.split("\t")
        if len(fields) == 3 and fields[0].isdigit():
            devices.append({"index": int(fields[0]), "name": fields[1]})
    return devices


def list_devices(timeout: float = DEVICE_LIST_TIMEOUT_S) -> list[dict]:
    """Enumerate the cameras OpenCV can open, in OpenCV's order; never captures a frame.

    macOS asks AVFoundation directly: ffmpeg's table lists devices OpenCV
    cannot open and is not in OpenCV's order.
    """
    if sys.platform == "darwin":
        try:
            result = subprocess.run(
                list(AVFOUNDATION_LIST_COMMAND), input=AVFOUNDATION_LISTING,
                capture_output=True, text=True, timeout=timeout,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise CameraUnavailable(f"无法用 Swift 列出 AVFoundation 相机：{exc}") from exc
        if result.returncode != 0:
            detail = (result.stderr or result.stdout or "").strip()
            raise CameraUnavailable(f"Swift 无法列出 AVFoundation 相机：{detail}")
        return parse_avfoundation_listing(result.stdout)
    try:
        result = subprocess.run(list(DEVICE_LIST_COMMAND), capture_output=True,
                                text=True, timeout=timeout)
    except (FileNotFoundError, subprocess.TimeoutExpired) as exc:
        raise CameraUnavailable(f"无法列出相机设备：{exc}") from exc
    return parse_device_list(f"{result.stderr or ''}\n{result.stdout or ''}")


def resolve_device(name: str, devices: list[dict] | None = None) -> dict:
    """Map a device name to its index; refuse instead of guessing."""
    devices = list_devices() if devices is None else devices
    match = next((device for device in devices if device["name"] == name), None)
    if match is None:
        available = "、".join(device["name"] for device in devices) or "无"
        raise CameraUnavailable(f"找不到相机「{name}」；当前可用：{available}")
    return match


def is_internal(device: dict) -> bool:
    """True when the name looks like a built-in, Continuity or virtual lens."""
    lowered = device["name"].lower()
    return any(hint in lowered for hint in INTERNAL_HINTS)


def default_device(devices: list[dict]) -> dict | None:
    """Prefer the first external camera; fall back to the first device."""
    if not devices:
        return None
    return next((device for device in devices if not is_internal(device)), devices[0])


def open_capture(index: int):
    """Open one index with the platform backend that the names come from."""
    if sys.platform == "darwin":
        return cv2.VideoCapture(index, cv2.CAP_AVFOUNDATION)
    return cv2.VideoCapture(index)


def applied_size(capture, width: int, height: int) -> tuple[int, int]:
    """Request a size and report the one the driver actually chose."""
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    return (int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)) or width,
            int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)) or height)


def probe_device(index: int, frames: int = 30, width: int = 640, height: int = 480,
                 capture_factory=None) -> dict:
    """Open one index, read frames, and report what actually happened.

    The report separates the three failures that look identical in the UI: the
    device would not open, it opened but produced nothing, or it worked.
    """
    factory = capture_factory or open_capture
    report = {"index": index, "opened": False, "read": 0, "width": 0, "height": 0,
              "fps": 0.0, "error": None}
    capture = factory(index)
    try:
        if capture is None or not capture.isOpened():
            report["error"] = "无法打开设备"
            return report
        report["opened"] = True
        report["width"], report["height"] = applied_size(capture, width, height)
        started = time.monotonic()
        for _ in range(max(1, frames)):
            ok, frame = capture.read()
            if ok and frame is not None:
                report["read"] += 1
        elapsed = time.monotonic() - started
        report["fps"] = round(report["read"] / elapsed, 1) if elapsed > 0 else 0.0
        if not report["read"]:
            report["error"] = "打开成功但读不到帧（通常是被其他进程占用）"
    finally:
        capture.release()
    return report


def grab_frame(index: int, width: int = 640, height: int = 480, warmup: int = 8,
               capture_factory=None) -> tuple[object, str | None]:
    """Return one decoded BGR frame, or (None, reason).

    Webcams return dark or torn frames for the first few reads while exposure
    settles, so the last warmup frame is the one kept.
    """
    factory = capture_factory or open_capture
    capture = factory(index)
    frame = None
    try:
        if capture is None or not capture.isOpened():
            return None, "无法打开设备"
        applied_size(capture, width, height)
        for _ in range(max(1, warmup)):
            ok, candidate = capture.read()
            if ok and candidate is not None:
                frame = candidate
    finally:
        capture.release()
    if frame is None:
        return None, "打开成功但读不到帧（通常是被其他进程占用）"
    return frame, None


def permission_denied(text: str) -> bool:
    """True when OpenCV reported the macOS TCC denial in the captured stderr."""
    return bool(PERMISSION_WARNING.search(text or ""))


def out_of_range(text: str) -> tuple[int, int] | None:
    """Return (highest_index, requested_index) when OpenCV rejected the index.

    OpenCV reports the top of its own device array, so a requested index above
    it came from a different or stale listing, not from a camera fault.
    """
    match = OUT_OF_RANGE_WARNING.search(text or "")
    return (int(match.group(1)), int(match.group(2))) if match else None
