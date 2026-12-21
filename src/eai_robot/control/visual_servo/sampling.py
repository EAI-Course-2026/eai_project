from __future__ import annotations
from eai_robot.config import ROOT
import time
from pathlib import Path
import cv2
import numpy as np
from eai_robot.perception.detection.ball import BallDetection, BlackBallDetector
from eai_robot.perception.detection.aruco import ArucoMarkerDetector


class ArucoCenterDetector:
    """Adapt marker center/area to the existing empirical center-servo loop."""
    def __init__(self, marker_id=0, dictionary="DICT_4X4_50"):
        self.detector = ArucoMarkerDetector(marker_id=marker_id, dictionary=dictionary)
        self.dictionary, self.marker_id = dictionary, marker_id
        self.last_marker_id = None

    def detect(self, frame_rgb):
        marker = self.detector.detect(frame_rgb)
        self.last_marker_id = None if marker is None else marker.marker_id
        mask = np.zeros(frame_rgb.shape[:2], dtype=np.uint8)
        if marker is None:
            return None, mask
        polygon = marker.corners_px.astype(np.float32)
        area = abs(float(cv2.contourArea(polygon)))
        center = marker.center_px
        cv2.fillConvexPoly(mask, np.rint(polygon).astype(np.int32), 255)
        return BallDetection(float(center[0]), float(center[1]),
                             float(np.sqrt(area / np.pi)), area, 1., 1.), mask


class StopRequestedError(RuntimeError):
    """Raised between motor waypoints so the outer safety cleanup runs."""


def save_png(path: Path, image: np.ndarray) -> None:
    """Save a PNG through a Unicode-safe path on Windows."""
    ok, encoded = cv2.imencode(".png", image)
    if not ok:
        raise RuntimeError(f"OpenCV 无法编码诊断图：{path}")
    try:
        path.write_bytes(encoded.tobytes())
    except OSError as exc:
        raise RuntimeError(f"无法保存诊断图：{path}: {exc}") from exc


def median_detection(
    runtime,
    detector: BlackBallDetector,
    sample_count: int,
    timeout_s: float | None = None,
) -> BallDetection:
    detections: list[BallDetection] = []
    last_frame: np.ndarray | None = None
    last_mask: np.ndarray | None = None
    if timeout_s is None:
        timeout_s = runtime.args.detection_timeout_s
    deadline = time.monotonic() + timeout_s
    while len(detections) < sample_count and time.monotonic() < deadline:
        last_frame = runtime.read_frame()
        detection, last_mask = detector.detect(last_frame)
        if detection is not None:
            detections.append(detection)
    if len(detections) < sample_count:
        debug_dir = ROOT / "local_artifacts" / "experiments" / "vision_debug"
        debug_dir.mkdir(parents=True, exist_ok=True)
        frame_path = debug_dir / "last_detection_failure.png"
        mask_path = debug_dir / "last_detection_mask.png"
        saved_paths: list[Path] = []
        if last_frame is not None:
            save_png(frame_path, cv2.cvtColor(last_frame, cv2.COLOR_RGB2BGR))
            saved_paths.append(frame_path)
        if last_mask is not None:
            save_png(mask_path, last_mask)
            saved_paths.append(mask_path)
        saved_text = " 和 ".join(str(path) for path in saved_paths)
        raise RuntimeError(
            f"无法稳定检测目标（{len(detections)}/{sample_count} 帧）；"
            f"诊断图已保存到 {saved_text}"
        )
    values = np.median(
        np.asarray([[item.center_x, item.center_y, item.radius] for item in detections]),
        axis=0,
    )
    return BallDetection(
        center_x=float(values[0]),
        center_y=float(values[1]),
        radius=float(values[2]),
        area=float(np.median([item.area for item in detections])),
        circularity=float(np.median([item.circularity for item in detections])),
        confidence=float(np.median([item.confidence for item in detections])),
    )
