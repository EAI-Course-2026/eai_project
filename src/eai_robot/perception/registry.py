"""Detector/segmenter registry separating local OpenCV callables from HTTP model services."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

from eai_robot.perception.contracts import ObjectDetector
from eai_robot.perception.spec import ModelSpec
from eai_robot.perception.tracking.base import TrackerUnavailable

DetectorFactory = Callable[[ModelSpec], ObjectDetector]


@dataclass(frozen=True)
class DetectorEntry:
    """A candidate perception backend: deployment mode, install/endpoint guidance, and evidence."""

    name: str
    install: str
    summary: str
    evidence: str               # mask | keypoints | box
    latency_s: float
    needs_weights: bool
    tasks: tuple[str, ...] = ()
    deployment: str = "local"   # local | http

    def describe(self) -> dict[str, object]:
        return {
            "name": self.name,
            "deployment": self.deployment,
            "implemented": is_registered(self.name),
            "install": self.install,
            "summary": self.summary,
            "evidence": self.evidence,
            "latency_budget_s": self.latency_s,
            "needs_weights": self.needs_weights,
            "tasks": list(self.tasks),
        }


CATALOGUE: tuple[DetectorEntry, ...] = (
    DetectorEntry(
        name="dark-blob",
        install="nothing -- NumPy and OpenCV only",
        summary="threshold + contour compactness; the existing black-ball path",
        evidence="mask", latency_s=0.03, needs_weights=False,
        tasks=("generic object",), deployment="local"),
    DetectorEntry(
        name="color-blob",
        install="nothing -- NumPy and OpenCV only",
        summary="HSV color + contour baseline for tabletop objects (blue cube, white box, etc.)",
        evidence="mask", latency_s=0.03, needs_weights=False,
        tasks=("generic object", "tabletop"), deployment="local"),
    DetectorEntry(
        name="aruco",
        install="nothing -- NumPy and OpenCV contrib only",
        summary="ArUco fiducial marker detector returning corners as keypoints",
        evidence="keypoints", latency_s=0.02, needs_weights=False,
        tasks=("fiducial",), deployment="local"),
    DetectorEntry(
        name="mediapipe-hands",
        install='uv pip install "mediapipe>=0.10,<0.11"',
        summary="21 hand landmarks at 30+ Hz on CPU",
        evidence="keypoints", latency_s=0.03, needs_weights=False,
        tasks=("hand",), deployment="local"),
    DetectorEntry(
        name="owlv2",
        install='uv pip install "transformers>=4.44,<5" torch (or run via HTTP service)',
        summary="open-vocabulary boxes from a text prompt (OWLv2 / Grounding DINO)",
        evidence="box", latency_s=0.35, needs_weights=True,
        tasks=("generic object",), deployment="http"),
    DetectorEntry(
        name="sam2",
        install='uv pip install "git+https://github.com/facebookresearch/sam2" (or run via HTTP service)',
        summary="promptable segmentation (SAM 2) for a stable mask and extent",
        evidence="mask", latency_s=0.25, needs_weights=True,
        tasks=("generic object", "segmentation"), deployment="http"),
    DetectorEntry(
        name="sam3-http",
        install="run SAM 3 HTTP microservice in a separate environment and pass endpoint",
        summary="remote SAM 3 promptable segmentation over HTTP (/v1/segment)",
        evidence="mask", latency_s=0.35, needs_weights=True,
        tasks=("generic object", "segmentation"), deployment="http"),
    DetectorEntry(
        name="grounding-dino-http",
        install="run Grounding DINO HTTP microservice in a separate environment and pass endpoint",
        summary="remote open-vocabulary detection over HTTP (/v1/detect)",
        evidence="box", latency_s=0.35, needs_weights=True,
        tasks=("generic object",), deployment="http"),
    DetectorEntry(
        name="yolo-world",
        install='uv pip install "ultralytics>=8.2" (or run via HTTP service)',
        summary="open-vocabulary YOLO; faster than OWLv2, coarser masks",
        evidence="box", latency_s=0.08, needs_weights=True,
        tasks=("generic object",), deployment="http"),
)

_BY_NAME = {entry.name: entry for entry in CATALOGUE}
_FACTORIES: dict[str, DetectorFactory] = {}
_BUILTINS_LOADED = False


def _load_builtins() -> None:
    global _BUILTINS_LOADED
    if _BUILTINS_LOADED:
        return
    _BUILTINS_LOADED = True

    def build_dark_blob(spec: ModelSpec):
        from eai_robot.perception.detection.dark_blob import DarkBlobDetector
        return DarkBlobDetector(
            black_threshold=int(spec.options.get("black_threshold", 75)),
            min_area_ratio=float(spec.options.get("min_area_ratio", 0.002)),
            max_area_ratio=float(spec.options.get("max_area_ratio", 0.25)),
            min_circularity=float(spec.options.get("min_circularity", 0.55)),
        )

    def build_color_blob(spec: ModelSpec):
        from eai_robot.perception.detection.color_blob import ColorBlobDetector
        return ColorBlobDetector(
            color=str(spec.options.get("color", "blue")),
            min_area_px=float(spec.options.get("min_area_px", 120.0)),
            max_area_ratio=float(spec.options.get("max_area_ratio", 0.45)),
        )

    def build_aruco(spec: ModelSpec):
        from eai_robot.perception.detection.aruco import ArucoObjectDetector
        marker_id = spec.options.get("marker_id")
        return ArucoObjectDetector(
            dictionary=str(spec.options.get("dictionary", "DICT_4X4_50")),
            marker_id=None if marker_id is None else int(marker_id),
        )

    def build_http(spec: ModelSpec):
        from eai_robot.perception.client import HttpPerceptionClient
        endpoint = spec.endpoint or spec.options.get("endpoint")
        if not endpoint:
            raise TrackerUnavailable(
                f"remote detector {spec.name!r} requires ModelSpec.endpoint (http://...)")
        entry = _BY_NAME[spec.name]
        return HttpPerceptionClient(
            str(endpoint),
            name=spec.name,
            timeout_s=float(spec.options.get("timeout_s", 5.0)),
            latency_budget_s=entry.latency_s,
            default_query=spec.options.get("query"),
        )

    register("dark-blob", build_dark_blob)
    register("color-blob", build_color_blob)
    register("aruco", build_aruco)
    register("sam3-http", build_http)
    register("grounding-dino-http", build_http)


def register(name: str, factory: DetectorFactory) -> None:
    """Make a detector available by name. Later registrations win."""
    if name not in _BY_NAME:
        raise ValueError(f"unknown detector {name!r}; add it to CATALOGUE first")
    _FACTORIES[name] = factory


def is_registered(name: str) -> bool:
    _load_builtins()
    return name in _FACTORIES


def available() -> dict[str, dict[str, object]]:
    _load_builtins()
    return {name: entry.describe() for name, entry in _BY_NAME.items()}


def create(spec: ModelSpec):
    """Instantiate a detector, or explain precisely why that is impossible."""
    _load_builtins()
    entry = _BY_NAME.get(spec.name)
    if entry is None:
        raise TrackerUnavailable(
            f"unknown detector {spec.name!r}; known: {sorted(_BY_NAME)}")
    factory = _FACTORIES.get(spec.name)
    if factory is None:
        weights = ("weights are not bundled; loading them needs an explicit "
                   "--allow-weight-download and the hash goes into the record"
                   if entry.needs_weights else
                   "weights ship with the wheel, nothing is downloaded")
        raise TrackerUnavailable(
            f"detector {spec.name!r} is catalogued but not implemented: "
            f"{entry.summary}. Install with: {entry.install}. {weights}. "
            f"Implement {entry.name!r} against ObjectDetector and call "
            f"register({entry.name!r}, factory) in eai_robot.perception.registry.")
    spec.validate_weights()
    resolved = spec.resolved()
    detector = factory(resolved)
    if getattr(detector, "name", None) != spec.name:
        raise TrackerUnavailable(
            f"factory for {spec.name!r} returned {getattr(detector, 'name', None)!r}")
    return detector
