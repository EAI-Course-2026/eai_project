"""Map LeRobot SCS215 calibration values to SO-101 URDF joint angles.

This module is intentionally hardware-free.  It consumes the calibration that
LeRobot already loaded and never opens the serial port.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from math import degrees, isfinite, radians
from pathlib import Path
from typing import Mapping, TYPE_CHECKING

if TYPE_CHECKING:
    from lerobot.motors import MotorCalibration


ENCODER_MIN = 0
ENCODER_MAX = 1023
# Sidecar next to a calibration file, named `<calibration stem>.zero.json`.
ZERO_OFFSET_SUFFIX = ".zero.json"
RAW_TO_URDF_KEY = "raw_to_urdf_deg"

ARM_JOINT_NAMES = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
)
GRIPPER_NAME = "gripper"
ALL_MOTOR_NAMES = ARM_JOINT_NAMES + (GRIPPER_NAME,)


@dataclass(frozen=True)
class JointLimit:
    lower_rad: float
    upper_rad: float

    @property
    def lower_deg(self) -> float:
        return degrees(self.lower_rad)

    @property
    def upper_deg(self) -> float:
        return degrees(self.upper_rad)


# Values copied from so101_new_calib.urdf.  Only the five joints that affect
# gripper_frame_link belong to the arm IK chain.
URDF_LIMITS = {
    "shoulder_pan": JointLimit(-1.91986, 1.91986),
    "shoulder_lift": JointLimit(-1.74533, 1.74533),
    "elbow_flex": JointLimit(-1.69, 1.69),
    "wrist_flex": JointLimit(-1.65806, 1.65806),
    "wrist_roll": JointLimit(-2.74385, 2.84121),
}


@dataclass(frozen=True)
class MappingIssue:
    level: str
    joint: str
    message: str


class SO101JointMapper:
    """Convert raw SCS215 values, LeRobot values, and URDF joint angles.

    LeRobot's adapted SO follower exposes arm positions in [-100, 100] and the
    gripper in [0, 100].  The arm interval is mapped linearly to each joint's
    URDF limits.  This assumes that the recorded physical endpoints correspond
    to the matching lower/upper URDF endpoints.

    `zero_offset_deg` shifts the reported angle per joint without touching the
    calibration file.  Use it when a measured reference pose disagrees with the
    URDF zero: the endpoints still bound the raw travel, but the angle a given
    raw value maps to moves.  Both directions apply the same shift, so FK and IK
    stay consistent; the commandable range becomes `[lower + offset,
    upper + offset]`.
    """

    def __init__(
        self,
        calibration: Mapping[str, MotorCalibration],
        *,
        zero_offset_deg: Mapping[str, float] | None = None,
        raw_to_urdf_deg: Mapping[str, object] | None = None,
    ):
        missing = [name for name in ALL_MOTOR_NAMES if name not in calibration]
        if missing:
            raise ValueError(f"Calibration is missing motors: {', '.join(missing)}")
        self.calibration = dict(calibration)
        offsets = dict(zero_offset_deg or {})
        unknown = [name for name in offsets if name not in ARM_JOINT_NAMES]
        if unknown:
            raise ValueError(f"Zero offset for a joint outside the IK chain: {', '.join(unknown)}")
        self.zero_offset_deg = {name: float(value) for name, value in offsets.items()}
        self.raw_to_urdf_deg: dict[str, tuple[float, float]] = {}
        for name, value in (raw_to_urdf_deg or {}).items():
            if name not in ARM_JOINT_NAMES:
                raise ValueError(f"Angle mapping for a joint outside the IK chain: {name}")
            if isinstance(value, Mapping):
                if set(value) != {"slope_deg_per_count", "intercept_deg"}:
                    raise ValueError(
                        f"{name}: raw_to_urdf_deg requires slope_deg_per_count and intercept_deg"
                    )
                raw_slope, raw_intercept = value["slope_deg_per_count"], value["intercept_deg"]
            elif isinstance(value, (tuple, list)) and len(value) == 2:
                raw_slope, raw_intercept = value
            else:
                raise ValueError(f"{name}: raw_to_urdf_deg must be an object or a (slope, intercept) pair")
            if any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in (raw_slope, raw_intercept)):
                raise ValueError(f"{name}: raw_to_urdf_deg values must be numbers")
            slope, intercept = float(raw_slope), float(raw_intercept)
            if not (isfinite(slope) and isfinite(intercept)) or slope <= 0:
                raise ValueError(f"{name}: raw_to_urdf_deg requires a finite positive slope")
            self.raw_to_urdf_deg[name] = (slope, intercept)

    def validate(self) -> list[MappingIssue]:
        """Return calibration errors and warnings without touching hardware."""
        issues: list[MappingIssue] = []
        seen_ids: dict[int, str] = {}

        for expected_id, name in enumerate(ALL_MOTOR_NAMES, start=1):
            cal = self.calibration[name]

            if cal.id in seen_ids:
                issues.append(
                    MappingIssue(
                        "ERROR",
                        name,
                        f"servo ID {cal.id} is also used by {seen_ids[cal.id]}",
                    )
                )
            seen_ids[cal.id] = name

            if cal.id != expected_id:
                issues.append(
                    MappingIssue(
                        "ERROR",
                        name,
                        f"expected servo ID {expected_id}, got {cal.id}",
                    )
                )

            if not (ENCODER_MIN <= cal.range_min <= ENCODER_MAX):
                issues.append(
                    MappingIssue("ERROR", name, f"range_min={cal.range_min} is outside 0..1023")
                )
            if not (ENCODER_MIN <= cal.range_max <= ENCODER_MAX):
                issues.append(
                    MappingIssue("ERROR", name, f"range_max={cal.range_max} is outside 0..1023")
                )
            if cal.range_min >= cal.range_max:
                issues.append(
                    MappingIssue(
                        "ERROR",
                        name,
                        f"range_min={cal.range_min} must be smaller than range_max={cal.range_max}",
                    )
                )
                continue

            # A range touching both encoder ends usually means the joint crossed
            # the 1023 -> 0 discontinuity while calibration was being recorded.
            near_low_end = cal.range_min <= 16
            near_high_end = cal.range_max >= ENCODER_MAX - 16
            covers_most_encoder = cal.range_max - cal.range_min >= 0.80 * ENCODER_MAX
            if near_low_end and near_high_end and covers_most_encoder:
                issues.append(
                    MappingIssue(
                        "WARNING",
                        name,
                        "range touches both 0 and 1023; probable encoder-boundary crossing",
                    )
                )

            if name in self.raw_to_urdf_deg:
                slope, intercept = self.raw_to_urdf_deg[name]
                angle_low = slope * cal.range_min + intercept
                angle_high = slope * cal.range_max + intercept
                limit = URDF_LIMITS[name]
                if angle_low < limit.lower_deg - 1e-6 or angle_high > limit.upper_deg + 1e-6:
                    issues.append(
                        MappingIssue(
                            "WARNING",
                            name,
                            f"affine angle range {angle_low:.2f}..{angle_high:.2f} exceeds "
                            f"URDF limits {limit.lower_deg:.2f}..{limit.upper_deg:.2f}",
                        )
                    )
        return issues

    def raw_to_normalized(self, joint: str, raw: float, *, clip: bool = True) -> float:
        """Apply the same range normalization used by LeRobot's MotorsBus."""
        cal = self._calibration_for(joint)
        value = self._clip(raw, cal.range_min, cal.range_max) if clip else raw
        fraction = (value - cal.range_min) / (cal.range_max - cal.range_min)

        if joint == GRIPPER_NAME:
            normalized = fraction * 100.0
            return 100.0 - normalized if cal.drive_mode else normalized

        normalized = fraction * 200.0 - 100.0
        return -normalized if cal.drive_mode else normalized

    def normalized_to_raw(self, joint: str, normalized: float, *, clip: bool = True) -> int:
        """Convert a LeRobot position command back to an SCS215 encoder value."""
        cal = self._calibration_for(joint)

        if joint == GRIPPER_NAME:
            value = 100.0 - normalized if cal.drive_mode else normalized
            value = self._clip(value, 0.0, 100.0) if clip else value
            fraction = value / 100.0
        else:
            value = -normalized if cal.drive_mode else normalized
            value = self._clip(value, -100.0, 100.0) if clip else value
            fraction = (value + 100.0) / 200.0

        # int() matches LeRobot's current _unnormalize implementation.
        return int(cal.range_min + fraction * (cal.range_max - cal.range_min))

    def normalized_to_urdf_degrees(
        self, joint: str, normalized: float, *, clip: bool = True
    ) -> float:
        """Map a LeRobot arm value in [-100, 100] to a URDF angle in degrees."""
        if not isfinite(normalized):
            raise ValueError(f"{joint}: normalized value must be finite")
        if joint in self.raw_to_urdf_deg:
            cal = self._calibration_for(joint)
            value = self._clip(normalized, -100.0, 100.0) if clip else normalized
            value = -value if cal.drive_mode else value
            fraction = (value + 100.0) / 200.0
            raw_value = cal.range_min + fraction * (cal.range_max - cal.range_min)
            slope, intercept = self.raw_to_urdf_deg[joint]
            return slope * raw_value + intercept
        limit = self._urdf_limit_for(joint)
        value = self._clip(normalized, -100.0, 100.0) if clip else normalized
        fraction = (value + 100.0) / 200.0
        return (
            limit.lower_deg
            + fraction * (limit.upper_deg - limit.lower_deg)
            + self.zero_offset_deg.get(joint, 0.0)
        )

    def urdf_degrees_to_normalized(
        self, joint: str, angle_deg: float, *, clip: bool = True
    ) -> float:
        """Map a URDF angle in degrees to LeRobot's [-100, 100] arm range."""
        if not isfinite(angle_deg):
            raise ValueError(f"{joint}: angle must be finite")
        if joint in self.raw_to_urdf_deg:
            cal = self._calibration_for(joint)
            slope, intercept = self.raw_to_urdf_deg[joint]
            low = slope * cal.range_min + intercept
            high = slope * cal.range_max + intercept
            value = self._clip(angle_deg, low, high) if clip else angle_deg
            raw_value = (value - intercept) / slope
            fraction = (raw_value - cal.range_min) / (cal.range_max - cal.range_min)
            normalized = fraction * 200.0 - 100.0
            if cal.drive_mode:
                normalized = -normalized
            return self._clip(normalized, -100.0, 100.0) if clip else normalized
        limit = self._urdf_limit_for(joint)
        offset = self.zero_offset_deg.get(joint, 0.0)
        lower, upper = limit.lower_deg + offset, limit.upper_deg + offset
        value = self._clip(angle_deg, lower, upper) if clip else angle_deg
        fraction = (value - lower) / (upper - lower)
        return fraction * 200.0 - 100.0

    def raw_to_urdf_degrees(self, joint: str, raw: float, *, clip: bool = True) -> float:
        if joint in self.raw_to_urdf_deg:
            if not isfinite(raw):
                raise ValueError(f"{joint}: raw reading must be finite")
            cal = self._calibration_for(joint)
            value = self._clip(raw, cal.range_min, cal.range_max) if clip else raw
            slope, intercept = self.raw_to_urdf_deg[joint]
            return slope * value + intercept
        normalized = self.raw_to_normalized(joint, raw, clip=clip)
        return self.normalized_to_urdf_degrees(joint, normalized, clip=clip)

    def urdf_degrees_to_raw(self, joint: str, angle_deg: float, *, clip: bool = True) -> int:
        if joint in self.raw_to_urdf_deg:
            if not isfinite(angle_deg):
                raise ValueError(f"{joint}: angle must be finite")
            cal = self._calibration_for(joint)
            slope, intercept = self.raw_to_urdf_deg[joint]
            raw_value = (angle_deg - intercept) / slope
            if clip:
                raw_value = self._clip(raw_value, cal.range_min, cal.range_max)
            return int(raw_value)
        normalized = self.urdf_degrees_to_normalized(joint, angle_deg, clip=clip)
        return self.normalized_to_raw(joint, normalized, clip=clip)

    def raw_to_urdf_radians(self, joint: str, raw: float, *, clip: bool = True) -> float:
        return radians(self.raw_to_urdf_degrees(joint, raw, clip=clip))

    def urdf_radians_to_raw(self, joint: str, angle_rad: float, *, clip: bool = True) -> int:
        return self.urdf_degrees_to_raw(joint, degrees(angle_rad), clip=clip)

    def _calibration_for(self, joint: str) -> MotorCalibration:
        if joint not in self.calibration:
            raise KeyError(f"Unknown motor: {joint}")
        cal = self.calibration[joint]
        if cal.range_min >= cal.range_max:
            raise ValueError(f"Invalid calibration range for {joint}")
        return cal

    @staticmethod
    def _urdf_limit_for(joint: str) -> JointLimit:
        if joint not in URDF_LIMITS:
            raise ValueError(f"{joint} is not part of the five-joint IK chain")
        return URDF_LIMITS[joint]

    @staticmethod
    def _clip(value: float, lower: float, upper: float) -> float:
        return min(upper, max(lower, value))


def _read_sidecar(calibration_path) -> tuple[Path, dict]:
    path = Path(calibration_path)
    sidecar = path.with_suffix(ZERO_OFFSET_SUFFIX)
    if not sidecar.is_file():
        return sidecar, {}
    data = json.loads(sidecar.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"{sidecar.name}: sidecar must be an object")
    return sidecar, data


def load_zero_offsets(calibration_path) -> dict:
    """Read the optional `<calibration stem>.zero.json` sidecar beside a calibration.

    The sidecar holds measured zero corrections, so the calibration file keeps
    exactly six joints and stays readable by LeRobot.  Absent sidecar means no
    correction.  Units are URDF degrees.
    """
    sidecar, data = _read_sidecar(calibration_path)
    if not data:
        return {}
    raw = data.get("zero_offset_deg", {})
    if not isinstance(raw, dict):
        raise ValueError(f"{sidecar.name}: zero_offset_deg must be an object")
    offsets = {}
    for name, value in raw.items():
        if name not in ARM_JOINT_NAMES:
            raise ValueError(f"{sidecar.name}: {name} is not an IK joint")
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{sidecar.name}: {name} offset must be a number")
        if abs(value) > 90:
            raise ValueError(f"{sidecar.name}: {name} offset exceeds 90 deg")
        offsets[name] = float(value)
    return offsets


def load_raw_to_urdf_deg(calibration_path) -> dict[str, tuple[float, float]]:
    """Read calibrated per-joint affine raw-to-URDF-angle maps from the sidecar.

    Each entry is ``{"slope_deg_per_count": float, "intercept_deg": float}`` so
    the physical angle is ``slope * raw + intercept``.  These maps override the
    range-endpoint linear assumption and any zero offset for the same joint.
    """
    sidecar, data = _read_sidecar(calibration_path)
    if not data:
        return {}
    raw = data.get(RAW_TO_URDF_KEY, {})
    if not isinstance(raw, dict):
        raise ValueError(f"{sidecar.name}: {RAW_TO_URDF_KEY} must be an object")
    result: dict[str, tuple[float, float]] = {}
    for name, spec in raw.items():
        if name not in ARM_JOINT_NAMES:
            raise ValueError(f"{sidecar.name}: {name} is not an IK joint")
        if not isinstance(spec, dict) or set(spec) != {"slope_deg_per_count", "intercept_deg"}:
            raise ValueError(
                f"{sidecar.name}: {name} needs exactly slope_deg_per_count and intercept_deg"
            )
        slope, intercept = spec["slope_deg_per_count"], spec["intercept_deg"]
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in (slope, intercept)):
            raise ValueError(f"{sidecar.name}: {name} affine values must be numbers")
        if not (isfinite(slope) and isfinite(intercept)) or slope <= 0:
            raise ValueError(f"{sidecar.name}: {name} affine map needs a finite positive slope")
        result[name] = (float(slope), float(intercept))
    return result


def load_sidecar(calibration_path) -> dict:
    """Everything the mapper needs from the optional sidecar beside a calibration."""
    return {
        "zero_offset_deg": load_zero_offsets(calibration_path),
        "raw_to_urdf_deg": load_raw_to_urdf_deg(calibration_path),
    }
