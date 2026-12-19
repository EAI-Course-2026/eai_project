from __future__ import annotations
from eai_robot.config import ROOT
import argparse
import sys
import threading
import time
from pathlib import Path
from typing import Sequence
import numpy as np
from eai_robot.input import keyboard
from lerobot.cameras import ColorMode
from lerobot.cameras.opencv import OpenCVCameraConfig
from eai_robot.config import default_camera_fps, default_camera_index
from eai_robot.hardware.robots.so101 import make_robot, DEFAULT_CALIBRATION, default_port
from eai_robot.geometry import SO101_URDF
from eai_robot.geometry.cartesian_planner import CartesianLinePlanner, CartesianPlan
from eai_robot.geometry.joint_mapping import ARM_JOINT_NAMES, SO101JointMapper, load_sidecar
from eai_robot.geometry.kinematics_backend import create_fk_solver
from eai_robot.geometry.position_ik import create_position_ik_solver
from eai_robot.runtime.execution.feedback import arm_degrees_from_raw, ensure_execution_start_is_safe, raw_outside_calibration, read_raw_motors
from eai_robot.runtime.shared_camera import SharedPreviewCamera
from eai_robot.control.visual_servo.sampling import StopRequestedError


DEFAULT_URDF = SO101_URDF
DEFAULT_VISION = ROOT / "calibration/vision"
class StopState:
    def __init__(self) -> None:
        self.armed = threading.Event()
        self.stop_requested = threading.Event()
        self.emergency_requested = threading.Event()
        self.resume_requested = threading.Event()

    def on_press(self, key: keyboard.Key | keyboard.KeyCode) -> bool | None:
        # Ignore keys typed into the mandatory startup confirmation prompt.
        if not self.armed.is_set():
            return None
        if key == keyboard.Key.space:
            self.emergency_requested.set()
            self.stop_requested.set()
            return False
        if key == keyboard.Key.esc:
            self.stop_requested.set()
            return False
        char = getattr(key, "char", None)
        if char is not None and char.lower() == "q":
            self.stop_requested.set()
            return False
        return None


class VisionArmRuntime:
    """Own the SCS215 bus and consume fresh local or published camera frames."""

    def __init__(self, args: argparse.Namespace, stop_state: StopState) -> None:
        if type(args.camera_index) is not int or args.camera_index < 0:
            raise ValueError("Select this machine's camera using --camera-index or hardware.local.toml")
        camera_config = OpenCVCameraConfig(
            index_or_path=args.camera_index,
            fps=args.camera_fps,
            width=args.camera_width,
            height=args.camera_height,
            color_mode=ColorMode.RGB,
            warmup_s=1,
        )
        self.robot = make_robot(
            args.port, args.robot_id, calibration_path=args.calibration,
            cameras={} if getattr(args, "shared_frame", None) else {args.camera_key: camera_config},
        )
        self.camera_key = args.camera_key
        self.camera = (SharedPreviewCamera(args.shared_frame) if getattr(args, "shared_frame", None)
                       else self.robot.cameras[self.camera_key])
        self.args = args
        self.stop_state = stop_state

        self.mapper: SO101JointMapper | None = None
        self.fk = None
        self.planner: CartesianLinePlanner | None = None
        self.fk_backend = "not initialized"
        self.ik_backend = "not initialized"
        self.command_q: np.ndarray | None = None
        self.command_position: np.ndarray | None = None
        self.initial_position: np.ndarray | None = None
        self.torque_enabled = False

    def connect(self, *, camera_only: bool) -> None:
        if camera_only:
            self.camera.connect()
            return

        if not self.robot.calibration:
            raise FileNotFoundError(
                f"No calibration found at {self.robot.calibration_fpath}. "
                "Run lerobot-calibrate for this exact arm first."
            )
        self.mapper = SO101JointMapper(
            self.robot.calibration, **load_sidecar(self.robot.calibration_fpath)
        )
        issues = self.mapper.validate()
        if issues:
            details = "; ".join(
                f"{issue.level} {issue.joint}: {issue.message}" for issue in issues
            )
            raise RuntimeError(f"Calibration check failed: {details}")

        self.fk, self.fk_backend = create_fk_solver(self.args.urdf)
        ik, self.ik_backend = create_position_ik_solver(
            self.fk,
            self.fk_backend,
            tolerance_m=min(0.0004, self.args.max_step_mm / 1000.0 * 0.20),
            joint_margin_deg=self.args.joint_margin_deg,
        )
        self.planner = CartesianLinePlanner(
            self.fk,
            ik,
            max_cartesian_step_m=self.args.max_step_mm / 1000.0,
            max_joint_step_deg=self.args.max_joint_step_deg,
        )

        self.robot.bus.connect(handshake=False)
        self.robot.bus.port_handler.clearPort()
        time.sleep(0.10)
        raw = read_raw_motors(self.robot, ARM_JOINT_NAMES)
        outside = raw_outside_calibration(self.mapper, raw)
        if outside:
            details = ", ".join(
                f"{name}={raw[name]} "
                f"(range {self.mapper.calibration[name].range_min}.."
                f"{self.mapper.calibration[name].range_max})"
                for name in outside
            )
            raise RuntimeError(f"Raw positions outside calibration: {details}")

        self.command_q = arm_degrees_from_raw(self.mapper, raw)
        ensure_execution_start_is_safe(
            self.command_q, margin_deg=self.args.joint_margin_deg
        )
        self.command_position = self.fk.forward_kinematics(self.command_q)[:3, 3]
        self.initial_position = self.command_position.copy()

        # Initialize and validate the comparatively timing-sensitive protocol-1
        # motor bus before starting the continuous USB camera read thread.
        self.camera.connect()

    def enable_motion(self) -> None:
        mapper = self._require_mapper()
        if self.command_q is None:
            raise RuntimeError("arm state has not been initialized")
        raw = read_raw_motors(self.robot, ARM_JOINT_NAMES)
        self.command_q = arm_degrees_from_raw(mapper, raw)
        ensure_execution_start_is_safe(self.command_q, margin_deg=self.args.joint_margin_deg)
        self.command_position = self.fk.forward_kinematics(self.command_q)[:3, 3]
        self.initial_position = self.command_position.copy()
        if getattr(self.args, "adopt_hold", False):
            # Explicit handover only: never enable an unpowered axis here.
            from eai_robot.control.visual_servo.joint_center import verify_existing_hold
            verify_existing_hold(self.robot)
            self.torque_enabled = True
            print("已确认原有上电保持状态；交接过程中没有写扭矩或目标。")
            return
        # The robot's verified enable path checks torque/status, seeds measured
        # goals, then enables torque. Do not pre-write goals ahead of that gate.
        self.torque_enabled = True
        self.robot.enable_motion(list(ARM_JOINT_NAMES))

    def read_frame(self) -> np.ndarray:
        last_error: TimeoutError | None = None
        for attempt in range(1, self.args.camera_read_retries + 1):
            try:
                return self.camera.async_read(timeout_ms=self.args.camera_timeout_ms)
            except TimeoutError as exc:
                last_error = exc
                if attempt < self.args.camera_read_retries:
                    print(
                        f"\nCamera frame timeout ({attempt}/"
                        f"{self.args.camera_read_retries}); retrying...",
                        file=sys.stderr,
                    )
        raise TimeoutError(
            f"机械臂摄像头 {self.args.camera_index} 连续 "
            f"{self.args.camera_read_retries} 次取帧超时。请关闭占用摄像头的软件，"
            "重新插拔摄像头后运行 lerobot-find-cameras opencv。"
        ) from last_error

    def move_to(self, target_position: Sequence[float]) -> CartesianPlan:
        mapper = self._require_mapper()
        if self.planner is None or self.command_q is None or self.command_position is None:
            raise RuntimeError("Cartesian planner is not initialized")
        if not self.torque_enabled:
            raise RuntimeError("refusing motion while torque is disabled")

        target = np.asarray(target_position, dtype=float).reshape(3)
        plan = self.planner.plan(self.command_q, target)
        next_send = time.perf_counter()
        for waypoint in plan.waypoints:
            if self.stop_state.stop_requested.is_set():
                raise StopRequestedError("stop requested during Cartesian motion")
            action = {
                f"{name}.pos": mapper.urdf_degrees_to_normalized(name, value)
                for name, value in zip(
                    ARM_JOINT_NAMES, waypoint.joint_degrees, strict=True
                )
            }
            self.robot.send_action(action)
            self.command_q = waypoint.joint_degrees.copy()
            self.command_position = waypoint.achieved_position.copy()
            next_send += self.args.motion_period
            sleep_s = next_send - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)
        return plan

    def move_delta(self, delta_xyz_m: Sequence[float]) -> CartesianPlan:
        if self.command_position is None:
            raise RuntimeError("arm state has not been initialized")
        return self.move_to(self.command_position + np.asarray(delta_xyz_m, dtype=float))

    def tracking_error_deg(self) -> float:
        if self.command_q is None:
            raise RuntimeError("arm state has not been initialized")
        measured_q = self.measured_joint_degrees()
        return float(np.max(np.abs(measured_q - self.command_q)))

    def measured_joint_degrees(self) -> np.ndarray:
        mapper = self._require_mapper()
        measured_raw = read_raw_motors(self.robot, ARM_JOINT_NAMES)
        return arm_degrees_from_raw(mapper, measured_raw)

    def measured_position(self) -> np.ndarray:
        if self.fk is None:
            raise RuntimeError("FK solver is not initialized")
        measured_q = self.measured_joint_degrees()
        return self.fk.forward_kinematics(measured_q)[:3, 3]

    def travel_from_start_m(self, position: np.ndarray | None = None) -> float:
        if self.initial_position is None or self.command_position is None:
            return 0.0
        value = self.command_position if position is None else position
        return float(np.linalg.norm(value - self.initial_position))

    def shutdown(self) -> None:
        if self.torque_enabled and self.robot.bus.is_connected:
            try:
                self.robot.bus.disable_torque(list(ARM_JOINT_NAMES), num_retry=5)
                still_enabled = [name for name in ARM_JOINT_NAMES if
                                 self.robot.bus.read(
                                     "Torque_Enable", name, normalize=False, num_retry=5) != 0]
                if still_enabled:
                    raise RuntimeError("torque disable readback failed: " + ", ".join(still_enabled))
                print("Torque disabled on SCS215 arm joints ID 1-5.")
                self.torque_enabled = False
            except Exception as exc:
                print(f"WARNING: could not disable torque: {exc}", file=sys.stderr)
                print("Disconnect servo power immediately.", file=sys.stderr)
        if self.robot.bus.is_connected:
            self.robot.bus.disconnect(disable_torque=False)
        if self.camera.is_connected:
            self.camera.disconnect()

    def _require_mapper(self) -> SO101JointMapper:
        if self.mapper is None:
            raise RuntimeError("SCS215 calibration mapper is not initialized")
        return self.mapper


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="ArUco/black-ball image-based closed-loop control for the SCS215 arm."
    )
    parser.add_argument("--profile", type=Path, help="Portable TOML servo defaults; CLI values override; never enables execution")
    parser.add_argument("--port", default=default_port())
    parser.add_argument("--robot-id", default="scs215_so101")
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION)
    parser.add_argument("--camera-index", type=int, default=default_camera_index(),
                        help="Local camera index; set in hardware.local.toml or pass explicitly")
    parser.add_argument("--camera-key", default="wrist")
    parser.add_argument("--shared-frame", type=Path, help="Read frames from the persistent preview")
    parser.add_argument("--camera-width", type=int, default=640)
    parser.add_argument("--camera-height", type=int, default=480)
    parser.add_argument("--camera-fps", type=int, default=default_camera_fps(),
                        help="Must match the rate the camera reports; LeRobot refuses a mismatch instead of degrading")
    parser.add_argument("--camera-timeout-ms", type=int, default=5000)
    parser.add_argument("--camera-read-retries", type=int, default=3)
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument("--execute", action="store_true", help="Allow automatic arm motion")
    parser.add_argument("--preview", action="store_true", help="Show a Tk/Pillow camera preview")
    parser.add_argument("--local-keys", action="store_true", help="Use Q/Esc/Space in OpenCV preview")
    parser.add_argument("--target", choices=("black-ball", "aruco"), default=None,
                        help="Target type; defaults to aruco with --fixed-rule and black-ball otherwise")
    parser.add_argument("--marker-id", type=int, default=0)
    parser.add_argument("--joint-center", action="store_true", help="Empirical image-to-joint centering with verified encoder motion")
    parser.add_argument("--fixed-rule", action="store_true", help="Five-region fixed rule: step 1 cm toward the marker region, 1 cm forward inside the middle band, stop at standoff")
    parser.add_argument("--intrinsics", type=Path, default=DEFAULT_VISION / "camera_intrinsics.json", help="Measured pinhole intrinsics for the fixed rule")
    parser.add_argument("--hand-eye", type=Path, default=DEFAULT_VISION / "hand_eye_result.json", help="Measured gripper_T_camera for the fixed rule")
    parser.add_argument("--marker-length-m", type=float, default=0.025, help="Outer square side of the ArUco marker, in metres")
    parser.add_argument("--rule-band", type=float, default=0.4, help="Central fraction of each image axis that requests a forward step")
    parser.add_argument("--rule-step-mm", type=float, default=10.0, help="The rule's single camera step")
    parser.add_argument("--rule-stop-side-px", type=float, default=120.0, help="Stop when the marker's apparent side reaches this many pixels")
    parser.add_argument("--rule-min-standoff-m", type=float, default=0.10, help="Secondary depth standoff; only as good as the intrinsics")
    parser.add_argument("--rule-gate-px", type=float, default=24.0, help="Centre error below which the rule is allowed to step forward")
    parser.add_argument("--rule-max-steps", type=int, default=40, help="Hard cap on executed rule steps")
    parser.add_argument("--rule-one-approach", action="store_true",
                        help="ArUco diagnostic: allow alignment, then end after the first forward attempt, including target loss")
    parser.add_argument("--rule-max-request-counts", type=float, default=18.0, help="Largest per-joint request the rule may send")
    parser.add_argument("--object-rule", action="store_true", help="Run the same five-region rule against a tracked object instead of an ArUco marker")
    parser.add_argument("--tracker", choices=("support", "fused", "detector"), default="fused", help="support: region texture only; fused: texture plus periodic detector arbitration; detector: detector only")
    parser.add_argument("--roi", help="Selected target region x,y,w,h in pixels; required for --tracker support")
    parser.add_argument("--prompt", help="Open-vocabulary text prompt, e.g. 'the red cup'")
    parser.add_argument("--label", help="Detector class label to keep, e.g. 'hand' or 'cup'")
    parser.add_argument("--target-id", help="Stable identity recorded with every step")
    parser.add_argument("--detector", default="dark-blob", help="Detector catalogue name; see --list-detectors")
    parser.add_argument("--detector-weights", help="Local weight file; nothing is downloaded unless --allow-weight-download is set")
    parser.add_argument("--detector-option", action="append", metavar="KEY=VALUE", help="Detector-specific option; repeatable")
    parser.add_argument("--selection", choices=("score", "area", "central"), default=None, help="Which candidate wins when several match; required when nothing else identifies the target")
    parser.add_argument("--model-device", choices=("auto", "cpu", "mps", "cuda"), default="auto", help="Inference device; auto resolves once and is recorded")
    parser.add_argument("--model-dtype", choices=("float32", "float16", "bfloat16"), default="float32")
    parser.add_argument("--allow-weight-download", action="store_true", help="Permit an implicit download; off by default so a run is reproducible")
    parser.add_argument("--list-detectors", action="store_true", help="Print the detector catalogue with its dependency and latency budget, then exit")
    parser.add_argument("--detector-timeout-s", type=float, default=5.0, help="Bounded wait for the first detection during acquisition")
    parser.add_argument("--detector-failure-limit", type=int, default=3, help="Consecutive detector failures before health reports degraded")
    parser.add_argument("--tracker-max-coast-s", type=float, default=0.2, help="Longest interval a detection may stand in for a measurement")
    parser.add_argument("--tracker-max-age-s", type=float, default=0.25, help="Oldest pose the servo and the guard will accept")
    parser.add_argument("--tracker-agreement", type=float, default=0.35, help="Fractional centre/extent disagreement that counts as a tracker conflict")
    parser.add_argument("--tracker-min-inliers", type=int, default=8, help="Optical-flow inliers needed to trust one frame")
    parser.add_argument("--tracker-seed-margin", type=float, default=1.25, help="Region growth around a detection when seeding texture tracking")
    parser.add_argument("--tracker-reacquire-attempts", type=int, default=2, help="Re-acquisitions allowed after a mid-step target loss")
    parser.add_argument("--reference-depth-m", type=float, help="Measured distance at acquisition; the one number arbitrary-object depth needs")
    parser.add_argument("--target-extent-m", type=float, help="Real extent of the target in metres, if the calibration is trusted")
    parser.add_argument("--center-region-fraction", type=float, default=0.0, help="Joint-center rectangular central region, e.g. 0.2 for the central-region MVP; zero uses pixel deadband")
    parser.add_argument("--adopt-hold", action="store_true", help="Explicit single-owner handover of a verified powered stationary arm")
    parser.add_argument("--hold-reference", type=Path, help="Preserved original raw pose for handover workspace bounds")
    parser.add_argument("--resume-response", type=Path, help="Previously measured pixel/count response for powered handover")
    parser.add_argument("--start-paused", action="store_true", help="Restore live paused preview during a powered handover; no motion")
    parser.add_argument("--dictionary", default="DICT_4X4_50")
    parser.add_argument("--black-threshold", type=int, default=75)
    parser.add_argument("--control-axes", nargs=2, choices=("x", "y", "z"), default=("x", "z"))
    parser.add_argument("--approach", action="store_true", help="Also approach the ball using its radius")
    parser.add_argument("--depth-axis", choices=("x", "y", "z"), default="y")
    parser.add_argument("--probe-mm", type=float, default=3.0)
    parser.add_argument(
        "--depth-probe-mm",
        type=float,
        default=12.0,
        help="Larger reversible probe used only to learn the approach direction",
    )
    parser.add_argument("--probe-settle-s", type=float, default=1.0)
    parser.add_argument("--max-step-mm", type=float, default=1.5)
    parser.add_argument("--max-travel-mm", type=float, default=40.0)
    parser.add_argument("--gain", type=float, default=0.35)
    parser.add_argument("--damping-px-per-m", type=float, default=250.0)
    parser.add_argument("--deadband-px", type=float, default=24.0)
    parser.add_argument("--stable-frames", type=int, default=8)
    parser.add_argument("--control-hz", type=float, default=8.0)
    parser.add_argument("--feedback-hz", type=float, default=2.0)
    parser.add_argument("--max-tracking-error-deg", type=float, default=12.0)
    parser.add_argument("--max-runtime-s", type=float, default=60.0)
    parser.add_argument("--target-radius-px", type=float, default=75.0)
    parser.add_argument("--approach-step-mm", type=float, default=0.4)
    parser.add_argument("--max-approach-mm", type=float, default=15.0)
    parser.add_argument("--approach-gate-px", type=float, default=180.0)
    parser.add_argument("--min-radius-change-px", type=float, default=0.25)
    parser.add_argument("--joint-margin-deg", type=float, default=2.0)
    parser.add_argument("--max-joint-step-deg", type=float, default=5.0)
    parser.add_argument("--max-joint-excursion-deg", type=float, default=10.0, help="Maximum joint change from original reference; increase only for an explicitly approved hardware trial")
    parser.add_argument("--base-step-counts", type=int, default=10, help="Joint-center base request amplitude")
    parser.add_argument("--wrist-step-counts", type=int, default=12, help="Joint-center wrist request amplitude, independently configured")
    parser.add_argument("--motion-period", type=float, default=0.10)
    parser.add_argument("--feature-samples", type=int, default=5)
    parser.add_argument("--torque-settle-s", type=float, default=2.0)
    parser.add_argument("--detection-timeout-s", type=float, default=8.0)
    profile_parser = argparse.ArgumentParser(add_help=False)
    profile_parser.add_argument("--profile", type=Path)
    selection, _ = profile_parser.parse_known_args(argv)
    if selection.profile is not None:
        from eai_robot.control.visual_servo.profiles import load_profile
        try:
            parser.set_defaults(**load_profile(selection.profile))
        except (ValueError, OSError) as exc:
            parser.error(str(exc))
    args = parser.parse_args(argv)
    # The fixed rule is defined on an ArUco marker, so an omitted target follows
    # the selected mode instead of forcing the operator to repeat themselves.
    if args.target is None:
        args.target = "aruco" if args.fixed_rule else "black-ball"
    if not 1.0 <= args.max_joint_excursion_deg <= 120.0:
        parser.error("--max-joint-excursion-deg must be within 1..120")
    if not 5 <= args.base_step_counts <= 15 or not 8 <= args.wrist_step_counts <= 12:
        parser.error("base step must be 5..15 counts and wrist step 8..12 counts")
    if args.adopt_hold and (not (args.joint_center or args.fixed_rule)
                            or not args.execute or not args.hold_reference):
        parser.error("--adopt-hold requires --joint-center or --fixed-rule, "
                     "--execute and --hold-reference")
    if args.resume_response and not (args.adopt_hold and args.joint_center):
        parser.error("--resume-response requires --adopt-hold --joint-center")
    if args.start_paused and not args.adopt_hold:
        parser.error("--start-paused requires --adopt-hold")
    if not 0.0 <= args.center_region_fraction <= 0.4:
        parser.error("--center-region-fraction must be between 0 and 0.4")
    if args.joint_center and args.approach:
        parser.error("--joint-center supports centering only; omit --approach")
    if args.fixed_rule and args.joint_center:
        parser.error("--fixed-rule replaces --joint-center; use one servo loop at a time")
    if args.fixed_rule and args.approach:
        parser.error("--fixed-rule performs its own forward approach; omit --approach")
    if args.fixed_rule and args.center_region_fraction:
        parser.error("--fixed-rule uses --rule-band, not --center-region-fraction")
    if args.fixed_rule and args.target != "aruco":
        parser.error("--fixed-rule requires --target aruco")
    if args.rule_one_approach and not args.fixed_rule:
        parser.error("--rule-one-approach requires --fixed-rule")
    if args.fixed_rule:
        if not 0.1 <= args.rule_band <= 0.9:
            parser.error("--rule-band must be within 0.1..0.9")
        if not 0.2 <= args.rule_step_mm <= 20.0:
            parser.error("--rule-step-mm must be within 0.2..20")
        if not 20.0 <= args.rule_stop_side_px <= 400.0:
            parser.error("--rule-stop-side-px must be within 20..400")
        if not 0.0 <= args.rule_gate_px <= 200.0:
            parser.error("--rule-gate-px must be within 0..200")
        if not 0.02 <= args.rule_min_standoff_m < 1.0:
            parser.error("--rule-min-standoff-m must be within 0.02..1")
        if not 1 <= args.rule_max_steps <= 200:
            parser.error("--rule-max-steps must be within 1..200")
        if not 5.0 <= args.rule_max_request_counts <= 60.0:
            parser.error("--rule-max-request-counts must be within 5..60")
        if not 0.005 <= args.marker_length_m <= 0.2:
            parser.error("--marker-length-m must be within 0.005..0.2")
        if not args.intrinsics.is_file() or not args.hand_eye.is_file():
            parser.error("--fixed-rule needs measured --intrinsics and --hand-eye files")
    if args.object_rule:
        if args.fixed_rule or args.joint_center:
            parser.error("--object-rule replaces --fixed-rule and --joint-center; "
                         "use one servo loop at a time")
        if args.approach:
            parser.error("--object-rule performs its own forward approach; omit --approach")
        if args.center_region_fraction:
            parser.error("--object-rule uses --rule-band, not --center-region-fraction")
        if not args.intrinsics.is_file() or not args.hand_eye.is_file():
            parser.error("--object-rule needs measured --intrinsics and --hand-eye files")
        if args.tracker == "support" and not args.roi:
            parser.error("--tracker support needs --roi x,y,w,h")
        if args.tracker == "detector" and not (args.prompt or args.label):
            # With no flow there is nothing holding the identity between two
            # detections, so "the most confident thing" can become a different
            # object every frame. Detector-only therefore needs semantics.
            parser.error("--tracker detector needs --prompt or --label: with no "
                         "flow tracking, identity has to come from the model")
        if args.tracker == "detector" and args.roi:
            parser.error("--tracker detector has no flow to seed from a region; "
                         "use --tracker fused with --roi")
        if args.tracker in ("fused", "detector") and not (args.prompt or args.label or args.roi):
            # A class-agnostic detector finds several candidates and nothing in
            # the prompt says which one. Picking "the highest score" silently is
            # how the arm approaches the wrong object, so the operator has to
            # state the policy instead.
            if args.selection is None:
                parser.error(
                    "--tracker fused with no --prompt, --label or --roi leaves the "
                    "detector class-agnostic; say which candidate wins with "
                    "--selection score|area|central")
        if args.tracker == "support" and args.prompt:
            parser.error("--prompt needs --tracker fused or detector: the "
                         "support-point tracker has no semantics to match it with")
        if args.roi:
            values = args.roi.split(",")
            if len(values) != 4:
                parser.error("--roi must be four comma-separated numbers x,y,w,h")
            try:
                numbers = [float(item) for item in values]
            except ValueError:
                parser.error("--roi must be four comma-separated numbers x,y,w,h")
            if numbers[2] <= 0 or numbers[3] <= 0 or min(numbers) < 0:
                parser.error("--roi needs a non-negative origin and a positive size")
        if (args.reference_depth_m is None) == (args.target_extent_m is None):
            parser.error("--object-rule needs exactly one of --reference-depth-m "
                         "or --target-extent-m: apparent size cannot become a "
                         "distance without one measurement")
        if args.reference_depth_m is not None and not 0.02 <= args.reference_depth_m <= 2.0:
            parser.error("--reference-depth-m must be within 0.02..2")
        if args.target_extent_m is not None and not 0.002 <= args.target_extent_m <= 1.0:
            parser.error("--target-extent-m must be within 0.002..1")
        if not 0.05 <= args.tracker_max_coast_s <= 1.0:
            parser.error("--tracker-max-coast-s must be within 0.05..1")
        if not 0.05 <= args.tracker_max_age_s <= 1.0:
            parser.error("--tracker-max-age-s must be within 0.05..1")
        if not 0.05 <= args.tracker_agreement <= 1.0:
            parser.error("--tracker-agreement must be within 0.05..1")
        if not 4 <= args.tracker_min_inliers <= 100:
            parser.error("--tracker-min-inliers must be within 4..100")
        if not 1.0 <= args.tracker_seed_margin <= 3.0:
            parser.error("--tracker-seed-margin must be within 1..3")
        if not 0 <= args.tracker_reacquire_attempts <= 5:
            parser.error("--tracker-reacquire-attempts must be within 0..5")
        if not 0.5 <= args.detector_timeout_s <= 20.0:
            parser.error("--detector-timeout-s must be within 0.5..20")
        if not 1 <= args.detector_failure_limit <= 50:
            parser.error("--detector-failure-limit must be within 1..50")
        from eai_robot.perception.perception.registry import available, is_registered
        if args.detector not in available():
            parser.error(f"unknown detector {args.detector!r}; "
                         f"known: {sorted(available())}")
        if args.tracker in ("fused", "detector") and not is_registered(args.detector):
            entry = available()[args.detector]
            parser.error(
                f"detector {args.detector!r} is catalogued but not implemented yet "
                f"(install: {entry['install']}). "
                f"Use --tracker support with --roi, or --detector dark-blob.")
    if args.local_keys and not args.preview:
        parser.error("--local-keys requires --preview")
    if args.camera_index is None or args.camera_index < 0:
        parser.error("Set --camera-index or [camera].index_or_path in hardware.local.toml")

    if args.control_axes[0] == args.control_axes[1]:
        parser.error("--control-axes must contain two different axes")
    if args.approach and args.depth_axis in args.control_axes:
        parser.error("--depth-axis must be different from both --control-axes")
    if not 1.0 <= args.probe_mm <= 8.0:
        parser.error("--probe-mm must be within 1..8")
    if not 4.0 <= args.depth_probe_mm <= 20.0:
        parser.error("--depth-probe-mm must be within 4..20")
    if not 0.2 <= args.probe_settle_s <= 3.0:
        parser.error("--probe-settle-s must be within 0.2..3")
    if not 0.5 <= args.max_step_mm <= 3.0:
        parser.error("--max-step-mm must be within 0.5..3")
    if not 10.0 <= args.max_travel_mm <= 320.0:
        parser.error("--max-travel-mm must be within 10..320")
    if not 2.0 <= args.control_hz <= 15.0:
        parser.error("--control-hz must be within 2..15")
    if not 1 <= args.feature_samples <= 15:
        parser.error("--feature-samples must be within 1..15")
    if not 0.5 <= args.torque_settle_s <= 5.0:
        parser.error("--torque-settle-s must be within 0.5..5")
    if not 3.0 <= args.detection_timeout_s <= 20.0:
        parser.error("--detection-timeout-s must be within 3..20")
    if not 500 <= args.camera_timeout_ms <= 10000:
        parser.error("--camera-timeout-ms must be within 500..10000")
    if not 1 <= args.camera_read_retries <= 5:
        parser.error("--camera-read-retries must be within 1..5")
    if args.max_runtime_s < 0:
        parser.error("--max-runtime-s must be non-negative")
    if args.target_radius_px <= 0:
        parser.error("--target-radius-px must be positive")
    if not 0.1 <= args.approach_step_mm <= args.max_step_mm:
        parser.error("--approach-step-mm must be within 0.1..max-step-mm")
    if not 1.0 <= args.max_approach_mm <= min(200.0, args.max_travel_mm):
        parser.error(
            "--max-approach-mm must be within 1..200 and no greater than "
            "--max-travel-mm"
        )
    if args.approach_gate_px <= args.deadband_px:
        parser.error("--approach-gate-px must be greater than --deadband-px")
    if args.min_radius_change_px <= 0:
        parser.error("--min-radius-change-px must be positive")
    return args
