from __future__ import annotations
import argparse
import sys
import time
from dataclasses import dataclass
import cv2
import numpy as np
from eai_robot.input import keyboard
from eai_robot.perception.detection.ball import BallDetection, BlackBallDetector, annotate_frame
from eai_robot.control.visual_servo.math import AXIS_INDEX, axis_delta, damped_image_step, validate_image_jacobian
from eai_robot.runtime.visual import VisionArmRuntime, StopState, parse_args
from eai_robot.control.visual_servo.sampling import ArucoCenterDetector, StopRequestedError, median_detection


WINDOW_NAME = "EAI visual servo - Q/Esc stop, Space emergency stop"


class LocalPreview:
    """OpenCV preview with local stop keys; no global keyboard permission."""
    def __init__(self, stop_state):
        self.stop_state = stop_state

    def show(self, frame_rgb, detection, status):
        frame = annotate_frame(frame_rgb, detection, status)
        cv2.imshow(WINDOW_NAME, frame)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("r"), ord("R")):
            self.stop_state.resume_requested.set()
        if key in (27, ord("q"), ord("Q"), ord(" ")):
            self.stop_state.stop_requested.set()
            if key == ord(" "):
                self.stop_state.emergency_requested.set()

    def close(self):
        cv2.destroyAllWindows()


@dataclass(frozen=True)
class DepthCalibration:
    axis_name: str
    radius_derivative_px_per_m: float

    @property
    def approach_sign(self) -> float:
        return 1.0 if self.radius_derivative_px_per_m > 0 else -1.0


class PreviewWindow:
    """Small Tk/Pillow preview that also works with opencv-python-headless."""

    def __init__(self, stop_state: StopState) -> None:
        try:
            import tkinter as tk
            from PIL import Image, ImageTk
        except ImportError as exc:
            raise RuntimeError(
                "Preview requires tkinter and Pillow. Re-run without --preview if unavailable."
            ) from exc

        self._tk = tk
        self._image_module = Image
        self._image_tk_module = ImageTk
        try:
            self._root = tk.Tk()
        except tk.TclError as exc:
            raise RuntimeError(
                "Could not create a desktop preview. Re-run without --preview."
            ) from exc
        self._root.title(WINDOW_NAME)
        self._root.protocol("WM_DELETE_WINDOW", self._request_close)
        self._root.bind("<KeyPress>", self._on_key)
        self._label = tk.Label(self._root)
        self._label.pack()
        self._photo = None
        self._stop_state = stop_state

    def _request_close(self) -> None:
        self._stop_state.stop_requested.set()
        self._root.withdraw()

    def _on_key(self, event) -> None:
        key = str(getattr(event, "keysym", "")).lower()
        if key == "r":
            self._stop_state.resume_requested.set()
        elif key in {"escape", "q"}:
            self._stop_state.stop_requested.set()
        elif key == "space":
            self._stop_state.emergency_requested.set()
            self._stop_state.stop_requested.set()

    def show(
        self,
        frame_rgb: np.ndarray,
        detection: BallDetection | None,
        status: str,
    ) -> None:
        annotated_bgr = annotate_frame(frame_rgb, detection, status)
        annotated_rgb = cv2.cvtColor(annotated_bgr, cv2.COLOR_BGR2RGB)
        image = self._image_module.fromarray(annotated_rgb)
        self._photo = self._image_tk_module.PhotoImage(image=image)
        self._label.configure(image=self._photo)
        try:
            self._root.update_idletasks()
            self._root.update()
        except self._tk.TclError:
            self._stop_state.stop_requested.set()

    def close(self) -> None:
        try:
            self._root.destroy()
        except self._tk.TclError:
            pass


def execute_probe(
    runtime: VisionArmRuntime,
    detector: BlackBallDetector,
    axis_name: str,
    probe_m: float,
    sample_count: int,
    baseline: BallDetection,
) -> np.ndarray:
    if runtime.command_position is None:
        raise RuntimeError("arm position is unavailable")
    origin = runtime.command_position.copy()
    measured_origin = runtime.measured_position()
    axis_index = AXIS_INDEX[axis_name]
    errors: list[str] = []

    for sign in (1.0, -1.0):
        requested = np.zeros(3, dtype=float)
        requested[axis_index] = sign * probe_m
        plan = runtime.move_delta(requested)
        try:
            if not plan.waypoints:
                errors.append(f"{sign:+.0f}{axis_name}: {plan.message}")
                continue
            time.sleep(runtime.args.probe_settle_s)
            measured_moved = runtime.measured_position()
            actual_delta = float(measured_moved[axis_index] - measured_origin[axis_index])
            minimum_actual_m = max(0.001, probe_m * 0.20)
            if abs(actual_delta) < minimum_actual_m:
                errors.append(
                    f"{sign:+.0f}{axis_name}: actual motion was only "
                    f"{actual_delta * 1000.0:.2f} mm"
                )
                continue
            moved = median_detection(runtime, detector, sample_count)
            return (moved.center - baseline.center) / actual_delta
        finally:
            if not runtime.stop_state.stop_requested.is_set():
                restore = runtime.move_to(origin)
                if not restore.reached_target:
                    raise RuntimeError(
                        f"探测 {axis_name} 后无法回到起点：{restore.message}；请立即停止实验"
                    )
                time.sleep(runtime.args.probe_settle_s)

    raise RuntimeError(
        f"无法沿 {axis_name.upper()} 轴完成 {probe_m * 1000:.1f} mm 探测："
        + "; ".join(errors)
    )


def learn_image_jacobian(
    runtime: VisionArmRuntime,
    detector: BlackBallDetector,
    axis_names: tuple[str, str],
    probe_m: float,
    sample_count: int,
    baseline: BallDetection | None = None,
) -> np.ndarray:
    if baseline is None:
        baseline = median_detection(runtime, detector, sample_count)
    columns = []
    print("\nLearning local image Jacobian with small Cartesian probes...")
    for axis_name in axis_names:
        print(f"  probing {axis_name.upper()} axis")
        column = execute_probe(
            runtime, detector, axis_name, probe_m, sample_count, baseline
        )
        columns.append(column)
        baseline = median_detection(runtime, detector, sample_count)

    jacobian = np.column_stack(columns)
    print("Measured image Jacobian (pixel / meter):")
    print(np.array2string(jacobian, precision=1, suppress_small=True))
    norms = np.linalg.norm(jacobian, axis=0)
    print(
        "Column motion: "
        + ", ".join(
            f"{axis.upper()}={norm:.1f} px/m"
            for axis, norm in zip(axis_names, norms, strict=True)
        )
    )
    validate_image_jacobian(jacobian)
    return jacobian


def learn_depth_response(
    runtime: VisionArmRuntime,
    detector: BlackBallDetector,
    axis_name: str,
    probe_m: float,
    sample_count: int,
    min_radius_change_px: float,
) -> DepthCalibration:
    """Determine which sign of one Cartesian axis makes the ball appear larger."""
    if runtime.command_position is None:
        raise RuntimeError("arm position is unavailable")
    origin = runtime.command_position.copy()
    axis_index = AXIS_INDEX[axis_name]
    errors: list[str] = []

    print(
        f"  probing {axis_name.upper()} axis for forward/backward response "
        f"({probe_m * 1000.0:.1f} mm)"
    )
    for sign in (1.0, -1.0):
        baseline = median_detection(runtime, detector, sample_count)
        measured_origin = runtime.measured_position()
        requested = np.zeros(3, dtype=float)
        requested[axis_index] = sign * probe_m
        plan = runtime.move_delta(requested)
        try:
            if not plan.waypoints:
                errors.append(f"{sign:+.0f}{axis_name}: {plan.message}")
                continue
            time.sleep(runtime.args.probe_settle_s)
            measured_moved = runtime.measured_position()
            actual_delta = float(measured_moved[axis_index] - measured_origin[axis_index])
            minimum_actual_m = max(0.001, probe_m * 0.20)
            if abs(actual_delta) < minimum_actual_m:
                errors.append(
                    f"{sign:+.0f}{axis_name}: actual motion was only "
                    f"{actual_delta * 1000.0:.2f} mm"
                )
                continue
            moved = median_detection(runtime, detector, sample_count)
            radius_change = moved.radius - baseline.radius
            if abs(radius_change) < min_radius_change_px:
                errors.append(
                    f"{sign:+.0f}{axis_name}: actual motion "
                    f"{actual_delta * 1000.0:+.2f} mm, radius "
                    f"{baseline.radius:.2f}->{moved.radius:.2f} px "
                    f"(change {radius_change:+.2f} px)"
                )
                continue
            derivative = float(radius_change / actual_delta)
            calibration = DepthCalibration(axis_name, derivative)
            direction = "+" if calibration.approach_sign > 0 else "-"
            print(
                f"Depth response: dr/d{axis_name}={derivative:+.1f} px/m; "
                f"approach direction is {direction}{axis_name.upper()}"
            )
            return calibration
        finally:
            if not runtime.stop_state.stop_requested.is_set():
                restore = runtime.move_to(origin)
                if not restore.reached_target:
                    raise RuntimeError(
                        f"深度探测 {axis_name} 后无法回到起点：{restore.message}；请立即停止实验"
                    )
                time.sleep(runtime.args.probe_settle_s)

    raise RuntimeError(
        f"无法通过黑球半径判断 {axis_name.upper()} 轴的前进方向：" + "; ".join(errors)
    )


def run_detection_only(
    runtime: VisionArmRuntime,
    detector: BlackBallDetector,
    preview: PreviewWindow | None,
) -> int:
    print("VISION-ONLY mode: motor serial port is not opened and no movement is possible.")
    print("Press Q, Esc, or Ctrl+C to stop.")
    while not runtime.stop_state.stop_requested.is_set():
        frame = runtime.read_frame()
        detection, _ = detector.detect(frame)
        if detection is None:
            status = "TARGET LOST"
        else:
            height, width = frame.shape[:2]
            status = (
                f"ex={detection.center_x - width / 2:+.0f}px "
                f"ey={detection.center_y - height / 2:+.0f}px "
                f"r={detection.radius:.1f}px conf={detection.confidence:.2f}"
            )
        print(f"\r{status:72s}", end="", flush=True)
        if preview is not None:
            preview.show(frame, detection, "VISION ONLY")
    print()
    return 0


def run_closed_loop(
    runtime: VisionArmRuntime,
    detector: BlackBallDetector,
    args: argparse.Namespace,
    stop_state: StopState,
    preview: PreviewWindow | None,
) -> int:
    assert runtime.command_position is not None
    print(f"FK backend: {runtime.fk_backend}")
    print(f"IK backend: {runtime.ik_backend}")
    print(f"Start TCP xyz (mm): {np.round(runtime.command_position * 1000.0, 2)}")
    if args.joint_center:
        print("Control joints: shoulder_pan, wrist_flex (measured pixel/count response)")
    elif args.fixed_rule:
        print(
            f"固定规律（fixed rule）：标记在哪个区域就朝那个方向走 "
            f"{args.rule_step_mm:.0f} mm；落在中央 {args.rule_band:.0%} 带内则前进 "
            f"{args.rule_step_mm:.0f} mm；边长到 {args.rule_stop_side_px:.0f} px 停靠。"
            "前进步由 shoulder_lift 与反向的 wrist_flex 配对，避免相机俯仰。")
        print(
            "警告（WARNING）：前向规律没有任何测距传感器。确认相机前方至少有 "
            f"{args.max_travel_mm:.0f} mm 无障碍，手放在 Esc 上。")
    else:
        print(f"Control axes: {args.control_axes[0].upper()}, {args.control_axes[1].upper()}")
    print("Q/Esc: normal stop; Space: emergency torque-off")

    if args.start_paused:
        runtime.enable_motion()  # adopt-hold is read-only; no torque/goal writes.
        stop_state.armed.set()
        runtime.hold_reason = 'PREVIEW RESTORED'
        return 0

    if args.object_rule:
        # The object path owns its own acquisition: the target may be a hand, a
        # cup or a blob, so there is no single detector to build a median from
        # here. It still requires the same typed confirmation before torque,
        # because the confirmation is about the operator's intent, not about
        # which tracker is running.
        print(
            f"任意物体规律（object rule）：每步 {args.rule_step_mm:.0f} mm，"
            f"中央 {args.rule_band:.0%} 带内前进 {args.rule_step_mm:.0f} mm，"
            f"边长到 {args.rule_stop_side_px:.0f} px 停靠。")
        print(
            "警告（WARNING）：前向规律没有测距传感器，且目标是任意物体。"
            f"确认相机前方至少有 {args.max_travel_mm:.0f} mm 无障碍，手放在 Esc 上。")
        if input('输入 "START VISUAL SERVO" 以接通扭矩（Type exactly to enable '
                 'torque）: ').strip() != "START VISUAL SERVO":
            print("确认文字不匹配，未发送任何运动指令。")
            return 0
        runtime.enable_motion()
        stop_state.armed.set()
        from eai_robot.control.visual_servo.object_servo import run_object_rule
        return run_object_rule(runtime, args, stop_state, preview)

    initial = median_detection(runtime, detector, args.feature_samples)
    if args.target == "aruco":
        if not isinstance(detector, ArucoCenterDetector) or detector.last_marker_id != args.marker_id:
            raise RuntimeError("actual observed ArUco identity does not match configured target")
        print(f"Verified detector: ArucoCenterDetector; dictionary={detector.dictionary}; "
              f"observed marker ID={detector.last_marker_id}")
    print(
        f"Initial {args.target} target: ({initial.center_x:.1f}, {initial.center_y:.1f}), "
        f"radius={initial.radius:.1f}, confidence={initial.confidence:.2f}"
    )
    long_approach = args.approach and args.max_approach_mm > 80.0
    if long_approach:
        print(
            "WARNING: LONG APPROACH ENABLED. The program has no collision or "
            "distance sensor. Verify measured free space exceeds "
            f"{args.max_approach_mm + 50.0:.0f} mm and keep a hand on Space."
        )
        phrase = f"START VISUAL SERVO {args.max_approach_mm:.0f}MM"
    else:
        phrase = "START VISUAL SERVO"
    if input(f'Type exactly "{phrase}" to enable torque: ').strip() != phrase:
        print("Confirmation did not match. No movement command was sent.")
        return 0

    runtime.enable_motion()
    stop_state.armed.set()
    if args.fixed_rule:
        from eai_robot.control.visual_servo.fixed_rule_servo import run_fixed_rule
        return run_fixed_rule(runtime, args, stop_state, preview)
    if args.joint_center:
        from eai_robot.control.visual_servo.joint_center import run_joint_center
        return run_joint_center(runtime, detector, args, stop_state, preview)
    print(f"扭矩已接通，等待 {args.torque_settle_s:.1f}s 让机械臂与相机稳定…")
    time.sleep(args.torque_settle_s)
    post_torque_detection = median_detection(runtime, detector, args.feature_samples)
    print(
        f"{args.target} target reacquired after torque-on: ({post_torque_detection.center_x:.1f}, "
        f"{post_torque_detection.center_y:.1f}), radius={post_torque_detection.radius:.1f}"
    )
    jacobian = learn_image_jacobian(
        runtime,
        detector,
        tuple(args.control_axes),
        args.probe_mm / 1000.0,
        args.feature_samples,
        baseline=post_torque_detection,
    )
    depth_calibration: DepthCalibration | None = None
    depth_origin_m = 0.0
    if args.approach:
        print("\nLearning forward direction from apparent ball size...")
        depth_calibration = learn_depth_response(
            runtime,
            detector,
            args.depth_axis,
            args.depth_probe_mm / 1000.0,
            args.feature_samples,
            args.min_radius_change_px,
        )
        assert runtime.command_position is not None
        depth_origin_m = float(runtime.command_position[AXIS_INDEX[args.depth_axis]])
        print(
            f"Approach enabled: target radius={args.target_radius_px:.1f}px, "
            f"maximum forward travel={args.max_approach_mm:.1f}mm"
        )

    stable_count = 0
    tracking_paused = False
    last_seen = time.monotonic()
    next_control = time.perf_counter()
    next_feedback = next_control
    started = next_control
    control_period = 1.0 / args.control_hz
    feedback_period = 1.0 / args.feedback_hz

    while not stop_state.stop_requested.is_set():
        now = time.perf_counter()
        if args.max_runtime_s > 0 and now - started >= args.max_runtime_s:
            print("\nMaximum runtime reached; stopping normally.")
            break

        frame = runtime.read_frame()
        detection, _ = detector.detect(frame)
        status = "TRACKING"

        if now >= next_feedback:
            tracking_error = runtime.tracking_error_deg()
            tracking_paused = tracking_error > args.max_tracking_error_deg
            if tracking_paused:
                status = f"TRACKING PAUSED ({tracking_error:.1f} deg joint error)"
            next_feedback = now + feedback_period

        if detection is None:
            stable_count = 0
            if now - last_seen > 0.8:
                status = "TARGET LOST - HOLDING"
        else:
            last_seen = now
            height, width = frame.shape[:2]
            desired_center = np.asarray([width / 2.0, height / 2.0])
            pixel_error = desired_center - detection.center
            pixel_error_norm = float(np.linalg.norm(pixel_error))
            aligned = bool(np.all(np.abs(pixel_error) <= args.deadband_px))
            approach_progress_m = 0.0
            approach_requested = False
            approach_done = True
            if depth_calibration is not None:
                depth_value = float(
                    runtime.command_position[AXIS_INDEX[depth_calibration.axis_name]]
                )
                approach_progress_m = max(
                    0.0,
                    depth_calibration.approach_sign * (depth_value - depth_origin_m),
                )
                approach_done = (
                    detection.radius >= args.target_radius_px
                    or approach_progress_m >= args.max_approach_mm / 1000.0
                )
                approach_requested = (
                    not approach_done and pixel_error_norm <= args.approach_gate_px
                )

            stable_count = stable_count + 1 if aligned and approach_done else 0
            if stable_count >= args.stable_frames:
                status = "LOCKED"
            elif tracking_paused:
                pass
            elif approach_requested:
                status = (
                    f"APPROACH ex={pixel_error[0]:+.0f} ey={pixel_error[1]:+.0f} "
                    f"r={detection.radius:.1f}px d={approach_progress_m * 1000.0:.1f}mm"
                )
            else:
                status = (
                    f"TRACKING ex={pixel_error[0]:+.0f} ey={pixel_error[1]:+.0f} "
                    f"r={detection.radius:.1f}px"
                )

            if (
                (not aligned or approach_requested)
                and not tracking_paused
                and now >= next_control
            ):
                delta_xyz = np.zeros(3, dtype=float)
                if not aligned:
                    axis_step = damped_image_step(
                        jacobian,
                        pixel_error,
                        gain=args.gain,
                        damping_px_per_m=args.damping_px_per_m,
                        max_step_m=args.max_step_mm / 1000.0,
                    )
                    delta_xyz += axis_delta(tuple(args.control_axes), axis_step)
                if approach_requested and depth_calibration is not None:
                    remaining_m = max(
                        0.0,
                        args.max_approach_mm / 1000.0 - approach_progress_m,
                    )
                    depth_step_m = min(args.approach_step_mm / 1000.0, remaining_m)
                    delta_xyz[AXIS_INDEX[depth_calibration.axis_name]] += (
                        depth_calibration.approach_sign * depth_step_m
                    )

                delta_norm = float(np.linalg.norm(delta_xyz))
                max_step_m = args.max_step_mm / 1000.0
                if delta_norm > max_step_m:
                    delta_xyz *= max_step_m / delta_norm
                proposed = runtime.command_position + delta_xyz
                if runtime.travel_from_start_m(proposed) > args.max_travel_mm / 1000.0:
                    status = "TRAVEL LIMIT - HOLDING"
                else:
                    plan = runtime.move_to(proposed)
                    if not plan.waypoints:
                        status = "IK NO SOLUTION - HOLDING"
                    elif plan.ik_failed:
                        status = "IK PARTIAL RECOVERY"
                next_control = time.perf_counter() + control_period

        print(f"\r{status:45s}", end="", flush=True)
        if preview is not None:
            preview.show(frame, detection, status)

    print()
    return 0


def print_detector_catalogue() -> int:
    """Show what can be used here and what each one would cost.

    A catalogue is the difference between an extensible pipeline and a dead
    end: the operator can see that a detector exists, what it needs installed,
    what evidence it returns and roughly how long it takes, without reading the
    source or hitting a ``ModuleNotFoundError``.
    """
    from eai_robot.perception.perception.registry import available
    from eai_robot.perception.perception.spec import available_devices

    print(f"Devices on this machine: {', '.join(available_devices())}")
    # The install command goes on its own line: a git URL and a quoted pin do
    # not fit a column, and a truncated command is not a command.
    print(f"{'name':16s} {'ready':6s} {'latency':9s} {'evidence':10s} weights")
    for name, entry in available().items():
        print(f"{name:16s} {str(entry['implemented']):6s} "
              f"{entry['latency_budget_s'] * 1000:6.0f} ms "
              f"{entry['evidence']:10s} {str(entry['needs_weights']):8s}")
        print(f"{'':16s} {entry['summary']}")
        print(f"{'':16s} install: {entry['install']}")
    return 0


def main() -> int:
    args = parse_args()
    if args.list_detectors:
        return print_detector_catalogue()
    if not args.urdf.is_file():
        raise FileNotFoundError(f"URDF not found: {args.urdf}")

    detector = (ArucoCenterDetector(args.marker_id, args.dictionary) if args.target == "aruco"
                else BlackBallDetector(black_threshold=args.black_threshold))
    stop_state = StopState()
    runtime = VisionArmRuntime(args, stop_state)
    listener: keyboard.Listener | None = None
    preview: PreviewWindow | None = None
    failed = False
    try:
        runtime.connect(camera_only=not args.execute)
        if not args.local_keys:
            listener = keyboard.Listener(on_press=stop_state.on_press)
            listener.start()
        if args.preview:
            preview = LocalPreview(stop_state) if args.local_keys else PreviewWindow(stop_state)
        if not args.execute:
            stop_state.armed.set()
            return run_detection_only(runtime, detector, preview)

        return run_closed_loop(runtime, detector, args, stop_state, preview)
    except StopRequestedError as exc:
        print(f"\n{exc}；正在停止。")
        return 130 if stop_state.emergency_requested.is_set() else 0
    except KeyboardInterrupt:
        failed = True
        stop_state.emergency_requested.set()
        print("\nCtrl+C received; disabling torque immediately.")
        return 130
    except Exception:
        failed = True
        stop_state.emergency_requested.set()
        raise
    finally:
        if listener is not None:
            listener.stop()
            listener.join(timeout=1.0)
        try:
            if runtime.torque_enabled and not stop_state.emergency_requested.is_set() and not failed:
                if args.joint_center or args.fixed_rule:
                    while True:
                        from eai_robot.control.visual_servo.hold_preview import wait_while_holding
                        response = wait_while_holding(runtime, detector, preview, stop_state)
                        if response != "r":
                            break
                        stop_state.stop_requested.clear()
                        stop_state.resume_requested.clear()
                        if args.fixed_rule:
                            from eai_robot.control.visual_servo.fixed_rule_servo import run_fixed_rule
                            run_fixed_rule(runtime, args, stop_state, preview)
                        else:
                            from eai_robot.control.visual_servo.joint_center import run_joint_center
                            run_joint_center(runtime, detector, args, stop_state, preview)
                        if stop_state.emergency_requested.is_set():
                            break
                else:
                    input("Support the arm, then press ENTER to disable torque.")
        finally:
            runtime.shutdown()
            if preview is not None:
                preview.close()



if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as exc:
        print(f"\nERROR: {exc}", file=sys.stderr)
        raise SystemExit(1) from None
