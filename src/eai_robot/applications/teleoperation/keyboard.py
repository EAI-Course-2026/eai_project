"""Continuous Cartesian keyboard control for the SO-101 follower arm.

Movement keys command the gripper frame in the URDF base coordinate system.
Separate keys adjust wrist roll and gripper opening.
"""

from __future__ import annotations
from eai_robot.config import ROOT

import argparse
import json
import shutil
import sys
import threading
import time
from itertools import product
from pathlib import Path
from typing import Iterable

import numpy as np
from eai_robot.input import keyboard

from eai_robot.hardware.robots.so101 import SO101Follower, make_robot, DEFAULT_CALIBRATION, default_port

from eai_robot.control.kinematics.joint_mapping import (
    ALL_MOTOR_NAMES, ARM_JOINT_NAMES, GRIPPER_NAME, SO101JointMapper, load_sidecar,
)
from eai_robot.control.kinematics.kinematics_backend import create_fk_solver
from eai_robot.control.kinematics.position_ik import DampedLeastSquaresIK
from eai_robot.control.execution.feedback import (
    arm_degrees_from_raw,
    raw_outside_calibration,
    read_raw_motors,
)


DEFAULT_URDF = ROOT / "src/eai_robot/control/kinematics/so101_new_calib.urdf"
MOVEMENT_KEYS = frozenset({"w", "s", "a", "d", "r", "f", "j", "l", "o", "c"})
WRIST_ROLL = "wrist_roll"
WRIST_INDEX = ARM_JOINT_NAMES.index(WRIST_ROLL)
WRIST_SPEED_DEG_S = 12.0
FOLLOWING_SCALE_DEG = 2.0
COUNT_STEP_CHANGE_COST_M = 0.00035
GRIPPER_CLOSE_LEAD_COUNTS = 8
GRIPPER_HOLD_COUNTS = 2
GRIPPER_CONTACT_GAP_COUNTS = 5
GRIPPER_CONTACT_PROGRESS_COUNTS = 2
GRIPPER_CONTACT_SECONDS = 0.20


def direction_from_keys(keys: Iterable[str]) -> np.ndarray:
    """Return a unit Cartesian direction in the URDF base frame."""
    pressed = set(keys)
    direction = np.array(
        [
            float("w" in pressed) - float("s" in pressed),
            float("a" in pressed) - float("d" in pressed),
            float("r" in pressed) - float("f" in pressed),
        ],
        dtype=float,
    )
    norm = float(np.linalg.norm(direction))
    return direction / norm if norm > 0 else direction


def read_motion_feedback(robot, mapper, command_q, goal_readback=None, command_raw=None):
    """Verify actuator state and accepted goals, then return encoder feedback."""
    if command_raw is None:
        command_raw = {name: mapper.urdf_degrees_to_raw(name, angle)
                       for name, angle in zip(ARM_JOINT_NAMES, command_q, strict=True)}
    raw = read_raw_motors(robot, tuple(command_raw))
    for name, expected in command_raw.items():
        torque = robot.bus.read("Torque_Enable", name, normalize=False)
        if torque != 1:
            raise RuntimeError(f"{name}: torque feedback is {torque}; motion stopped")
        accepted = robot.bus.read("Goal_Position", name, normalize=False)
        # Degree/normalized conversions can differ by one encoder count through
        # floating-point truncation, especially for the initial raw hold.
        if abs(accepted - expected) > 1:
            raise RuntimeError(
                f"{name}: goal was not accepted: sent raw={expected}, "
                f"readback={accepted}, actual={raw[name]}; motion stopped"
            )
        if goal_readback is not None:
            calibration = mapper.calibration[name]
            if not calibration.range_min <= accepted <= calibration.range_max:
                raise RuntimeError(f"{name}: goal readback {accepted} is outside calibration")
            goal_readback[name] = accepted
    return raw


def startup_hold_counts(mapper, raw):
    outside = raw_outside_calibration(mapper, raw)
    if outside:
        details = ", ".join(
            f"{name}={raw[name]} "
            f"(range {mapper.calibration[name].range_min}..{mapper.calibration[name].range_max})"
            for name in outside
        )
        raise RuntimeError(f"Start feedback exceeds calibration tolerance: {details}")
    # Match the follower's hold target when feedback is just past an endpoint.
    goals = {}
    for name, position in raw.items():
        calibration = mapper.calibration[name]
        goals[name] = max(calibration.range_min, min(calibration.range_max, position))
    return goals


class EncoderJog:
    """Choose nearby integer servo targets using the TCP error after quantization."""

    def __init__(self, mapper, fk):
        self.mapper = mapper
        self.fk = fk
        self.minimum = np.array([mapper.calibration[name].range_min for name in ARM_JOINT_NAMES])
        self.maximum = np.array([mapper.calibration[name].range_max for name in ARM_JOINT_NAMES])
        self.origin = arm_degrees_from_raw(mapper, dict(zip(ARM_JOINT_NAMES, map(int, self.minimum))))
        upper_angles = arm_degrees_from_raw(mapper, dict(zip(ARM_JOINT_NAMES, map(int, self.maximum))))
        self.degrees_per_count = (upper_angles - self.origin) / (self.maximum - self.minimum)
        self.corners = np.array(list(product((False, True), repeat=len(ARM_JOINT_NAMES))))

    def select(self, step, current_angles, lower_deg, upper_deg, max_joint_step_deg, previous_count_step=None):
        lower_deg = np.maximum(lower_deg, current_angles - max_joint_step_deg)
        upper_deg = np.minimum(upper_deg, current_angles + max_joint_step_deg)
        endpoints = (np.stack((lower_deg, upper_deg)) - self.origin) / self.degrees_per_count + self.minimum
        lower = np.maximum(self.minimum, np.ceil(endpoints.min(axis=0) - 1e-9)).astype(int)
        upper = np.minimum(self.maximum, np.floor(endpoints.max(axis=0) + 1e-9)).astype(int)
        counts = (step.joint_degrees - self.origin) / self.degrees_per_count + self.minimum
        floor = np.clip(np.floor(counts).astype(int), lower, upper)
        ceiling = np.clip(np.ceil(counts).astype(int), lower, upper)
        candidates = np.unique(np.where(self.corners, ceiling, floor), axis=0)
        current_counts = np.rint((current_angles - self.origin) / self.degrees_per_count + self.minimum)
        expected_counts = current_counts if previous_count_step is None else current_counts + previous_count_step

        best_cost = float("inf")
        for raw in candidates:
            angles = self.origin + (raw - self.minimum) * self.degrees_per_count
            position = self.fk.forward_kinematics(angles)[:3, 3]
            error = position - step.achieved_position
            cost = float(error @ error)
            if previous_count_step is not None:
                step_change = (raw - expected_counts) * COUNT_STEP_CHANGE_COST_M
                cost += float(step_change @ step_change)
            if cost < best_cost:
                best_cost = cost
                best_raw, best_position = raw, position
        return dict(zip(ARM_JOINT_NAMES, map(int, best_raw), strict=True)), best_position

    def wrist_count(self, degrees, lower_deg, upper_deg):
        index = WRIST_INDEX
        origin = self.origin[index]
        scale = self.degrees_per_count[index]
        offset = self.minimum[index]
        endpoints = sorted(((lower_deg - origin) / scale + offset, (upper_deg - origin) / scale + offset))
        low = max(offset, int(np.ceil(endpoints[0] - 1e-9)))
        high = min(self.maximum[index], int(np.floor(endpoints[1] + 1e-9)))
        requested = round((degrees - origin) / scale + offset)
        return int(np.clip(requested, low, high))

    def action(self, counts):
        # The bus truncates within each count bin. Encode its midpoint to avoid
        # floating-point round trips landing one count below the chosen goal.
        return {f"{name}.pos": self.mapper.raw_to_normalized(name, count + 0.5)
                for name, count in counts.items()}


class JogDynamics:
    """Shape velocity and use the measured following error during a jog."""

    def __init__(self, period_s, ramp_s, following_scale_deg):
        self.speed_increment = 1.0 if ramp_s == 0 else min(1.0, period_s / ramp_s)
        self.following_scale_deg = following_scale_deg
        self.error = np.zeros(len(ARM_JOINT_NAMES))
        self.settled_error = self.error.copy()
        self.reset()

    def reset(self):
        self.direction = None
        self.speed_fraction = 0.0
        self.preferred_step = None
        self.previous_count_step = np.zeros(len(ARM_JOINT_NAMES))

    def observe(self, commanded, measured, *, settled=False):
        self.error = commanded - measured
        if settled:
            self.settled_error = self.error.copy()

    def update(self, direction):
        if not np.array_equal(direction, self.direction):
            self.reset()
            self.direction = direction.copy()
        previous_speed = self.speed_fraction
        # Existing holding error is not necessarily movement lag.
        dynamic_error = (self.error - self.settled_error) / self.following_scale_deg
        requested_fraction = 1 / np.hypot(1, np.max(np.abs(dynamic_error)))
        self.speed_fraction += float(np.clip(requested_fraction - self.speed_fraction,
                                             -self.speed_increment, self.speed_increment))
        weights = 1 + np.square(self.error / self.following_scale_deg)
        preferred = self.preferred_step
        if preferred is not None and self.speed_fraction < previous_speed:
            preferred = preferred * (self.speed_fraction / previous_speed)
        return self.speed_fraction, weights, preferred


class GripperJog:
    """Use a bounded closing lead and latch contact until the operator opens."""

    def __init__(self, mapper, initial, reversed_direction, speed_pct_s, period_s):
        closed = mapper.normalized_to_raw(GRIPPER_NAME, 100 if reversed_direction else 0)
        opened = mapper.normalized_to_raw(GRIPPER_NAME, 0 if reversed_direction else 100)
        self.closed = closed
        self.open_sign = 1 if opened > closed else -1
        self.span = abs(opened - closed)
        self.step = self.span * speed_pct_s * period_s / 100
        self.target = self.opening(initial)
        self.phase = "idle"
        self.progress = None

    def opening(self, count):
        return max(0, min(self.span, self.open_sign * (count - self.closed)))

    def needs_position(self, direction):
        return (self.phase == "closing"
                or direction < 0 and self.phase != "holding"
                or direction > 0 and self.phase != "opening")

    def update(self, direction, position, now):
        measured = self.opening(position)
        if direction > 0:
            if self.phase != "opening":
                self.target = max(self.target, measured)
            self.phase = "opening"
            self.progress = None
            self.target = min(self.span, self.target + self.step)
        elif self.phase != "holding":
            if direction < 0 and self.phase != "closing":
                self.phase = "closing"
                self.progress = (now, measured)
            if self.phase == "closing":
                gap = measured - self.target
                since, previous = self.progress
                if gap < GRIPPER_CONTACT_GAP_COUNTS or abs(measured - previous) > GRIPPER_CONTACT_PROGRESS_COUNTS:
                    self.progress = (now, measured)
                elif now - since >= GRIPPER_CONTACT_SECONDS:
                    self.phase = "holding"
                    self.target = max(0, measured - GRIPPER_HOLD_COUNTS)
                if self.phase == "closing":
                    requested = self.target - self.step if direction < 0 else self.target
                    self.target = max(0, requested, measured - GRIPPER_CLOSE_LEAD_COUNTS)
                    if not direction and gap < GRIPPER_CONTACT_GAP_COUNTS:
                        self.phase = "idle"
            elif self.phase == "opening":
                self.phase = "idle"
        return self.closed + self.open_sign * round(self.target)


class KeyboardState:
    def __init__(self) -> None:
        self._pressed: set[str] = set()
        self._lock = threading.Lock()
        self.quit_requested = threading.Event()
        self.emergency_requested = threading.Event()

    def on_press(self, key: keyboard.Key | keyboard.KeyCode) -> bool | None:
        if key == keyboard.Key.space:
            self.emergency_requested.set()
            self.quit_requested.set()
            return False
        if key == keyboard.Key.esc:
            self.quit_requested.set()
            return False

        char = getattr(key, "char", None)
        if char is None:
            return None
        char = char.lower()
        if char == "q":
            self.quit_requested.set()
            return False
        if char in MOVEMENT_KEYS:
            with self._lock:
                self._pressed.add(char)
        return None

    def on_release(self, key: keyboard.Key | keyboard.KeyCode) -> None:
        char = getattr(key, "char", None)
        if char is None:
            return
        with self._lock:
            self._pressed.discard(char.lower())

    def snapshot(self) -> set[str]:
        with self._lock:
            return self._pressed.copy()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Keyboard Cartesian control for SO-101.")
    parser.add_argument("--port", default=default_port())
    parser.add_argument("--robot-id", default="scs215_so101")
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION)
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument("--speed-mm-s", type=float, default=50.0,
                        help="Requested Cartesian speed in mm/s (default: %(default)g)")
    parser.add_argument("--control-hz", type=float, default=20.0)
    parser.add_argument("--max-joint-step-deg", type=float, default=5.0)
    parser.add_argument("--joint-margin-deg", type=float, default=2.0)
    parser.add_argument("--feedback-hz", type=float, default=2.0)
    parser.add_argument("--max-tracking-error-deg", type=float, default=12.0)
    parser.add_argument("--ramp-s", type=float, default=0.15,
                        help="Seconds to ramp up after pressing a direction (default: %(default)g)")
    parser.add_argument("--gripper-speed-pct-s", type=float, default=30.0,
                        help="Gripper travel in percent of calibrated range per second (default: %(default)g)")
    parser.add_argument("--gripper-reversed", action="store_true",
                        help="Use the low end of the normalized gripper range as open")
    parser.add_argument("--trace", type=Path, help="Write local JSONL telemetry for this run")
    args = parser.parse_args()

    if not 2.0 <= args.speed_mm_s <= 50.0:
        parser.error("--speed-mm-s must be within 2..50")
    if not 5.0 <= args.control_hz <= 30.0:
        parser.error("--control-hz must be within 5..30")
    if not 1.0 <= args.max_joint_step_deg <= 10.0:
        parser.error("--max-joint-step-deg must be within 1..10")
    if not 0.5 <= args.joint_margin_deg <= 10.0:
        parser.error("--joint-margin-deg must be within 0.5..10")
    if not 0.5 <= args.feedback_hz <= 5.0:
        parser.error("--feedback-hz must be within 0.5..5")
    if not 3.0 <= args.max_tracking_error_deg <= 30.0:
        parser.error("--max-tracking-error-deg must be within 3..30")
    if not 0.0 <= args.ramp_s <= 1.0:
        parser.error("--ramp-s must be within 0..1")
    if not 0.0 < args.gripper_speed_pct_s <= 100.0:
        parser.error("--gripper-speed-pct-s must be within (0, 100]")
    return args


def print_controls() -> None:
    print("\n键盘遥操 · 方向以机械臂基座为准")
    print("  W/S 前后，A/D 左右，R/F 上下。松开方向键后保持目标。")
    print(f"  J/L 独立滚转腕部（−/+，{WRIST_SPEED_DEG_S:g}°/s）。转腕时暂停 XYZ，平移保持腕角。")
    print("  按住 C 闭合，检测到接触后进入夹持；按 O 张开并解除夹持。")
    print("  G 和 J5 显示目标 / 编码器读数。Q 或 Esc 停止，托稳后按 Enter 释放扭矩。")
    print("  空格急停并立即释放扭矩。")


def format_status(command_position, measured_position, tracking_error, columns=None, gripper=None, holding=False,
                  wrist=None):
    command = ",".join(f"{value * 1000:.1f}" for value in command_position)
    measured = ",".join(f"{value * 1000:.1f}" for value in measured_position)
    line = f"cmd ({command}) FK ({measured}) mm | err {tracking_error:.2f}°"
    if wrist is not None:
        line = f"J5 {wrist[0]:.1f}/{wrist[1]:.1f}° | {line}"
    if gripper is not None:
        hold = " HOLD" if holding else ""
        line = f"G {gripper[0]:.0f}/{gripper[1]:.0f}%{hold} | {line}"
    if columns is None or len(line) < columns:
        return line
    return (line[:max(0, columns - 4)] + "...") if columns > 3 else ""


def run_controller(args: argparse.Namespace, trace=None) -> int:
    fk, fk_backend = create_fk_solver(args.urdf)
    control_period = 1.0 / args.control_hz
    feedback_period = 1.0 / args.feedback_hz
    cartesian_step_m = (args.speed_mm_s / 1000.0) * control_period
    wrist_step_deg = WRIST_SPEED_DEG_S * control_period
    ik = DampedLeastSquaresIK(fk, joint_margin_deg=args.joint_margin_deg)
    dynamics = JogDynamics(control_period, args.ramp_s, FOLLOWING_SCALE_DEG)
    interior_lower, interior_upper = ik.lower_deg.copy(), ik.upper_deg.copy()

    robot = make_robot(args.port, args.robot_id, calibration_path=args.calibration)
    if not robot.calibration:
        raise FileNotFoundError(f"No calibration found at {robot.calibration_fpath}")
    mapper = SO101JointMapper(robot.calibration, **load_sidecar(args.calibration))
    issues = mapper.validate()
    errors = [issue for issue in issues if issue.level == "ERROR"]
    if errors:
        details = "; ".join(f"{issue.level} {issue.joint}: {issue.message}" for issue in errors)
        raise RuntimeError(f"Calibration check failed: {details}")
    for issue in issues:
        print(f"Calibration {issue.level}: {issue.joint}: {issue.message}")
    encoder = EncoderJog(mapper, fk)

    state = KeyboardState()
    listener: keyboard.Listener | None = None
    torque_enabled = False
    robot.bus.connect(handshake=False)

    try:
        robot.bus.port_handler.clearPort()
        time.sleep(0.10)
        torque = {
            name: robot.bus.read("Torque_Enable", name, normalize=False)
            for name in ALL_MOTOR_NAMES
        }
        if any(torque.values()):
            details = ", ".join(f"{name}={value}" for name, value in torque.items())
            raise RuntimeError(
                "Existing arm torque is enabled: " + details
                + ". Support the arm and release torque in the previous controller, "
                "then disconnect it. No goal positions were written."
            )
        print("Torque preflight: all six motors are off.")
        raw = read_raw_motors(robot, ALL_MOTOR_NAMES)
        hold = startup_hold_counts(mapper, raw)
        command_q = arm_degrees_from_raw(mapper, hold)
        command_position = fk.forward_kinematics(command_q)[:3, 3]

        print(f"FK backend: {fk_backend}")
        print("IK backend: numpy-dls-differential-ik")
        print(f"Start TCP xyz (mm): {np.round(command_position * 1000.0, 2)}")
        print(f"Control rate: {args.control_hz:.1f} Hz")
        print(f"Cartesian speed: {args.speed_mm_s:.1f} mm/s")
        print(f"Gripper speed: {args.gripper_speed_pct_s:.1f}% of calibrated travel per second")
        print_controls()

        phrase = "START KEYBOARD CONTROL"
        if input(f'\n托稳机械臂，确认工作区净空后输入 {phrase} 启用扭矩：').strip() != phrase:
            print("确认文字不匹配，扭矩未启用。")
            return 0

        # Confirmation may take time while the supported, unpowered arm moves.
        # Refresh the pose before starting. The Robot performs the torque/status
        # checks and seeds goals itself; never write goals before those checks.
        raw = read_raw_motors(robot, ALL_MOTOR_NAMES)
        hold = startup_hold_counts(mapper, raw)
        robot.enable_motion(list(ALL_MOTOR_NAMES))
        torque_enabled = True
        command_raw = {}
        measured_raw = read_motion_feedback(robot, mapper, None, goal_readback=command_raw, command_raw=hold)
        command_q = arm_degrees_from_raw(mapper, command_raw)
        wrist_target = command_q[WRIST_INDEX]
        gripper_jog = GripperJog(mapper, command_raw[GRIPPER_NAME], args.gripper_reversed,
                                 args.gripper_speed_pct_s, control_period)
        command_position = fk.forward_kinematics(command_q)[:3, 3]
        measured_q = arm_degrees_from_raw(mapper, measured_raw)
        print("Torque and goal readback verified on motors ID 1-6.")

        listener = keyboard.Listener(on_press=state.on_press, on_release=state.on_release)
        listener.start()
        print("键盘遥操已启用。")

        next_tick = time.perf_counter()
        trace_start = next_tick
        last_motion = next_tick
        next_feedback = next_tick + feedback_period
        next_status = next_tick
        interactive = sys.stdout.isatty()
        last_status = None
        tracking_paused = False
        blocked_direction = None
        dynamics.observe(command_q, measured_q, settled=True)
        tracking_error = float(np.max(np.abs(measured_q - command_q)))
        if trace is not None:
            trace.write(json.dumps({
                "event": "start", "control_hz": args.control_hz, "feedback_hz": args.feedback_hz,
                "speed_mm_s": args.speed_mm_s, "ramp_s": args.ramp_s, "goal_counts": command_raw,
                "wrist_speed_deg_s": WRIST_SPEED_DEG_S,
                "following_scale_deg": FOLLOWING_SCALE_DEG,
                "gripper_speed_pct_s": args.gripper_speed_pct_s, "gripper_reversed": args.gripper_reversed,
                "gripper_close_lead_counts": GRIPPER_CLOSE_LEAD_COUNTS,
                "gripper_hold_counts": GRIPPER_HOLD_COUNTS,
                "pre_enable_position_counts": raw, "position_counts": measured_raw,
                "goal_tcp_mm": (command_position * 1000).tolist(),
            }) + "\n")

        while not state.quit_requested.is_set():
            now = time.perf_counter()
            keys = state.snapshot()
            wrist_direction = int("l" in keys) - int("j" in keys)
            direction = np.zeros(3) if wrist_direction else direction_from_keys(keys)
            translating = bool(np.any(direction))
            moving = translating or bool(wrist_direction)
            feedback_counts = None
            goal_readback = {} if trace is not None and now >= next_feedback else None
            step = None
            work_ms = {}
            sent = False
            sampled_positions = {}
            sampled_goals = None
            speed_fraction = 0.0
            targets = command_raw.copy()

            if now >= next_feedback:
                measured_raw = read_motion_feedback(robot, mapper, command_q, goal_readback, command_raw)
                feedback_counts = measured_raw
                if trace is not None:
                    work_ms["feedback"] = (time.perf_counter() - now) * 1000
                measured_q = arm_degrees_from_raw(mapper, measured_raw)
                dynamics.observe(arm_degrees_from_raw(mapper, command_raw), measured_q,
                                 settled=not moving and now - last_motion >= 0.5)
                tracking_error = float(np.max(np.abs(measured_q - command_q)))
                tracking_paused = tracking_error > args.max_tracking_error_deg
                if tracking_paused:
                    print(
                        f"\nTracking paused: maximum joint error {tracking_error:.2f} deg",
                        flush=True,
                    )
                    last_status = None
                next_feedback = now + feedback_period

            current_angles = arm_degrees_from_raw(mapper, command_raw)
            wrist_angle = current_angles[WRIST_INDEX]
            if translating and not tracking_paused:
                if not np.array_equal(direction, dynamics.direction):
                    command_q = current_angles
                ik.lower_deg = np.minimum(interior_lower, current_angles)
                ik.upper_deg = np.maximum(interior_upper, current_angles)
                # The same bounds also pin the integer servo target in EncoderJog.
                ik.lower_deg[WRIST_INDEX] = ik.upper_deg[WRIST_INDEX] = wrist_angle
                started = time.perf_counter() if trace is not None else 0.0
                speed_fraction, weights, preferred = dynamics.update(direction)
                step = ik.differential_step(
                    command_q, direction * (cartesian_step_m * speed_fraction), args.max_joint_step_deg,
                    joint_weights=weights, preferred_step_deg=preferred,
                )
                if trace is not None:
                    work_ms["ik"] = (time.perf_counter() - started) * 1000
                warning = None if step.success else step.message

                if step.success:
                    started = time.perf_counter() if trace is not None else 0.0
                    arm_targets, target_position = encoder.select(
                        step, current_angles, ik.lower_deg, ik.upper_deg, args.max_joint_step_deg,
                        previous_count_step=dynamics.previous_count_step,
                    )
                    if trace is not None:
                        work_ms["quantization"] = (time.perf_counter() - started) * 1000
                    targets.update(arm_targets)
                    dynamics.previous_count_step = np.array(
                        [targets[name] - command_raw[name] for name in ARM_JOINT_NAMES]
                    )
                    dynamics.preferred_step = step.joint_degrees - command_q
                    command_q = step.joint_degrees
                    command_position = target_position
                else:
                    dynamics.preferred_step = None
                    dynamics.previous_count_step.fill(0)

                if warning and blocked_direction != tuple(direction):
                    print(f"\n{warning}", flush=True)
                    last_status = None
                blocked_direction = tuple(direction) if warning else None
            else:
                dynamics.reset()
                blocked_direction = None

            if wrist_direction and not tracking_paused:
                lower = max(min(interior_lower[WRIST_INDEX], wrist_angle), wrist_angle - args.max_joint_step_deg)
                upper = min(max(interior_upper[WRIST_INDEX], wrist_angle), wrist_angle + args.max_joint_step_deg)
                wrist_target = float(np.clip(wrist_target + wrist_direction * wrist_step_deg, lower, upper))
                targets[WRIST_ROLL] = encoder.wrist_count(wrist_target, lower, upper)
                command_q = arm_degrees_from_raw(mapper, targets)
                command_position = fk.forward_kinematics(command_q)[:3, 3]
            else:
                wrist_target = wrist_angle

            gripper_direction = int("o" in keys) - int("c" in keys)
            gripper_diagnostics = None
            needs_gripper_position = gripper_jog.needs_position(gripper_direction)
            gripper_position = measured_raw[GRIPPER_NAME]
            if needs_gripper_position:
                gripper_position = (feedback_counts[GRIPPER_NAME] if feedback_counts is not None else
                                    robot.bus.read("Present_Position", GRIPPER_NAME, normalize=False,
                                                   num_retry=robot.config.num_read_retries))
                measured_raw = {**measured_raw, GRIPPER_NAME: gripper_position}
            if trace is not None and (needs_gripper_position
                                      or gripper_jog.phase == "holding" and feedback_counts is not None):
                gripper_diagnostics = {
                    "position_counts": gripper_position,
                    "load_raw": robot.bus.read("Present_Load", GRIPPER_NAME, normalize=False,
                                              num_retry=robot.config.num_read_retries),
                    "voltage_v": robot.bus.read("Present_Voltage", GRIPPER_NAME, normalize=False,
                                               num_retry=robot.config.num_read_retries) / 10,
                }
            grip_before = gripper_jog.phase
            targets[GRIPPER_NAME] = gripper_jog.update(gripper_direction, gripper_position, now)
            if gripper_jog.phase == "holding" and grip_before != "holding":
                print("\n已检测到接触，保持夹持。按 O 松开。", flush=True)
                last_status = None

            if targets != command_raw:
                if any(targets[name] != command_raw[name] for name in ARM_JOINT_NAMES):
                    last_motion = now
                started = time.perf_counter() if trace is not None else 0.0
                robot.send_action(encoder.action(targets), on_position_read=sampled_positions.update)
                sent = True
                sampled_goals = command_raw
                measured_raw = sampled_positions
                measured_q = arm_degrees_from_raw(mapper, measured_raw)
                dynamics.observe(current_angles, measured_q)
                command_raw = targets
                if trace is not None:
                    work_ms["send"] = (time.perf_counter() - started) * 1000

            if now >= next_status:
                columns = shutil.get_terminal_size().columns if interactive else None
                measured_position = fk.forward_kinematics(measured_q)[:3, 3]
                gripper = tuple(mapper.raw_to_normalized(GRIPPER_NAME, sample[GRIPPER_NAME])
                                for sample in (command_raw, measured_raw))
                if args.gripper_reversed:
                    gripper = tuple(100 - value for value in gripper)
                wrist = (mapper.raw_to_urdf_degrees(WRIST_ROLL, command_raw[WRIST_ROLL]), measured_q[WRIST_INDEX])
                status = format_status(command_position, measured_position, tracking_error, columns, gripper,
                                       holding=gripper_jog.phase == "holding", wrist=wrist)
                if status != last_status:
                    if interactive:
                        print(f"\r\x1b[2K{status}", end="", flush=True)
                    else:
                        print(status, flush=True)
                    last_status = status
                next_status = now + feedback_period

            if trace is not None:
                trace.write(json.dumps({
                    "event": "tick", "t_s": now - trace_start, "keys": sorted(keys),
                    "goal_counts": command_raw, "position_counts": feedback_counts,
                    "goal_readback_counts": goal_readback, "sent": sent, "tracking_paused": tracking_paused,
                    "pre_send_position_counts": sampled_positions or None,
                    "pre_send_goal_counts": sampled_goals, "speed_fraction": speed_fraction,
                    "continuous_tcp_mm": None if step is None else (step.achieved_position * 1000).tolist(),
                    "goal_tcp_mm": (command_position * 1000).tolist(),
                    "wrist_goal_deg": mapper.raw_to_urdf_degrees(WRIST_ROLL, command_raw[WRIST_ROLL]),
                    "wrist_encoder_deg": float(measured_q[WRIST_INDEX]),
                    "gripper_phase": gripper_jog.phase, "gripper_feedback": gripper_diagnostics,
                    "work_ms": work_ms, "tick_work_ms": (time.perf_counter() - now) * 1000,
                }) + "\n")

            next_tick += control_period
            sleep_time = next_tick - time.perf_counter()
            if sleep_time > 0:
                time.sleep(sleep_time)
            else:
                next_tick = time.perf_counter()

        print()
        if state.emergency_requested.is_set():
            print("已请求急停，立即释放扭矩。")
        else:
            input("已停止遥操。请托稳机械臂，再按 Enter 释放扭矩。")
        return 0
    finally:
        if listener is not None:
            listener.stop()
            listener.join(timeout=1.0)
        if (torque_enabled or robot.torque_touched) and robot.bus.is_connected:
            try:
                robot.bus.disable_torque(list(ALL_MOTOR_NAMES), num_retry=5)
                print("Torque disabled on motors ID 1-6.")
            except Exception as exc:
                print(f"WARNING: could not disable torque: {exc}", file=sys.stderr)
                print("Disconnect servo power immediately.", file=sys.stderr)
        if robot.bus.is_connected:
            robot.bus.disconnect(disable_torque=False)


def main() -> int:
    args = parse_args()
    if not args.urdf.is_file():
        raise FileNotFoundError(f"URDF not found: {args.urdf}")
    if args.trace is None:
        return run_controller(args)
    args.trace.parent.mkdir(parents=True, exist_ok=True)
    with args.trace.open("x", encoding="utf-8") as trace:
        print(f"Writing keyboard telemetry to {args.trace}")
        return run_controller(args, trace)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nInterrupted. Torque shutdown is handled by the controller.", file=sys.stderr)
        raise SystemExit(130) from None
    except Exception as exc:
        print(f"\nERROR: {exc}", file=sys.stderr)
        raise SystemExit(1) from None
