"""Motion primitives run exclusively on the broker device worker."""
import json
import time
from threading import current_thread

import numpy as np

from eai_robot.calibration.servo import anchors
from eai_robot.calibration.workstation import load_workstation
from eai_robot.config import ROOT, load_config
from eai_robot.control.planning.cartesian import PERIOD, speed, vector
from eai_robot.control.reset.reset import ResetSkill
from eai_robot.core.contracts import JOINTS
from eai_robot.geometry.pose_ik import Attitude, PoseIK
from .execution.arm import MotionPaused


class ReadyAdapter:
    """Adapt ResetSkill's raw reads and normalized writes to one serial owner."""
    def __init__(self, service):
        self.service = service
        self.robot = self.bus = self
        self.calibration = service.calibration

    def _thread(self):
        if current_thread() is not self.service.worker:
            raise RuntimeError("not device owner")
        self.service._motion_guard()

    def read(self, register, name, **kwargs):
        self._thread()
        return self.service.arm.backend.read(self.calibration[name].id, register)

    def send(self, command, before_write):
        self._thread()
        goals = {}
        for name, value in zip(JOINTS, command, strict=True):
            cal = self.calibration[name]
            ratio = value/100 if name == "gripper" else (value+100)/200
            goals[cal.id] = cal.position(float(ratio))
        before_write()
        self.service.arm.backend.sync_positions(goals)
        self.service.arm._verify_goals(goals)
        self.service._set(targets=goals)
        return goals


def ready_anchor(service):
    config = load_config()
    settings = config.get("teleop", {})
    if (settings.get("leader", "arm_01"), settings.get("follower", "arm_02")) != ("arm_01", "arm_02"):
        raise ValueError("Ready requires arm B")
    arms = [dict(config["arms"][role]) for role in ("arm_01", "arm_02")]
    for arm in arms:
        arm["calibration"] = ROOT / arm["calibration"]
    if arms[1]["calibration"].resolve() != service.calibration_path.resolve():
        raise ValueError("Ready calibration mismatch")
    return anchors.reference(anchors.inspect(ROOT/"local/ready/ready-v2.json", settings, arms))


def home(service, anchor):
    def poll(delay):
        service.pause_event.wait(delay)
        service._motion_guard()
    trace = service.trace_dir / f"ready-{time.time_ns()}.jsonl"
    ResetSkill(ReadyAdapter(service), anchor, compensate=True).reset(read_key=poll, trace=trace)
    service._refresh()
    service._set(motion_state="reached", homed=True)


def _gap_curve(data, name):
    gaps, counts = np.asarray(data[name]["gap_raw"], dtype=float).T
    if (len(gaps) < 2 or not np.isfinite([gaps, counts]).all()
            or not np.all(np.diff(gaps) > 0) or not np.all(np.diff(counts) > 0)):
        raise ValueError("invalid gripper calibration")
    return gaps, counts


def _directional_gap_target(data, mm, current):
    if type(mm) not in (float, int) or not np.isfinite(mm):
        raise ValueError("invalid opening")
    for name, sign in (("张开", 1), ("合拢", -1)):
        gaps, counts = _gap_curve(data, name)
        if gaps[0] <= mm <= gaps[-1]:
            raw = round(float(np.interp(mm, gaps, counts)))
            if sign*(raw-current) >= 0:
                return raw, (gaps, counts)
    raise ValueError("opening outside directional calibration")


def gap_target(data, mm, current):
    return _directional_gap_target(data, mm, current)[0]


def gripper(service, args, current):
    cal = service.calibration["gripper"]
    goals = dict(service.arm.backend.last_goals)
    path = service.calibration_path.with_suffix(".gap.json")
    if set(args) == {"opening_mm"}:
        raw, curve = _directional_gap_target(json.loads(path.read_text()), args["opening_mm"], current)
    elif set(args) == {"ratio"} and type(args["ratio"]) in (float, int):
        raw = cal.position(args["ratio"], service.cartesian.margin)
        curve = None
        if raw != current:
            direction = "合拢" if cal.ratio(raw) < cal.ratio(current) else "张开"
            try:
                curve = _gap_curve(json.loads(path.read_text()), direction)
            except (OSError, ValueError, KeyError, TypeError):
                pass  # A ratio command does not require a millimeter calibration.
    else:
        raise ValueError("specify opening_mm or ratio")
    low, high = cal.bounds(service.cartesian.margin)
    if not low <= raw <= high:
        raise ValueError("gripper target outside travel")
    return goals, raw, curve


def measured_opening(raw, curve):
    if curve is not None:
        gaps, counts = curve
        if counts[0] <= raw <= counts[-1]:
            return float(np.interp(raw, counts, gaps))
    return None


DEFAULT_GRASP_OFFSET_FROM_TIP_MM = (0.0, -11.5, -6.0)
AUTO_PITCH_CANDIDATES = (75.0, 60.0, 45.0, 35.0)


def _solve_and_validate(service, desk, ik, start, xyz, attitude, velocity, path):
    plan = ik.plan(desk, start, xyz, attitude, velocity, PERIOD, path, service._motion_guard)
    raw = start
    for q in plan.joint_path:
        service._motion_guard()
        raw = desk.raw_targets(q, raw)
        service.check_table(q)
        service.check_table(desk.angles(raw))
    return plan


def plan_goto(service, args, start):
    if set(args) - {"xyz", "speed", "pitch", "roll", "grasp_yaw", "path", "tcp"}:
        raise ValueError("invalid goto arguments")
    xyz = vector(args.get("xyz"), "XYZ", 1000)
    velocity = speed(args.get("speed", 10))
    path = args.get("path", "line")
    tcp = args.get("tcp", "grasp_center")
    if path not in ("line", "joint") or tcp not in ("grasp_center", "fixed_finger_tip", "gripper_frame_link"):
        raise ValueError("invalid path or TCP")
    desk = service.cartesian
    previous = service.attitude
    if not previous or previous[0] != service._lease:
        base = Attitude.measured(desk.angles(start))
    else:
        base = previous[1]
    if tcp == "grasp_center":
        offset = getattr(service, "grasp_center", None)
        if offset is None and service.tip is not None:
            offset = (np.asarray(service.tip, dtype=float) + np.asarray(DEFAULT_GRASP_OFFSET_FROM_TIP_MM, dtype=float)).tolist()
    elif tcp == "fixed_finger_tip":
        offset = service.tip
    else:
        offset = np.zeros(3)
    ik = PoseIK(desk.fk, offset, service.table)

    # When caller omits --pitch (and --grasp-yaw), automatically pick the steepest
    # reachable pitch for the 5-axis SO-101 arm rather than locking a fixed angle.
    if args.get("pitch") is None and args.get("grasp_yaw") is None:
        roll = args.get("roll")
        rot = base.rotation if roll is None else roll
        candidates = []
        for p in (*AUTO_PITCH_CANDIDATES, float(base.pitch)):
            if all(abs(p - seen) > 0.5 for seen in candidates):
                candidates.append(p)
        paths = (path, "joint") if path == "line" else (path,)
        last_exc = None
        for cand_path in paths:
            for cand_pitch in candidates:
                cand_att = Attitude(cand_pitch, rot, False)
                try:
                    plan = _solve_and_validate(
                        service, desk, ik, start, xyz, cand_att, velocity, cand_path
                    )
                    return plan, velocity, ik, cand_att
                except ValueError as exc:
                    last_exc = exc
        raise last_exc or ValueError("unreachable five-axis pose")

    attitude = base.update(args.get("pitch"), args.get("roll"), args.get("grasp_yaw"))
    try:
        plan = _solve_and_validate(service, desk, ik, start, xyz, attitude, velocity, path)
        return plan, velocity, ik, attitude
    except ValueError as exc:
        # Suggest a reachable pitch if the target XYZ is reachable at a shallower angle.
        if args.get("pitch") is not None and args.get("grasp_yaw") is None:
            suggested = None
            for cand_pitch in AUTO_PITCH_CANDIDATES:
                if abs(cand_pitch - float(attitude.pitch)) < 0.5:
                    continue
                try:
                    _solve_and_validate(
                        service, desk, ik, start, xyz,
                        Attitude(cand_pitch, attitude.rotation, False),
                        velocity, path,
                    )
                    suggested = int(cand_pitch)
                    break
                except ValueError:
                    continue
            if suggested is not None:
                raise ValueError(
                    f"{exc} (reachable with --pitch {suggested} or omit --pitch)"
                ) from exc
        raise


def configure_geometry(service):
    station = getattr(service, "workstation", None) or load_workstation()
    service.workstation = station
    tip = None
    if station.robot is not None and station.robot.tcp_offset_mm is not None:
        joints = station.robot.joints_calibration
        if joints is None or joints.resolve() == service.calibration_path.resolve():
            tip = list(station.robot.tcp_offset_mm)
    sidecar = service.calibration_path.with_suffix(".zero.json")
    data = json.loads(sidecar.read_text()) if sidecar.exists() else {}
    if tip is None:
        tip = data.get("fixed_finger_tip_mm")
    service.tip = tip
    grasp_center = data.get("grasp_center_mm")
    if grasp_center is None and tip is not None:
        grasp_center = (
            np.asarray(tip, dtype=float) + np.asarray(DEFAULT_GRASP_OFFSET_FROM_TIP_MM, dtype=float)
        ).tolist()
    service.grasp_center = grasp_center
    if grasp_center is not None and hasattr(service, "_cart_set"):
        service._cart_set(tcp="grasp_center")
    service.table = station.frame_transform("table", "base_B")
