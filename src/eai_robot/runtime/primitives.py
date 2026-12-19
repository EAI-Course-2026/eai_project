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


def gap_target(data, mm, current):
    if type(mm) not in (float, int) or not np.isfinite(mm):
        raise ValueError("invalid opening")
    for name, sign in (("张开", 1), ("合拢", -1)):
        gaps, counts = np.asarray(data[name]["gap_raw"], dtype=float).T
        if (not np.isfinite([gaps, counts]).all() or not np.all(np.diff(gaps)>0)
                or not np.all(np.diff(counts)>0)):
            raise ValueError("invalid gripper calibration")
        if gaps[0] <= mm <= gaps[-1]:
            raw = round(float(np.interp(mm, gaps, counts)))
            if sign*(raw-current) >= 0:
                return raw
    raise ValueError("opening outside directional calibration")


def gripper(service, args):
    cal = service.calibration["gripper"]
    goals = dict(service.arm.backend.last_goals)
    if set(args) == {"opening_mm"}:
        path = service.calibration_path.with_suffix(".gap.json")
        raw = gap_target(json.loads(path.read_text()), args["opening_mm"], service.arm.positions()[6])
    elif set(args) == {"ratio"} and type(args["ratio"]) in (float, int):
        raw = cal.position(args["ratio"], service.cartesian.margin)
    else:
        raise ValueError("specify opening_mm or ratio")
    low, high = cal.bounds(service.cartesian.margin)
    if not low <= raw <= high:
        raise ValueError("gripper target outside travel")
    return goals, raw


def plan_goto(service, args, start):
    if set(args) - {"xyz", "speed", "pitch", "roll", "grasp_yaw", "path", "tcp"}:
        raise ValueError("invalid goto arguments")
    xyz = vector(args.get("xyz"), "XYZ", 1000)
    velocity = speed(args.get("speed", 10))
    path = args.get("path", "line")
    tcp = args.get("tcp", "fixed_finger_tip")
    if path not in ("line", "joint") or tcp not in ("fixed_finger_tip", "gripper_frame_link"):
        raise ValueError("invalid path or TCP")
    desk = service.cartesian
    previous = service.attitude
    if not previous or previous[0] != service._lease:
        attitude = Attitude.measured(desk.angles(start))
    else:
        attitude = previous[1]
    attitude = attitude.update(args.get("pitch"), args.get("roll"), args.get("grasp_yaw"))
    offset = service.tip if tcp == "fixed_finger_tip" else np.zeros(3)
    ik = PoseIK(desk.fk, offset, service.table)
    plan = ik.plan(desk, start, xyz, attitude, velocity, PERIOD, path, service._motion_guard)
    raw = start
    for q in plan.joint_path:
        service._motion_guard()
        raw = desk.raw_targets(q, raw)
        service.check_table(q)
        service.check_table(desk.angles(raw))
    return plan, velocity, ik, attitude


def configure_geometry(service):
    station = getattr(service, "workstation", None) or load_workstation()
    service.workstation = station
    tip = None
    if station.robot is not None and station.robot.tcp_offset_mm is not None:
        joints = station.robot.joints_calibration
        if joints is None or joints.resolve() == service.calibration_path.resolve():
            tip = list(station.robot.tcp_offset_mm)
    if tip is None:
        sidecar = service.calibration_path.with_suffix(".zero.json")
        data = json.loads(sidecar.read_text()) if sidecar.exists() else {}
        tip = data.get("fixed_finger_tip_mm")
    service.tip = tip
    service.table = station.frame_transform("table", "base_B")
