"""SO101 five-axis pose targets. Linear units mm, angular units degrees."""
from dataclasses import dataclass
from math import ceil

import numpy as np

from .cartesian_planner import CartesianPlan, CartesianWaypoint
from .position_ik import joint_limits_arrays


@dataclass(frozen=True)
class Attitude:
    pitch: float
    rotation: float
    yaw: bool = False

    @classmethod
    def measured(cls, q):
        # Parallel pitch axes. Tool +Z points opposite the URDF wrist_roll axis.
        return cls(float(sum(q[1:4])), -float(q[4]))

    def update(self, pitch=None, roll=None, grasp_yaw=None):
        if roll is not None and grasp_yaw is not None:
            raise ValueError("roll and grasp_yaw are mutually exclusive")
        for v in (pitch, roll, grasp_yaw):
            if v is not None and (type(v) not in (int, float) or not -360 <= v <= 360):
                raise ValueError("invalid attitude")
        yaw = grasp_yaw is not None or (roll is None and self.yaw)
        pitch = self.pitch if pitch is None else pitch
        if yaw and pitch != 90:
            raise ValueError("grasp_yaw requires pitch=90")
        angle = grasp_yaw if yaw else roll
        return Attitude(pitch, self.rotation if angle is None else angle, yaw)


def wrap(angle):
    return (angle + 180) % 360 - 180


class PoseIK:
    def __init__(self, fk, offset_mm, table_from_base):
        self.fk = fk
        self.offset = np.asarray(offset_mm, dtype=float)
        if self.offset.shape != (3,) or not np.isfinite(self.offset).all():
            raise ValueError("missing or invalid TCP calibration")
        self.table = table_from_base
        self.low, self.high = joint_limits_arrays()

    def pose(self, q, yaw=False):
        t = self.fk.forward_kinematics(q)
        xyz = t[:3, 3]*1000 + t[:3, :3] @ self.offset
        rotation = -q[4]
        if yaw:
            # Fixed finger to moving jaw is -X of gripper_frame_link.
            x, y, _ = self.table[:3, :3] @ -t[:3, 0]
            if np.hypot(x, y) < 1e-5:
                raise ValueError("undefined grasp projection")
            rotation = np.degrees(np.arctan2(y, x))
        return np.r_[xyz, sum(q[1:4]), rotation]

    def solve(self, target, seed, yaw=False):
        q = np.array(seed, dtype=float)
        for _ in range(45):
            value = self.pose(q, yaw)
            error = target - value
            if yaw:
                error[4] = wrap(error[4])
            if np.linalg.norm(error[:3]) <= .01 and max(abs(error[3:])) <= .005:
                if np.all((self.low <= q) & (q <= self.high)):
                    return q
                break
            columns = []
            for delta in np.eye(5)*.001:
                diff = self.pose(q + delta, yaw) - value
                if yaw:
                    diff[4] = wrap(diff[4])
                columns.append(diff/.001)
            jac = np.array(columns).T
            step = np.linalg.solve(jac.T @ jac + .0001*np.eye(5), jac.T @ error)
            q = np.clip(q + step/max(1., max(abs(step))/5), self.low, self.high)
        raise ValueError("unreachable five-axis pose")

    def plan(self, desk, start, xyz, attitude, speed, period, path, check):
        seed = desk.angles(start)
        initial = self.pose(seed)
        target = np.r_[xyz, attitude.pitch, attitude.rotation]
        final = self.solve(target, seed, attitude.yaw)
        # Approach vertical using tool roll, then maintain world yaw on vertical lines.
        yaw = attitude.yaw and abs(initial[3]-90) < .05
        if yaw:
            initial = self.pose(seed, True)
            target[4] = initial[4] + wrap(target[4]-initial[4])
        elif attitude.yaw:
            target[4] = -final[4]
        count = max(1, ceil(np.linalg.norm(target[:3]-initial[:3])/(speed*period)),
                    ceil(max(abs(target[3:]-initial[3:]))/2), ceil(max(abs(final-seed))/2))
        if path == "joint":
            # Joint interpolation may describe a much longer arc than its chord.
            probes = np.linspace(seed, final, count+1)
            peak = max(np.linalg.norm(self.pose(b)[:3]-self.pose(a)[:3])
                       for a, b in zip(probes, probes[1:]))
            count = max(count, ceil(count*peak/(speed*period)))
        previous, raw = seed, start
        points = []
        for i in range(1, count+1):
            check()
            desired = initial + (target-initial)*(i/count)
            q = (seed+(final-seed)*(i/count) if path == "joint"
                 else self.solve(desired, previous, yaw))
            achieved = self.pose(q)[:3]
            if max(abs(q-previous)) > 3 or np.linalg.norm(achieved-self.pose(previous)[:3]) > speed*period+.021:
                raise ValueError("path exceeds step limit")
            raw = desk.raw_targets(q, raw)
            requested = achieved if path == "joint" else desired[:3]
            points.append(CartesianWaypoint(requested/1000, achieved/1000, q,
                                            float(np.linalg.norm(achieved-requested))/1000))
            previous = q
        return CartesianPlan(initial[:3]/1000, target[:3]/1000, tuple(points), True, False, "ok")
