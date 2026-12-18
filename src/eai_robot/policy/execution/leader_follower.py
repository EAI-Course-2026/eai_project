"""Direct joint teleoperation. A supplies input; B owns all motion."""

from dataclasses import dataclass
import math
import time

import numpy as np

from eai_robot.calibration.servo.results import feedback_in_range
from eai_robot.policy.contracts import JOINTS, vector

ACTION_MIN = np.array([-100.0] * (len(JOINTS) - 1) + [0.0])


class TeleoperationStopped(Exception):
    """The operator stopped before the next synchronous write."""


def passive_state(owner, role):
    owner._thread()
    if owner.robot.motion_enabled:
        raise RuntimeError(f"{role} 臂必须以只读方式打开")
    raw = {}
    bus = owner.robot.bus
    for name in JOINTS:
        calibration = owner.robot.calibration[name]
        if bus.read("Torque_Enable", name, normalize=False, num_retry=0) != 0:
            raise RuntimeError(f"{role} 臂 {name} 仍有扭矩")
        if bus.read("Status", name, normalize=False, num_retry=0) != 0:
            raise RuntimeError(f"{role} 臂 {name} 舵机报警")
        count = bus.read("Present_Position", name, normalize=False, num_retry=0)
        if not feedback_in_range(count, calibration.range_min, calibration.range_max):
            raise RuntimeError(f"{role} 臂 {name} 反馈 {count} 超出标定")
        raw[calibration.id] = count
    normalized = bus._normalize(raw)
    return vector([normalized[owner.robot.calibration[name].id] for name in JOINTS])


def leader_state(owner):
    return passive_state(owner, "A")


def stale_camera(observation, manifest, previous):
    for spec in manifest.data["cameras"].values():
        source = spec["source"]
        _, height, width = spec["shape"]
        if observation.images[source].shape != (height, width, 3):
            raise RuntimeError(f"B 侧 {source} 相机实际尺寸与配置不同")
        if observation.camera_times[source] <= previous.get(source, float("-inf")):
            return source
    return None


def fresh_observation(follower, task, manifest, previous, *, until, wait, clock):
    observation = follower.observe(task)
    while (stale := stale_camera(observation, manifest, previous)) is not None:
        remaining = until - clock()
        if remaining <= 0:
            return None, stale
        wait(min(0.005, remaining))
        if clock() >= until:
            return None, stale
        observation = follower.observe(task)
        if clock() >= until:
            return None, stale
    return observation, None


@dataclass(frozen=True)
class Alignment:
    follower: np.ndarray
    leader: np.ndarray
    scale: np.ndarray

    def target(self, leader_state):
        return self.follower + self.scale * (leader_state - self.leader)


@dataclass(frozen=True)
class HeldAlignment(Alignment):
    """Follower origin is the active position command, including holding bias."""
    ready: np.ndarray
    leader_ready: np.ndarray

    def accepts(self, a, b):
        return (np.max(abs(a-self.leader_ready)) <= 8
                and np.max(abs(b-self.ready)) <= 1
                and np.max(abs(self.scale*(a-self.leader))) <= 1)


def alignment(leader, follower, leader_state, follower_state, *, invert_joints=()):
    # Matching encoder resolution makes relative raw displacement portable.
    scales = []
    for name in JOINTS[:-1]:
        dst = follower.robot.calibration[name]
        src = leader.robot.calibration[name]
        scales.append((src.range_max - src.range_min) / (dst.range_max - dst.range_min))
    scale = np.asarray([*scales, 1.0])
    for name in invert_joints:
        scale[JOINTS.index(name)] *= -1
    return Alignment(vector(follower_state), vector(leader_state), scale)


class GripperFollow:
    """Track the leader opening with a bounded closing lead and a contact hold."""

    CLOSE_LEAD = 8
    HOLD_LEAD = 2
    CONTACT_GAP = 5
    CONTACT_PROGRESS = 2
    CONTACT_SECONDS = 0.2
    REOPEN_COUNTS = 4

    def __init__(self, span):
        self.span = span
        self.phase = "tracking"
        self.progress = None
        self.hold = 0
        self.lowest_request = 0
        self.reopen_peak = None
        self.reopen_offset = 0

    def update(self, requested_pct, measured_pct, now):
        requested = requested_pct * self.span / 100
        measured = round(measured_pct * self.span / 100)

        if self.phase == "holding":
            self.lowest_request = min(self.lowest_request, requested)
            if requested - self.lowest_request < self.REOPEN_COUNTS:
                return 100 * self.hold / self.span
            # Rebase the opening gesture at B so A can release even after extra squeeze.
            self.reopen_peak = requested
            self.reopen_offset = max(0, measured - self.lowest_request)
            self.phase = "tracking"

        if self.reopen_peak is not None:
            self.reopen_peak = max(self.reopen_peak, requested)
            if self.reopen_peak - requested >= self.REOPEN_COUNTS or requested >= self.span:
                self.reopen_peak = None
                self.reopen_offset = 0

        desired = min(self.span, requested + self.reopen_offset)
        gap = measured - desired
        self.phase = "closing" if gap > 0 else "tracking"
        if gap < self.CONTACT_GAP:
            self.progress = None
        elif self.progress is None or abs(measured - self.progress[1]) > self.CONTACT_PROGRESS:
            self.progress = (now, measured)
        elif now - self.progress[0] >= self.CONTACT_SECONDS:
            self.phase = "holding"
            self.hold = max(0, measured - self.HOLD_LEAD)
            self.lowest_request = requested
            self.progress = None
            self.reopen_peak = None
            self.reopen_offset = 0
            return 100 * self.hold / self.span

        return 100 * max(desired, measured - self.CLOSE_LEAD) / self.span


def follow(leader, follower, manifest, journal, task, *, reference, read_key,
           duration_s=60, clock=time.perf_counter, on_sample=None):
    """Follow A's pose and handle contact on the B gripper."""
    calibration = follower.robot.calibration["gripper"]
    gripper = GripperFollow(calibration.range_max - calibration.range_min)
    hz = manifest.data["action_hz"]
    started = clock()
    deadline = started + duration_s
    slot = 0
    tick = 0
    camera_times = {}
    sample = None

    def check_stop(timeout=0):
        if read_key(timeout) in {"s", "q", "\x1b"}:
            raise TeleoperationStopped()

    def before_write():
        check_stop()
        now = clock()
        if now >= deadline:
            raise TeleoperationStopped()
        if sample is not None:
            sample["follower_write_started_at"] = now

    try:
        while True:
            wait_until = min(started + slot / hz, deadline)
            check_stop(max(0, wait_until - clock()))
            while (remaining := wait_until - clock()) > 0:
                check_stop(remaining)
            input_started = clock()
            if input_started >= deadline:
                break
            # Late wakeups use the current slot. Every command starts with a new read.
            slot = max(slot, math.floor((input_started - started) * hz))
            if on_sample is not None:
                sample = {"tick": tick, "control_slot": slot, "leader_read_started_at": input_started}
            if journal is not None:
                observation, _ = fresh_observation(
                    follower, task, manifest, camera_times,
                    until=min(started + (slot + 1) / hz, deadline), wait=check_stop, clock=clock,
                )
                if observation is None:
                    sample = None
                    slot += 1
                    continue
                camera_times = observation.camera_times
            input_pose = leader.feedback()
            leader_at = clock()
            if sample is not None:
                sample.update(leader_state=input_pose.tolist(), leader_read_at=leader_at)

            measured = observation.state if journal is not None else follower.feedback()
            if tick == 0 and isinstance(reference, HeldAlignment):
                if not reference.accepts(input_pose, measured):
                    print("接管前已离开登记位，请停稳后按 a 重新登记。", flush=True)
                    break
                desired = reference.follower.copy()
            else:
                desired = reference.target(input_pose)
            bounded = np.clip(desired, ACTION_MIN, 100.0)
            target = bounded.copy()
            target[-1] = gripper.update(bounded[-1], measured[-1], clock())
            gripper_log = {"phase": gripper.phase}
            if sample is not None:
                sample.update(follower_desired=desired.tolist(), follower_bounded=bounded.tolist(),
                              follower_before=measured.tolist(), follower_target=target.tolist(), gripper=gripper_log,
                              clipped_joints=[name for name, wanted, limit in zip(JOINTS, desired, bounded)
                                              if wanted != limit])

            sent = follower.send(target, before_write=before_write)
            if sample is not None:
                sample["follower_verified_at"] = clock()
            if journal is not None or sample is not None:
                feedback = follower.feedback()
                feedback_at = clock()
                if sample is not None:
                    sample.update(follower_feedback=feedback.tolist(), follower_feedback_at=feedback_at)
                gripper_log.update(follower.gripper_diagnostics())
            if sample is not None:
                finished, sample = sample, None
                on_sample(finished)
            if journal is not None:
                journal.append(
                    observation, requested=desired, sent=sent, feedback=feedback,
                    feedback_at=feedback_at, leader_state=input_pose, leader_at=leader_at,
                    gripper=gripper_log, control_slot=slot,
                )
            tick += 1
            # Keep the original time grid and skip deadlines that elapsed during this tick.
            slot = max(slot + 1, math.ceil((clock() - started) * hz))
    except TeleoperationStopped:
        pass
    except Exception as exc:
        if sample is not None:
            on_sample(dict(sample, error=str(exc) or type(exc).__name__))
        raise
    return tick
