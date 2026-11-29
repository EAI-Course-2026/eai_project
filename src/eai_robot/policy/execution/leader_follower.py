"""Locally bounded joint teleoperation. B supplies input; A owns all motion."""

import time

import numpy as np

from eai_robot.calibration.servo.results import feedback_in_range
from eai_robot.policy.contracts import JOINTS, vector
from eai_robot.policy.execution.safety import Gate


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
    return passive_state(owner, "B")


def check_camera_samples(observation, manifest, previous):
    for spec in manifest.data["cameras"].values():
        source = spec["source"]
        _, height, width = spec["shape"]
        if observation.images[source].shape != (height, width, 3):
            raise RuntimeError(f"A 侧 {source} 相机实际尺寸与配置不同")
        if observation.camera_times[source] <= previous.get(source, float("-inf")):
            raise RuntimeError(f"A 侧 {source} 相机停帧")


def follow(leader, follower, manifest, journal, budgets, task, *, read_key, duration_s=60,
           clock=time.perf_counter):
    """Follow relative calibrated joint displacement; save A observations and verified sends."""
    gate = Gate(manifest, budgets, clock=clock)
    neutral_b = leader_state(leader)
    neutral_a = follower.feedback()
    # Both SCS215 arms use the same raw encoder resolution. Convert each
    # arm joint's normalized displacement to the corresponding raw span
    # on A. A gripper command follows the calibrated opening fraction.
    spans = []
    for name in JOINTS[:-1]:
        a = follower.robot.calibration[name]
        b = leader.robot.calibration[name]
        spans.append((b.range_max - b.range_min) / (a.range_max - a.range_min))
    scale = np.asarray([*spans, 1.0])
    gate.arm(neutral_a)
    started = clock()
    period = 1 / manifest.data["action_hz"]
    tick = 0
    camera_times = {}

    def check_stop(timeout=0):
        if read_key(timeout) in {"s", "q", "\x1b"}:
            raise TeleoperationStopped()

    try:
        while clock() - started < duration_s:
            due = started + tick * period
            check_stop(max(0, due - clock()))
            if clock() - started >= duration_s:
                break
            if clock() - due >= period:
                raise RuntimeError("采样超期，停止跟随。请检查设备或降低采样频率。")
            observation = follower.observe(task)
            ticket = gate.request(observation)
            if journal is not None:
                check_camera_samples(observation, manifest, camera_times)
                camera_times = observation.camera_times
            input_started = clock()
            b_state = leader_state(leader)
            leader_at = clock()
            # Start from A's current posture. Calibrated signs are already applied by the driver.
            goal = vector(neutral_a + scale * (b_state - neutral_b))
            previous = gate.previous
            measured = follower.feedback()
            step = budgets.max_step
            # A gets one fresh, bounded target per tick; there is no queued trajectory.
            low = np.maximum(previous - step, measured - step)
            high = np.minimum(previous + step, measured + step)
            if np.any(low > high):
                raise RuntimeError("A 臂反馈与上次目标差距过大")
            target = np.clip(goal, low, high)
            gate.accept(ticket, target[None])
            action = gate.next_action(measured, **follower.health())
            if action is None:
                raise RuntimeError("A 臂动作未到计划发送时间")

            def before_write():
                check_stop()
                now = clock()
                if now >= started + duration_s:
                    raise TeleoperationStopped()
                if now >= min(ticket.expires_at, input_started + budgets.max_observation_age_s):
                    raise RuntimeError("本轮输入已过期，停止跟随")

            sent = follower.send(action, before_write=before_write)
            feedback = follower.feedback()
            if journal is not None:
                journal.append(
                    observation, requested=action, sent=sent, feedback=feedback,
                    feedback_at=clock(), leader_state=b_state, leader_at=leader_at,
                )
            tick += 1
    except TeleoperationStopped:
        pass
    finally:
        gate.stop("teleoperation ended")
    return tick
