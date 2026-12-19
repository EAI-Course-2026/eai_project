"""Paired SCS215 anchors. Never treat clipped feedback as a valid reset target."""
import time

import numpy as np

from eai_robot.calibration.servo.anchors import MARGIN
from eai_robot.core.contracts import JOINTS
from eai_robot.control.teleoperation.leader_follower import HeldAlignment
from eai_robot.runtime.execution.feedback import read_raw, validate_start
from eai_robot.runtime.execution.power import supply_observer


def docking_path(ref, current):
    """Small empty-arm correction only, never plan a blind cross-table move."""
    from eai_robot.core.contracts import vector
    from eai_robot.control.reset.ready import ReturnPath

    q = vector(current)
    target = vector(ref.follower)
    if abs(q-target).max() > 3 or abs(q[-1]-target[-1]) > 1:
        raise ValueError("B 超出近位修正范围，需手动回到附近或使用示教回程")
    return ReturnPath(np.stack([q,target]), 15)


def holding_target(owner):
    """Preserve the goal register, including shoulder/elbow gravity compensation."""
    robot = owner.robot
    result = []
    for j in JOINTS:
        c = robot.calibration[j]
        raw = robot.bus.read("Goal_Position", j, normalize=False, num_retry=0)
        if not c.range_min <= raw <= c.range_max:
            raise RuntimeError(f"{j} 保持目标超出标定")
        # SCS215 truncates on conversion to ticks. Stay inside the same tick.
        fraction = (raw-c.range_min + (.001 if raw < c.range_max else 0))/(c.range_max-c.range_min)
        if c.drive_mode:
            fraction = 1-fraction
        result.append(100*fraction if j == "gripper" else 200*fraction-100)
    return np.array(result)


def check_pair(ref, leader, follower, *, registered=None, sleep=time.sleep):
    """Register a fresh mapping on a. On t/r revalidate without moving its origin."""
    from eai_robot.control.teleoperation.leader_follower import leader_state

    batch = []
    for i in range(5):
        if i:
            sleep(1/15)
        batch.append(np.stack([leader_state(leader), follower.feedback()]))
    poses = np.stack(batch)
    delta = poses - np.stack([ref.leader, ref.follower])
    print("相对固定起点偏差（百分点） A ±8、B ±1", delta[-1].round(2), flush=True)
    for i, limit in enumerate((8, 1)):
        for j, name in enumerate(JOINTS):
            if abs(delta[:,i,j]).max() > limit or np.ptp(poses[:,i,j]) > .5:
                print(f"{'AB'[i]} {name} 最大偏差 {abs(delta[:,i,j]).max():.2f}，"
                      f"峰峰值 {np.ptp(poses[:,i,j]):.2f}（要求 ≤0.5）")
                return None
    held = holding_target(follower)
    if registered is not None:
        if not np.array_equal(held, registered.follower) or not all(
                registered.accepts(a,b) for a,b in batch):
            print("登记后 A 已移动或 B 保持目标已变，请重新按 a。")
            return None
        return registered
    return HeldAlignment(held, poses[-1,0].copy(), ref.scale.copy(),
                         ref.follower.copy(), ref.leader.copy())


class ReadyPrecisionError(RuntimeError):
    """Small stable miss at the final pose, with healthy drives."""

    def __init__(self, message="", *, axes=None):
        super().__init__(message)
        self.axes = axes


class ResetCancelled(InterruptedError):
    pass


class ResetIncomplete(RuntimeError):
    def __init__(self, message, *, start_error=None, end_error=None, axes=None):
        super().__init__(message)
        self.start_error = start_error
        self.end_error = end_error
        self.axes = axes


class ResetDeadline(TimeoutError):
    pass


SHOULDER_LIFT_TRACK_LIMIT = 18
TRACK_WAIT_SOFT = .5
TRACK_WAIT_RETRIES = 2
TRACK_WAIT_EXTENSION = .25
ENDPOINT_CAPS = (6, 9, 20, 8, 4, 0)
RESET_ATTEMPTS = 3
RESET_RETRY_BANDS = (1.5, 2.0, 2.5)
RESET_RETRY_GAP = .25
RESET_TOTAL_DEADLINE = 10.
PROGRESS_MIN_POINTS = 1.


def return_home(owner, ref, read_key, log, *, compensate=False, retry_band=1.5,
                deadline=None, event=None, clock=time.perf_counter):
    """Empty-arm joint interpolation. Verify actual raw travel before advancing."""
    from eai_robot.core.contracts import vector
    cal = [owner.robot.calibration[j] for j in JOINTS]
    lo = np.array([c.range_min for c in cal])
    hi = np.array([c.range_max for c in cal])
    scale = np.array([200.]*5+[100.]) / (hi-lo)
    direction = np.where([c.drive_mode for c in cal], -1, 1)
    start = np.clip(validate_start(owner, powered=True), lo, hi)
    measured_start = start.copy()
    norm = np.array([100.]*5+[0.])
    target = np.rint(lo + (vector(ref.follower)*direction + norm +
                     np.array([0.]*5+[100. if direction[-1]<0 else 0.]))/scale).astype(int)
    if np.any(target < lo+MARGIN) or np.any(target > hi-MARGIN):
        raise ValueError("起点余量不足")
    start_errors = np.abs(target-measured_start)*scale
    # Keep already-settled axes on their live compensated commands during retries.
    retained = np.zeros(6, dtype=bool)
    destination = target.copy()
    if retry_band > 1.5:
        held = np.array([owner.robot.bus.read("Goal_Position", j, normalize=False, num_retry=0)
                         for j in JOINTS])
        if np.any(held < lo) or np.any(held > hi):
            raise RuntimeError("保持目标超出标定")
        retained = abs(start-target)*scale <= 1
        destination[retained] = held[retained]
        start[retained] = held[retained]
    steps = max(1, int(np.ceil(max(abs(destination-start)*scale))))
    period = 1/15
    last_pause = 0.
    supply_snapshot = {}
    last_goal = measured_start.copy()

    def note(name, **fields):
        if event is not None:
            event({"event": name, **fields})

    def ensure_deadline():
        if deadline is not None and clock() >= deadline:
            raise ResetDeadline("回位总时限到")

    def check(delay=0):
        if read_key(delay) is not None:
            raise ResetCancelled("回位中止")
        ensure_deadline()

    sample = supply_observer(owner, check, ensure_deadline, note, clock, period)

    def observe():
        nonlocal last_pause, supply_snapshot
        measured, supply_snapshot, last_pause = sample()
        return measured

    def advance(i, goal):
        nonlocal last_goal
        limit = np.array([12, SHOULDER_LIFT_TRACK_LIMIT, 26 if compensate else 12, 12, 12, 12])
        wait_until = clock() + TRACK_WAIT_SOFT
        window_peak = None
        extensions = 0
        while True:
            check()
            measured = observe()
            wait_until += last_pause
            error = np.abs(goal-measured)
            if np.all(error <= limit):
                break
            peak = int(error.max())
            if window_peak is None:
                window_peak = peak
            if clock() >= wait_until:
                if extensions < TRACK_WAIT_RETRIES and peak <= window_peak - 1:
                    extensions += 1
                    wait_until = clock() + TRACK_WAIT_EXTENSION
                    window_peak = peak
                else:
                    exceeded = np.flatnonzero(error > limit)
                    if not len(exceeded):
                        exceeded = np.array([int(np.argmax(error))])
                    detail = "，".join(
                        f"{JOINTS[j]} 差 {int(error[j])}（限 {int(limit[j])}）" for j in exceeded)
                    raise ResetIncomplete(
                        f"回位跟踪停滞，目标 {goal}，实测 {measured}，最后已下发 {last_goal}，超限 {detail}",
                        start_error=start_errors.tolist(),
                        end_error=(np.abs(target-measured)*scale).tolist(),
                        axes=exceeded.tolist())
            check(period)
        due = clock()+period
        command = ((goal-lo)*scale-norm)*direction
        if direction[-1]<0:
            command[-1]+=100
        # The bus truncates to integer counts. Bias inward by a small fraction of one tick.
        command += np.where(goal < hi, .001*scale*direction, 0)
        def guard():
            check()
            if clock() >= due:
                raise ResetDeadline("回位写入超时")
        sent = owner.send(command, before_write=guard)
        last_goal = goal.copy()
        log(i, measured, sent, supply=supply_snapshot)
        guard()
        check(max(0, due-clock()))
    # When lifting from the table, continue through the nominal setpoint
    # while feedback is still lagging. Never add bias if already at target.
    for i in range(1, steps+1):
        advance(i, np.rint(start+(destination-start)*i/steps).astype(int))

    goal = destination.copy()
    if compensate and not retained[2] and start[2]-target[2] >= 15:
        for j in range(8):
            if observe()[2]-target[2] <= 3:
                break
            goal[2] -= 2
            advance(steps+j+1, goal)
    def precision_miss(window):
        peak = (abs(window-target)*scale).max(axis=0)
        labels = ("肩转", "肩抬", "肘", "腕俯仰", "腕滚转", "夹爪")
        details = "，".join(f"{labels[j]} 实测 {window[-1,j]}，目标 {target[j]}，"
                           f"五帧最大偏差 {peak[j]:.2f} 点" for j in np.flatnonzero(peak > 1))
        return ReadyPrecisionError(details, axes=np.flatnonzero(peak > 1).tolist())

    samples = []
    for attempt in range(36 if compensate else 18):
        check(period)
        q = observe()
        if compensate and attempt < 24:
            # Only compensate residual error at the endpoint. Bound total bias
            # and each update. The tracking check remains active throughout.
            correction = np.where(abs(q-target)*scale > 1, np.clip(q-target,-2,2), 0)
            cap = np.array(ENDPOINT_CAPS)
            adjusted = np.clip(goal-correction, target-cap, target+cap)
            # Empty gripper only: one small opening trim after five stable
            # readings. Never add closing force or repeat the trim.
            adjusted[retained] = goal[retained]
            adjusted[-1] = goal[-1]
            if not retained[-1] and goal[-1] == target[-1] and len(samples) >= 4:
                gap = np.array([v[-1] for v in samples[-4:]] + [q[-1]])
                short = (target[-1]-gap)*scale[-1]
                if short.min() > 1 and short.max() <= retry_band and np.ptp(gap)*scale[-1] <= .5:
                    adjusted[-1] += 2
            if np.any(goal != adjusted):
                advance(steps+1+attempt, adjusted)
                samples.clear()
                goal = adjusted
                continue
        log(steps+1, q, {}, supply=supply_snapshot)
        samples.append(q)
        if len(samples)>=5:
            window = np.stack(samples[-5:])
            peak = float((abs(window-target)*scale).max())
            ptp = float((np.ptp(window,axis=0)*scale).max())
            if peak <= 1 and ptp <= .5:
                return q
            if peak <= 2.5 and ptp <= .5:
                raise precision_miss(window)
    window = np.stack(samples[-5:])
    if len(window) == 5:
        peak = float((abs(window-target)*scale).max())
        ptp = float((np.ptp(window,axis=0)*scale).max())
        if peak <= 2.5 and ptp <= .5:
            raise precision_miss(window)
    final_errors = np.abs(target-samples[-1])*scale
    raise ResetIncomplete(
        f"回位未达精度或仍在波动，误差（刻度）{samples[-1]-target}",
        start_error=start_errors.tolist(),
        end_error=final_errors.tolist(),
        axes=np.flatnonzero(final_errors > 1).tolist())
