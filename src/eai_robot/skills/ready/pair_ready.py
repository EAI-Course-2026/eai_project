"""Paired SCS215 anchors. Never treat clipped feedback as a valid reset target."""
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path
import json
import time

import numpy as np

from eai_robot.calibration.servo.results import load
from eai_robot.core.contracts import JOINTS, sha256
from eai_robot.skills.teleoperation.leader_follower import Alignment, HeldAlignment
from eai_robot.policies.execution.runner import HardwareOwner

MARGIN = 20
N = 24


def identity(settings, arms):
    return dict(roles=[settings.get("leader", "arm_01"), settings.get("follower", "arm_02")],
                calibration=[sha256(Path(c["calibration"])) for c in arms],
                joints=list(JOINTS), invert=list(dict.fromkeys(settings.get("invert_joints", []))))


def read_raw(owner, *, powered=False):
    owner._thread()
    bus = owner.robot.bus
    raw = []
    for name in JOINTS:
        if bus.read("Torque_Enable", name, normalize=False) != int(powered):
            raise RuntimeError(f"{name} 扭矩状态异常")
        if bus.read("Status", name, normalize=False):
            raise RuntimeError(f"{name} 报警")
        raw.append(bus.read("Present_Position", name, normalize=False))
    return raw


def capture(settings, arms, root):
    data = identity(settings, arms)
    data["samples"] = []
    with ExitStack() as stack:
        pair = []
        for arm in arms:
            owner = HardwareOwner(None, arm)
            stack.callback(owner.close)
            owner.connect()
            pair.append(owner)
        for _ in range(N):
            row = []
            for owner in pair:
                stamp = time.perf_counter()
                row.append(dict(t=stamp, raw=read_raw(owner), end=time.perf_counter()))
            data["samples"].append(row)
            time.sleep(.06)
    root.mkdir(parents=True, exist_ok=True)
    path = root / datetime.now().strftime("%Y%m%d-%H%M%S-%f.json")
    with path.open("x") as out:
        json.dump(data, out, indent=2)
    print(path)
    return path


def inspect(path, settings, arms):
    data = json.loads(Path(path).read_text())
    if any(data.get(k) != v for k, v in identity(settings, arms).items()):
        raise ValueError("角色、标定或方向设置已变化，请重新采样")
    raw = np.asarray([[d["raw"] for d in row] for row in data["samples"]])
    if raw.shape != (N, 2, 6) or raw.dtype.kind not in "iu" or raw.min() < 0 or raw.max() > 1023:
        raise ValueError("双臂采样不完整或读数无效")
    cal = [load(Path(c["calibration"])) for c in arms]
    lo, hi, drive = [np.array([[getattr(c[j], key) for j in JOINTS] for c in cal])
                     for key in ("range_min", "range_max", "drive_mode")]
    step = np.array([200.]*5 + [100.]) / (hi-lo)
    q = (raw-lo)*step - np.array([100.]*5+[0.])
    q = np.where(drive, np.array([0.]*5+[100.])-q, q)
    scale = step[1]/step[0]
    scale[-1] = 1
    for name in data["invert"]:
        scale[JOINTS.index(name)] *= -1
    centers = np.median(q,axis=0)
    residual = q[:,1] - centers[1] - scale*(q[:,0] - centers[0])
    margin = np.minimum(raw-lo,hi-raw).min(axis=0)
    span = np.ptp(q,axis=0)
    peak = np.max(abs(residual),axis=0)
    for i, j in zip(*np.where(margin < MARGIN)):
        print(f"{'AB'[i]} {JOINTS[j]} 参考位要求 {lo[i,j]+MARGIN}–{hi[i,j]-MARGIN}，"
              f"实测 {raw[:,i,j].min()}–{raw[:,i,j].max()}")
    return dict(raw=np.median(raw,axis=0), margin=margin, span=span, peak=peak,
                centers=centers, scale=scale, tolerance_counts=np.floor(1/step).astype(int),
                eligible=bool(np.all(margin>=MARGIN) and span.max()<=.5 and peak.max()<=1))


def reference(report):
    if not report["eligible"]:
        raise ValueError("参考位不符合端点余量或稳定性要求，禁止作为回位目标")
    a,b = report["centers"]
    return Alignment(b.copy(), a.copy(), report["scale"].copy())


def offset(ref, leader, follower):
    return np.stack([leader-ref.leader, follower-ref.follower, follower-ref.target(leader)])


def validate_start(owner, *, powered=False):
    from eai_robot.calibration.servo.results import feedback_in_range

    raw = read_raw(owner, powered=powered)
    for name, value in zip(JOINTS, raw, strict=True):
        cal = owner.robot.calibration[name]
        if not feedback_in_range(value, cal.range_min, cal.range_max):
            raise ValueError(f"{name} 反馈 {value} 超出允许启动范围")
    return raw


def docking_path(ref, current):
    """Small empty-arm correction only, never plan a blind cross-table move."""
    from eai_robot.core.contracts import vector
    from eai_robot.skills.ready.ready import ReturnPath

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
    from eai_robot.skills.teleoperation.leader_follower import leader_state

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


class ResetSupplyError(RuntimeError):
    """Sustained low voltage or transient pause budget exhausted; recoverable."""


class ResetPowerFault(RuntimeError):
    """Confirmed overload or over-voltage; latch until inspected."""


VOLTAGE_LOW_TRIP = 46
VOLTAGE_LOW_CLEAR = 47
VOLTAGE_HIGH_TRIP = 55
LOAD_TRIP = 460
LOAD_CLEAR = 400
SUPPLY_CONFIRM_SAMPLES = 3
SUPPLY_RECOVER_SAMPLES = 3
SUPPLY_PAUSE_EVENTS = 3
SUPPLY_PAUSE_BACKOFF = .1
SUPPLY_RECOVERY_WINDOW = 1.
SHOULDER_LIFT_TRACK_LIMIT = 18
TRACK_WAIT_SOFT = .5
TRACK_WAIT_RETRIES = 2
TRACK_WAIT_EXTENSION = .25
ENDPOINT_CAPS = (0, 9, 20, 8, 4, 0)
RESET_ATTEMPTS = 3
RESET_RETRY_BANDS = (1.5, 2.0, 2.5)
RESET_RETRY_GAP = .25
RESET_TOTAL_DEADLINE = 10.
PROGRESS_MIN_POINTS = 1.


def supply_observer(owner, check, ensure_deadline, note, clock, period, *, powered=True):
    """Share the same pause, recovery and fault thresholds across powered sessions."""
    pause_events = 0

    def read_supply():
        read = owner.robot.bus.read
        return {
            joint: {
                "load": int(read("Present_Load", joint, normalize=False)),
                "voltage": int(read("Present_Voltage", joint, normalize=False)),
            }
            for joint in JOINTS[1:3]
        }

    def supply_bad(snap):
        return any(abs(s["load"]) > LOAD_TRIP or not VOLTAGE_LOW_TRIP <= s["voltage"] <= VOLTAGE_HIGH_TRIP
                   for s in snap.values())

    def supply_hard(snap):
        return any(abs(s["load"]) > LOAD_TRIP or s["voltage"] > VOLTAGE_HIGH_TRIP for s in snap.values())

    def supply_recovered(snap):
        return all(abs(s["load"]) <= LOAD_CLEAR and VOLTAGE_LOW_CLEAR <= s["voltage"] <= VOLTAGE_HIGH_TRIP
                   for s in snap.values())

    def supply_detail(snap):
        return "；".join(
            f"{joint} 负载或供电异常 {s['load']}, {s['voltage']/10} V"
            for joint, s in snap.items()
            if abs(s["load"]) > LOAD_TRIP or not VOLTAGE_LOW_TRIP <= s["voltage"] <= VOLTAGE_HIGH_TRIP)

    def supply_summary(snap):
        return "；".join(f"{joint} {s['load']}, {s['voltage']/10} V" for joint, s in snap.items())

    def observe():
        nonlocal pause_events
        check()
        while True:
            ensure_deadline()
            q = np.array(validate_start(owner, powered=powered))
            snap = read_supply()
            if not supply_bad(snap):
                return q, snap, 0.
            note("supply_dip", supply=snap, detail=supply_detail(snap))
            pause_events += 1
            if pause_events > SUPPLY_PAUSE_EVENTS:
                raise ResetSupplyError(
                    f"回位瞬时供电暂停次数超限（超过 {SUPPLY_PAUSE_EVENTS} 次）：" + supply_detail(snap))
            started = clock()
            last_bad = snap
            bad_streak, good_streak = 1, 0
            delay = SUPPLY_PAUSE_BACKOFF
            while True:
                ensure_deadline()
                check(delay)
                ensure_deadline()
                q = np.array(validate_start(owner, powered=powered))
                snap = read_supply()
                if supply_bad(snap):
                    note("supply_bad", supply=snap, detail=supply_detail(snap))
                    last_bad = snap
                    bad_streak += 1
                    good_streak = 0
                    if bad_streak >= SUPPLY_CONFIRM_SAMPLES:
                        detail = supply_detail(snap)
                        if supply_hard(snap):
                            raise ResetPowerFault(detail)
                        raise ResetSupplyError("回位供电异常：" + detail)
                else:
                    bad_streak = 0
                    if supply_recovered(snap):
                        good_streak += 1
                        if good_streak >= SUPPLY_RECOVER_SAMPLES:
                            elapsed = clock()-started
                            note("supply_recovered", supply=snap, paused_s=round(elapsed, 3))
                            return q, snap, elapsed
                    else:
                        good_streak = 0
                if clock()-started > SUPPLY_RECOVERY_WINDOW:
                    raise ResetSupplyError(
                        f"回位供电暂停未恢复（超过 {SUPPLY_RECOVERY_WINDOW:g} s）："
                        f"触发 {supply_detail(last_bad)}；当前 {supply_summary(snap)}")
                delay = period

    return observe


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
