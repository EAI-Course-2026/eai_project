"""Session-local taught return and read-only policy entry checks (calibrated percent)."""
from dataclasses import dataclass
import time

import numpy as np

from eai_robot.policy.contracts import vector


def near(q, reference, tolerance):
    return bool(np.max(np.abs(vector(q) - vector(reference))) <= tolerance)


def settled_at(samples, ready, *, tolerance=1.0):
    if not 0 < tolerance <= 1 or len(samples) < 5:
        return False
    window = np.stack([vector(s) for s in samples[-5:]])
    return bool(np.max(np.ptp(window, axis=0)) <= 0.5
                and np.max(abs(window - vector(ready))) <= tolerance)


def policy_entry(samples, ready, *, scene_ok, empty, fresh, profile_matches, tolerance=1.0):
    """Read-only S2 precondition. Caller verifies calibration, policy, scene and timestamps."""
    return all(flag is True for flag in (scene_ok, empty, fresh, profile_matches)) and settled_at(
        samples, ready, tolerance=tolerance)


@dataclass(frozen=True)
class ReturnPath:
    waypoints: np.ndarray
    hz: int

    @property
    def ready(self):
        return self.waypoints[-1]

    @classmethod
    def teach(cls, states, initial, hz):
        """Use measured samples from this session's manually demonstrated empty return."""
        if hz != 15 or not 10 <= len(states) <= 15 * hz:
            raise ValueError("仅接受 15 Hz、10–225 帧的归位示教")
        q = np.stack([vector(s) for s in states])
        if np.max(np.abs(q[:, :5])) > 98 or np.max(abs(vector(initial)[:5])) > 98:
            raise ValueError("示教过于靠近关节边界，请重选预备位和路径")
        if np.max(abs(np.diff(q, axis=0))) > 3:
            raise ValueError("归位示教跳变过大，请慢速重录")
        if np.ptp(q[:, 5]) > 1:
            raise ValueError("归位时夹爪开度须保持不变")
        if near(q[0], q[-1], 1):
            raise ValueError("空爪出口与预备位过近，无法识别归位示教")
        if any(np.ptp(w, axis=0).max() > .5 for w in (q[:5], q[-5:])):
            raise ValueError("归位起点和终点均需停稳至少五帧")
        if not near(q[-1], initial, 1):
            raise ValueError("示教终点未回到本回合初始姿态")
        q.setflags(write=False)
        return cls(q, hz)

    def run(self, owner, read_key, log, *, clock=time.perf_counter):
        """Called by the existing owner only. Never arm, reconnect or move the leader."""
        period = 1 / self.hz

        def check(timeout=0):
            if read_key(timeout) is not None:
                raise InterruptedError("归位中止，停止下发")

        def wait_until(t):
            while (remaining := t - clock()) > 0:
                check(remaining)

        def monitor():
            check()
            status = owner.health()
            if not status["torque_ok"] or status["alarm"]:
                raise RuntimeError("归位中止，设备状态异常")
            return vector(owner.feedback())

        def stable(target):
            samples = []
            for _ in range(5):
                samples.append(monitor())
                if not near(samples[-1], target, 1):
                    raise RuntimeError("未在示教端点附近，禁止自动纠偏")
                wait_until(clock() + period)
            if np.ptp(samples, axis=0).max() > .5:
                raise RuntimeError("归位端点未停稳")
            return samples[-1]

        start = stable(self.waypoints[0])
        # Keep the measured empty opening instead of replaying a grip command.
        if not near([*self.ready[:5], start[-1]], self.ready, 1):
            raise RuntimeError("夹爪开度偏离预备位")
        previous = start
        for i, waypoint in enumerate(self.waypoints):
            target = waypoint.copy()
            target[-1] = start[-1]
            # Slow down large demonstrated steps; never skip samples to catch up.
            origin = previous
            count = max(1, int(np.ceil(abs(target - origin).max())))
            for j in range(1, count + 1):
                due = clock() + period
                measured = monitor()
                command = origin + (target - origin) * (j / count)
                if not near(previous, measured, 2) or not near(command, measured, 2):
                    raise RuntimeError("归位跟踪偏差过大")

                def before_write():
                    check()
                    if clock() >= due:
                        raise TimeoutError("归位写入超时")

                before_write()
                sent = owner.send(command, before_write=before_write)
                log(i, measured, sent)
                if clock() >= due:
                    raise TimeoutError("归位周期超时")
                previous = command
                wait_until(due)
        return stable(self.ready)
