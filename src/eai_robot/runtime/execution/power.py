"""Supply monitoring shared by reset, keyboard and control diagnostics."""
import numpy as np

from eai_robot.core.contracts import JOINTS
from .feedback import validate_start


class ResetSupplyError(RuntimeError):
    """Confirmed undervoltage. Only an operator may initiate a retry."""


class ResetPowerFault(RuntimeError):
    """Hard supply fault or unresolved supply pause. Lock the session."""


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


def supply_observer(owner, check, ensure_deadline, note, clock, period, *, powered=True, pause_window_s=None):
    """Share the same pause, recovery and fault thresholds across powered sessions."""
    pause_events = 0
    pause_times: list[float] = []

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
            started = clock()
            if pause_window_s is None:
                pause_events += 1
                if pause_events > SUPPLY_PAUSE_EVENTS:
                    raise ResetPowerFault(
                        f"回位瞬时供电暂停次数超限（超过 {SUPPLY_PAUSE_EVENTS} 次）：" + supply_detail(snap))
            else:
                cutoff = started - pause_window_s
                pause_times[:] = [t for t in pause_times if t >= cutoff]
                pause_times.append(started)
                if len(pause_times) > SUPPLY_PAUSE_EVENTS:
                    raise ResetPowerFault(
                        f"瞬时供电暂停过于频繁（{pause_window_s:g} s 内超过 {SUPPLY_PAUSE_EVENTS} 次）："
                        + supply_detail(snap))
            last_bad = snap
            bad_streak, good_streak = 1, 0
            hard_seen = supply_hard(snap)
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
                    hard_seen = hard_seen or supply_hard(snap)
                    bad_streak += 1
                    good_streak = 0
                    if bad_streak >= SUPPLY_CONFIRM_SAMPLES:
                        detail = supply_detail(snap)
                        if hard_seen:
                            raise ResetPowerFault(detail)
                        raise ResetSupplyError("回位供电异常：" + detail)
                else:
                    bad_streak = 0
                    hard_seen = False
                    if supply_recovered(snap):
                        good_streak += 1
                        if good_streak >= SUPPLY_RECOVER_SAMPLES:
                            elapsed = clock()-started
                            note("supply_recovered", supply=snap, paused_s=round(elapsed, 3))
                            return q, snap, elapsed
                    else:
                        good_streak = 0
                if clock()-started > SUPPLY_RECOVERY_WINDOW:
                    raise ResetPowerFault(
                        f"回位供电暂停未恢复（超过 {SUPPLY_RECOVERY_WINDOW:g} s）："
                        f"触发 {supply_detail(last_bad)}；当前 {supply_summary(snap)}")
                delay = period

    return observe
