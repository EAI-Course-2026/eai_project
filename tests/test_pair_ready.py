import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

from eai_robot.calibration.servo import anchors
from eai_robot.runtime.execution import feedback
from eai_robot.runtime.execution import power
from eai_robot.control.reset import pair_ready as pair


class PairReadyTest(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.path = Path(root.name) / "pair.json"
        cal = Path(__file__).resolve().parents[1] / "calibration/scs215_so101.json"
        self.arms = [{"calibration": cal}] * 2
        self.data = anchors.identity({}, self.arms)
        self.cal = anchors.load(cal)
        self.q = [(self.cal[j].range_min + self.cal[j].range_max)//2 for j in pair.JOINTS]
        self.data["samples"] = [[dict(raw=self.q.copy()) for _ in self.arms] for _ in range(anchors.N)]

    def report(self):
        self.path.write_text(json.dumps(self.data))
        return anchors.inspect(self.path, {}, self.arms)

    def test_reject_clipped_or_moving(self):
        row = self.data["samples"][0][1]["raw"]
        for value in (self.cal["elbow_flex"].range_max + 3, self.q[2] + 5):
            row[2] = value
            with self.assertRaises(ValueError):
                anchors.reference(self.report())

    def test_wrong_identity(self):
        self.data["calibration"][1] = "different"
        with self.assertRaises(ValueError):
            self.report()

    def test_dock(self):
        ref = anchors.reference(self.report())
        q = ref.follower.copy()
        q[0] += 2
        np.testing.assert_allclose(pair.docking_path(ref, q).ready, ref.follower)
        for i in (0, 5):
            q[i] += 2
            with self.assertRaises(ValueError):
                pair.docking_path(ref, q)
            q[i] -= 2

    @patch("eai_robot.control.teleoperation.leader_follower.leader_state")
    def test_rebase_and_recheck(self, state):
        ref = anchors.reference(self.report())
        a, b = Mock(), Mock()
        b.robot.calibration = self.cal
        goals = dict(zip(pair.JOINTS,self.q))
        goals["elbow_flex"] -= 17
        b.robot.bus.read.side_effect = lambda k,j,**kw: goals[j]
        state.return_value = ref.leader + [1.1,-.88,1.04,3.26,0,0]
        b.feedback.return_value = ref.follower + [0,-.58,0,0,0,0]
        def register(old=None):
            return pair.check_pair(ref,a,b,registered=old,sleep=Mock())
        first = register()
        self.assertIs(register(first), first)
        self.assertLess(first.follower[2],ref.follower[2]-4)
        state.return_value = ref.leader + [0,0,0,8,0,0]
        self.assertIsNone(register(first))
        second = register()
        np.testing.assert_allclose(second.target(state.return_value),first.follower)
        goals['elbow_flex'] += 1
        self.assertIsNone(register(second))
        state.return_value = ref.leader + 8.01
        self.assertIsNone(register())
        state.return_value = ref.leader
        b.feedback.return_value = ref.follower + 1.01
        self.assertIsNone(register())
        b.feedback.return_value = ref.follower
        state.side_effect = [ref.leader]*4+[ref.leader+.51]
        self.assertIsNone(register())
        a.send.assert_not_called()
        b.send.assert_not_called()

    def test_feedback_slack_is_not_a_command_limit(self):
        from types import SimpleNamespace
        owner = Mock()
        owner.robot.calibration = self.cal.copy()
        owner.robot.calibration["elbow_flex"] = SimpleNamespace(range_min=188, range_max=802)
        raw = self.q.copy()
        with patch.object(feedback, "read_raw", return_value=raw):
            for raw[2] in (804, 807):
                self.assertEqual(pair.validate_start(owner)[2], raw[2])
            raw[2] = 808
            with self.assertRaises(ValueError):
                pair.validate_start(owner)

    def test_raw_return_and_stall(self):
        ref = anchors.reference(self.report())
        owner = Mock()
        owner.robot.calibration = self.cal
        current = self.q.copy()
        current[5] += 100
        current[2] = self.cal["elbow_flex"].range_max+2
        lo = np.array([self.cal[j].range_min for j in pair.JOINTS])
        span = np.array([self.cal[j].range_max for j in pair.JOINTS])-lo
        def send(q, before_write):
            before_write()
            current[:] = (lo+span*(q+np.array([100]*5+[0]))/np.array([200]*5+[100])).astype(int).tolist()
            return {}
        owner.send.side_effect = send
        owner.robot.bus.read.side_effect = lambda *a, **kw: 49
        now = [0.]
        def wait(dt):
            now[0] += dt
        def run():
            return pair.return_home(owner,ref,wait,Mock(),clock=lambda:now[0])
        with patch.object(feedback, "read_raw", return_value=current):
            np.testing.assert_equal(run(),self.q)
            current[2] += 50
            owner.send.side_effect = lambda *a,**kw: {}
            with self.assertRaises(RuntimeError):
                run()

    def test_loaded_return(self):
        ref = anchors.reference(self.report())
        owner = Mock()
        owner.robot.calibration = self.cal
        current = self.q.copy()
        current[2] += 45
        current[4] += 6
        lo = np.array([self.cal[j].range_min for j in pair.JOINTS])
        span = np.array([self.cal[j].range_max for j in pair.JOINTS])-lo
        def send(q, before_write):
            before_write()
            raw = (lo + span*(q+np.array([100]*5+[0]))/np.array([200]*5+[100])).astype(int)
            current[2] = min(current[2],int(raw[2])+16)
            current[4] = min(current[4], int(raw[4])+6)
            return {}
        owner.send.side_effect = send
        owner.robot.bus.read.side_effect = lambda k,*a,**kw: -62 if k=="Present_Load" else 49
        now = [0.]
        def wait(dt):
            now[0] += dt
        def run():
            return pair.return_home(owner,ref,wait,Mock(),compensate=True,clock=lambda:now[0])
        with patch.object(feedback, "read_raw", return_value=current):
            self.assertLessEqual(abs(run()[2]-self.q[2]),2)
            owner.robot.bus.read.return_value = -500
            owner.robot.bus.read.side_effect = None
            with self.assertRaises(RuntimeError):
                run()

    def test_stable_gripper_miss_and_single_opening_trim(self):
        ref = anchors.reference(self.report())
        owner = Mock()
        owner.robot.calibration = self.cal
        owner.robot.bus.read.side_effect = lambda k,*a,**kw: 49
        current = self.q.copy()
        current[-1] -= 5
        now = [0.]
        def wait(dt):
            now[0] += dt
        def run():
            return pair.return_home(owner,ref,wait,Mock(),compensate=True,clock=lambda:now[0])
        with patch.object(feedback, "read_raw", return_value=current):
            with self.assertRaisesRegex(pair.ReadyPrecisionError, "夹爪"):
                run()
            goals = [c.args[0][-1] for c in owner.send.call_args_list]
            self.assertEqual(sum(g > ref.follower[-1]+.1 for g in goals),1)
            def follow(q, before_write):
                before_write()
                if q[-1] > ref.follower[-1]+.1:
                    current[-1] += 2
                return {}
            owner.send.side_effect = follow
            self.assertEqual(run()[-1],self.q[-1]-3)
            owner.send.side_effect = None
            current[-1] = self.q[-1]+5
            with self.assertRaises(pair.ReadyPrecisionError):
                run()
            self.assertEqual(current[-1],self.q[-1]+5)

    def test_retry_preserves_elbow_hold_and_expands_gripper_trim(self):
        ref = anchors.reference(self.report())
        owner = Mock()
        owner.robot.calibration = self.cal
        current = self.q.copy()
        current[-1] -= 7
        held = current.copy()
        held[2] -= 16
        def read(k, j, **kw):
            return held[pair.JOINTS.index(j)] if k == 'Goal_Position' else 49
        owner.robot.bus.read.side_effect = read
        lo = np.array([self.cal[j].range_min for j in pair.JOINTS])
        span = np.array([self.cal[j].range_max for j in pair.JOINTS])-lo
        def send(q, before_write):
            before_write()
            raw = (lo+span*(q+np.array([100]*5+[0]))/np.array([200]*5+[100])).astype(int)
            self.assertEqual(raw[2], held[2])
            if raw[-1] > self.q[-1]:
                current[-1] = self.q[-1]-3
            return {}
        owner.send.side_effect = send
        now = [0.]
        def wait(dt):
            now[0] += dt
        with patch.object(feedback, "read_raw", return_value=current):
            result = pair.return_home(owner,ref,wait,Mock(),compensate=True,
                                      retry_band=2,clock=lambda:now[0])
            self.assertEqual(result[-1],self.q[-1]-3)

    def supply_owner(self, *, voltage=None, load=-62):
        owner = Mock()
        owner.robot.calibration = self.cal
        current = self.q.copy()
        lo = np.array([self.cal[j].range_min for j in pair.JOINTS])
        span = np.array([self.cal[j].range_max for j in pair.JOINTS])-lo
        def send(q, before_write):
            before_write()
            current[:] = (lo+span*(q+np.array([100]*5+[0]))/np.array([200]*5+[100])).astype(int).tolist()
            return {}
        owner.send.side_effect = send
        seq = iter(voltage) if voltage is not None else None
        def read(k, j, **kw):
            if k == "Present_Load":
                return load
            if k == "Present_Voltage" and j == "shoulder_lift" and seq is not None:
                try:
                    return next(seq)
                except StopIteration:
                    return 49
            return 49
        owner.robot.bus.read.side_effect = read
        return owner, current

    def test_single_supply_dip_pauses_then_recovers(self):
        ref = anchors.reference(self.report())
        owner, current = self.supply_owner(voltage=[44])
        events, logs = [], []
        now = [0.]
        def wait(dt):
            now[0] += dt
        def log(i, measured, sent, supply=None):
            logs.append(supply)
        with patch.object(feedback, "read_raw", return_value=current):
            result = pair.return_home(owner, ref, wait, log, event=events.append,
                                      clock=lambda: now[0], deadline=10.)
        np.testing.assert_equal(result, self.q)
        self.assertEqual([e["event"] for e in events], ["supply_dip", "supply_recovered"])
        self.assertTrue(logs and logs[0]["shoulder_lift"]["voltage"] == 49)

    def test_three_supply_dips_continue_same_attempt(self):
        ref = anchors.reference(self.report())
        owner, current = self.supply_owner(voltage=[44, 49, 49, 49]*3 + [49]*4)
        events = []
        now = [0.]
        def wait(dt):
            now[0] += dt
        with patch.object(feedback, "read_raw", return_value=current):
            result = pair.return_home(owner, ref, wait, Mock(), event=events.append,
                                      clock=lambda: now[0], deadline=10.)
        np.testing.assert_equal(result, self.q)
        self.assertEqual([e["event"] for e in events], ["supply_dip", "supply_recovered"]*3)

    def test_fourth_supply_dip_locks_session(self):
        ref = anchors.reference(self.report())
        owner, current = self.supply_owner(voltage=[44, 49, 49, 49]*4)
        now = [0.]
        def wait(dt):
            now[0] += dt
        with patch.object(feedback, "read_raw", return_value=current):
            with self.assertRaisesRegex(power.ResetPowerFault, "次数超限"):
                pair.return_home(owner, ref, wait, Mock(), clock=lambda: now[0], deadline=10.)

    def test_sliding_window_supply_pauses_allow_spaced_dips_and_lock_bursts(self):
        owner, current = self.supply_owner(voltage=[45, 48, 48, 48] * 8)
        now = [0.]
        def check(delay=0):
            now[0] += delay
        with patch.object(feedback, "read_raw", return_value=current):
            observe = power.supply_observer(
                owner, check, lambda: None, lambda *a, **kw: None,
                lambda: now[0], .05, pause_window_s=10.0,
            )
            # Four dips spaced 5s apart: 4th dip at t~15s drops the 1st dip from the 10s window.
            for _ in range(4):
                observe()
                now[0] += 5.0
            # Four dips in a tight burst within 10s must still lock.
            with self.assertRaisesRegex(power.ResetPowerFault, "10 s 内超过 3 次"):
                for _ in range(4):
                    observe()
                    now[0] += 1.0

    def test_unrecovered_supply_pause_times_out(self):
        ref = anchors.reference(self.report())
        owner, current = self.supply_owner(voltage=[44] + [46]*40)
        now = [0.]
        def wait(dt):
            now[0] += dt
        with patch.object(feedback, "read_raw", return_value=current):
            with self.assertRaisesRegex(power.ResetPowerFault, "未恢复.*4.4 V"):
                pair.return_home(owner, ref, wait, Mock(), clock=lambda: now[0], deadline=10.)

    def test_mixed_supply_fault_is_not_recoverable_undervoltage(self):
        owner, current = self.supply_owner(voltage=[56, 44, 44])
        with patch.object(feedback, "read_raw", return_value=current):
            observe = power.supply_observer(owner, Mock(), Mock(), Mock(), lambda: 0, .05)
            with self.assertRaises(power.ResetPowerFault):
                observe()
        owner.send.assert_not_called()

    def test_sustained_low_voltage_is_recoverable(self):
        ref = anchors.reference(self.report())
        owner, current = self.supply_owner(voltage=[44]*10)
        now = [0.]
        def wait(dt):
            now[0] += dt
        with patch.object(feedback, "read_raw", return_value=current):
            with self.assertRaisesRegex(power.ResetSupplyError, "4.4 V"):
                pair.return_home(owner, ref, wait, Mock(), clock=lambda: now[0])

    def tracking_owner(self, *, bias=None):
        owner = Mock()
        owner.robot.calibration = self.cal
        current = self.q.copy()
        lo = np.array([self.cal[j].range_min for j in pair.JOINTS])
        span = np.array([self.cal[j].range_max for j in pair.JOINTS])-lo
        def send(q, before_write):
            before_write()
            current[:] = (lo+span*(q+np.array([100]*5+[0]))/np.array([200]*5+[100])).astype(int).tolist()
            for j, offset in (bias or {}).items():
                current[j] += offset
            return {}
        owner.send.side_effect = send
        owner.robot.bus.read.return_value = 49
        return owner, current

    def test_wrist_flex_endpoint_bias_corrects_stable_miss(self):
        ref = anchors.reference(self.report())
        owner, current = self.tracking_owner(bias={3: 5})
        now = [0.]
        def wait(dt):
            now[0] += dt
        with patch.object(feedback, "read_raw", return_value=current):
            result = pair.return_home(owner, ref, wait, Mock(), compensate=True,
                                      clock=lambda: now[0], deadline=10.)
        error_points = abs(result[3]-self.q[3]) * 200 / (self.cal['wrist_flex'].range_max
                                                         - self.cal['wrist_flex'].range_min)
        self.assertLessEqual(error_points, 1.)
        self.assertGreater(result[3], self.q[3])

    def test_stable_precision_miss_stops_early_with_axes(self):
        ref = anchors.reference(self.report())
        owner, current = self.tracking_owner(bias={0: 5})
        log = Mock()
        now = [0.]
        def wait(dt):
            now[0] += dt
        with patch.object(feedback, "read_raw", return_value=current):
            with self.assertRaises(pair.ReadyPrecisionError) as ctx:
                pair.return_home(owner, ref, wait, log, compensate=False,
                                 clock=lambda: now[0], deadline=10.)
        self.assertEqual(ctx.exception.axes, [0])
        endpoint_samples = [c for c in log.call_args_list if c.args[0] == 2]
        self.assertEqual(len(endpoint_samples), 5)

    def test_confirmed_overload_latches(self):
        ref = anchors.reference(self.report())
        owner, current = self.supply_owner(load=-500)
        now = [0.]
        def wait(dt):
            now[0] += dt
        with patch.object(feedback, "read_raw", return_value=current):
            with self.assertRaises(power.ResetPowerFault):
                pair.return_home(owner, ref, wait, Mock(), clock=lambda: now[0])
