import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np

from eai_robot.interfaces.cli import demos
from eai_robot.runtime.execution import power
from eai_robot.control.reset import pair_ready as pair
from eai_robot.control.reset.reset import ResetSkill


class ResetTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.skill = ResetSkill(Mock(), Mock(), True)

    def run_reset(self, **kwargs):
        return self.skill.reset(trace=self.root/'log', **kwargs)

    @patch.object(pair, 'return_home')
    def test_retry_precision_only(self, home):
        home.side_effect = [pair.ReadyPrecisionError(), pair.ReadyPrecisionError(), np.zeros(6)]
        self.run_reset(read_key=lambda t: None)
        self.assertEqual([c.kwargs["retry_band"] for c in home.call_args_list], [1.5,2,2.5])

    @patch.object(pair, 'return_home')
    def test_tracking_retry_requires_progress(self, home):
        home.side_effect = [
            pair.ResetIncomplete("stall", start_error=[10., 5., 0., 0., 0., 0.],
                                 end_error=[8., 5., 0., 0., 0., 0.], axes=[0]),
            np.zeros(6)]
        result = self.run_reset(read_key=lambda t: None)
        self.assertEqual([c.kwargs["retry_band"] for c in home.call_args_list], [1.5, 2])
        np.testing.assert_equal(result, np.zeros(6))

    @patch.object(pair, 'return_home')
    def test_no_progress_incomplete_not_retried(self, home):
        home.side_effect = pair.ResetIncomplete(
            "stall", start_error=[10., 10., 0., 0., 0., 0.],
            end_error=[8., 9.5, 0., 0., 0., 0.], axes=[1])
        with self.assertRaises(pair.ResetIncomplete):
            self.run_reset(read_key=lambda t: None)
        home.assert_called_once()

    @patch.object(pair, 'return_home')
    def test_blocked_axis_progress_wins_over_other_axes(self, home):
        home.side_effect = [
            pair.ResetIncomplete("stall", start_error=[10., 10., 0., 0., 0., 0.],
                                 end_error=[10., 8.5, 0., 0., 0., 0.], axes=[1]),
            np.zeros(6)]
        self.run_reset(read_key=lambda t: None)
        self.assertEqual(len(home.call_args_list), 2)
        lines = [json.loads(line) for line in (self.root/'log').read_text().splitlines()]
        incomplete = next(line for line in lines if "incomplete" in line)
        self.assertEqual(incomplete["axes"], [1])
        self.assertEqual(incomplete["delta"], [0.0, 1.5, 0.0, 0.0, 0.0, 0.0])

    @patch.object(pair, 'return_home')
    def test_supply_error_not_retried(self, home):
        home.side_effect = power.ResetSupplyError("欠压")
        with self.assertRaises(power.ResetSupplyError):
            self.run_reset(read_key=lambda t: None)
        home.assert_called_once()

    @patch.object(pair, 'return_home')
    def test_total_deadline_before_attempt(self, home):
        skill = ResetSkill(Mock(), Mock(), True, deadline_s=0)
        with self.assertRaises(pair.ResetDeadline):
            skill.reset(read_key=lambda t: None, trace=self.root/'log')
        home.assert_not_called()

    @patch.object(pair, 'return_home')
    def test_precision_miss_on_fixed_axis_not_retried(self, home):
        home.side_effect = pair.ReadyPrecisionError("固定轴残留", axes=[0])
        with patch.object(pair, 'ENDPOINT_CAPS', (0, 9, 20, 8, 4, 0)):
            with self.assertRaises(pair.ReadyPrecisionError):
                self.run_reset(read_key=lambda t: None)
        home.assert_called_once()

    @patch.object(pair, 'return_home')
    def test_precision_miss_on_compensated_axis_retried(self, home):
        home.side_effect = [pair.ReadyPrecisionError("肩转残留", axes=[0]), np.zeros(6)]
        self.run_reset(read_key=lambda t: None)
        self.assertEqual(len(home.call_args_list), 2)

    @patch.object(pair, 'return_home')
    def test_deadline_reports_previous_failure(self, home):
        home.side_effect = [
            pair.ReadyPrecisionError("腕俯仰 实测 762，目标 757", axes=[3]),
            pair.ResetDeadline("回位总时限到")]
        with self.assertRaisesRegex(pair.ResetDeadline, "第 2 次尝试.*第 1 次.*腕俯仰"):
            self.run_reset(read_key=lambda t: None)
        self.assertEqual(len(home.call_args_list), 2)

    @patch.object(pair, 'return_home')
    def test_trace_records_event_and_supply(self, home):
        def fake(owner, anchor, read_key, log, **kw):
            kw["event"]({"event": "supply_dip", "detail": "4.4 V"})
            log(1, np.zeros(6), {}, supply={"shoulder_lift": {"load": 206, "voltage": 44}})
            return np.zeros(6)
        home.side_effect = fake
        self.run_reset(read_key=lambda t: None)
        lines = [json.loads(line) for line in (self.root/'log').read_text().splitlines()]
        self.assertTrue(any(line.get("event") == "supply_dip" for line in lines))
        self.assertTrue(any(line.get("supply", {}).get("shoulder_lift", {}).get("voltage") == 44
                            for line in lines))

    @patch.object(pair, 'return_home')
    def test_no_retry_fault(self, home):
        home.side_effect = RuntimeError("motor alarm")
        with self.assertRaisesRegex(RuntimeError, 'alarm'):
            self.run_reset(read_key=Mock())
        home.assert_called_once()

    @patch.object(pair, 'return_home')
    def test_cancel_retry(self, home):
        home.side_effect = pair.ReadyPrecisionError()
        with self.assertRaises(pair.ResetCancelled):
            self.run_reset(read_key=lambda t: 's')
        home.assert_called_once()

    def test_keep_before_reset_and_manual_retry(self):
        keys = iter("earkhhqx")
        events = []
        journal = SimpleNamespace(index=12,stop_key='s',directory=self.root)
        card = dict(scene_id='one', task='pick')
        def stub(module,name,**kw):
            return self.enterContext(patch.object(module,name,**kw))
        stub(demos,'leader_state')
        stub(demos,'print_collection_progress',return_value=card)
        stub(demos,'print_progress')
        stub(demos.collection,'read_collection',return_value={})
        stub(pair,'validate_start')
        stub(pair,'check_pair',return_value=Mock())
        capture = stub(demos,'capture_episode',return_value=journal)
        stub(demos,'keep_episode',side_effect=lambda *a: events.append('keep'))
        def reset(**kw):
            events.append('reset')
            if len(events)<4:
                raise pair.ResetIncomplete("stall")
        stub(ResetSkill,'reset',side_effect=reset)
        demos.operate(self.root,Mock(),Mock(),SimpleNamespace(data={}),"pick","train","one",
                      lambda:next(keys),group="A",auto_reset=True,anchor=Mock())
        self.assertTrue(capture.call_args.kwargs['card']['task_only'])
        self.assertEqual(events,['keep','reset','reset','reset'])

    def test_keep_before_reset_and_supply_retry(self):
        keys = iter("earkhqx")
        events = []
        journal = SimpleNamespace(index=12, stop_key='s', directory=self.root)
        card = dict(scene_id='one', task='pick')
        def stub(module, name, **kw):
            return self.enterContext(patch.object(module, name, **kw))
        stub(demos, 'leader_state')
        stub(demos, 'print_collection_progress', return_value=card)
        stub(demos, 'print_progress')
        stub(demos.collection, 'read_collection', return_value={})
        stub(pair, 'validate_start')
        stub(pair, 'check_pair', return_value=Mock())
        stub(demos, 'capture_episode', return_value=journal)
        stub(demos, 'keep_episode', side_effect=lambda *a: events.append('keep'))
        def reset(**kw):
            events.append('reset')
            if len(events) == 2:
                raise power.ResetSupplyError("shoulder_lift 负载或供电异常 206, 4.4 V")
        stub(ResetSkill, 'reset', side_effect=reset)
        demos.operate(self.root, Mock(), Mock(), SimpleNamespace(data={}), "pick", "train", "one",
                      lambda: next(keys), group="A", auto_reset=True, anchor=Mock())
        self.assertEqual(events, ['keep', 'reset', 'reset'])

    def test_full_task_boundary(self):
        card=dict(collection_group='A',instructions=['pick'],task_only=True)
        annotation=dict(task_end_frame_exclusive=12,stage_starts=[0],instructions=['pick'])
        demos.collection.validate_annotation(card,annotation,12)
        del card['task_only']
        with self.assertRaises(ValueError):
            demos.collection.validate_annotation(card,annotation,12)
