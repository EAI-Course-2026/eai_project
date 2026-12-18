import unittest
from unittest.mock import Mock
import numpy as np

from eai_robot.policy.execution.ready import ReturnPath, policy_entry


class TestReady(unittest.TestCase):
    def setUp(self):
        self.start = np.array([5., 0, 20, 0, 0, 15])
        self.end = self.start.copy()
        self.end[0] = 0
        self.path = [self.start]*5 + [(self.start + self.end)/2] + [self.end]*5
        self.route = ReturnPath.teach(self.path, self.end, 15)
        self.now = 0
        self.q = self.start.copy()
        self.arm = Mock()
        self.arm.health.return_value = dict(torque_ok=True, alarm=False)
        self.arm.feedback.side_effect = lambda: self.q.copy()
        self.arm.send.side_effect = self.send
        self.log = Mock()

    def send(self, action, *, before_write):
        before_write()
        self.q = action.copy()
        return dict(enumerate(action))

    def read(self, timeout):
        self.now += timeout

    def play(self, read=None):
        return self.route.run(self.arm, read or self.read, self.log, clock=lambda: self.now)

    def test_return(self):
        np.testing.assert_allclose(self.play(), self.end)
        targets = np.array([x.args[0] for x in self.arm.send.call_args_list])
        self.assertLessEqual(np.abs(np.diff(targets, axis=0)).max(), 1.00001)
        self.assertEqual(self.log.call_count, len(targets))
        self.arm.enable_motion.assert_not_called()

    def test_stop_before_second_command(self):
        def key(timeout):
            self.read(timeout)
            if self.log.called:
                return 's'
        with self.assertRaises(InterruptedError):
            self.play(key)
        self.assertEqual(self.arm.send.call_count, 1)

    def test_bad_entry_or_alarm(self):
        self.q[2] += 3
        with self.assertRaises(RuntimeError):
            self.play()
        self.q = self.start.copy()
        self.arm.health.return_value['alarm'] = True
        with self.assertRaises(RuntimeError):
            self.play()
        self.arm.send.assert_not_called()

    def test_late_write(self):
        def late(action, *, before_write):
            self.now += .1
            return self.send(action, before_write=before_write)
        self.arm.send.side_effect = late
        with self.assertRaises(TimeoutError):
            self.play()
        self.log.assert_not_called()

    def test_stalled(self):
        self.arm.send.side_effect = lambda action, **kw: {}
        with self.assertRaises(RuntimeError):
            self.play()

    def test_bad_teaching(self):
        for axis, value in [(1, 99), (2, float('nan')), (5, 30), (0, 50)]:
            states = np.array(self.path)
            states[5, axis] = value
            with self.assertRaises(ValueError):
                ReturnPath.teach(states, self.end, 15)

    def test_policy_entry(self):
        flags = dict(scene_ok=True, fresh=True, empty=True, profile_matches=True)
        poses = [self.end]*5
        self.assertTrue(policy_entry(poses, self.end, **flags))
        for flag in flags:
            self.assertFalse(policy_entry(poses, self.end, **{**flags, flag: False}))
        self.assertFalse(policy_entry(poses[:4], self.end, **flags))
        self.assertFalse(policy_entry([self.start]*5, self.end, **flags))
        self.assertFalse(policy_entry(poses+[self.end+.7], self.end, **flags))

    def test_recorder_teach_and_return_requires_realign(self):
        from contextlib import ExitStack, redirect_stdout
        import io
        from pathlib import Path
        from types import SimpleNamespace
        from unittest.mock import patch
        from eai_robot.applications.tools import demos

        manifest = SimpleNamespace(data={"action_hz": 15}, fingerprint="test")
        card = dict(scene_id="one", task="pick")
        journal = SimpleNamespace(index=16, stop_key="s", directory=Path("fake"))
        annotation = dict(stage_starts=[0], task_end_frame_exclusive=3)
        keys = iter("earurgqx")
        reference = Mock()
        reference.target.return_value = self.end
        arm = Mock()
        arm.feedback.return_value = self.end

        def capture(*args, **kwargs):
            if capture.count:
                arm.feedback.return_value = self.start
            capture.count += 1
            return journal

        capture.count = 0
        out = io.StringIO()
        with ExitStack() as stack:
            stack.enter_context(redirect_stdout(out))
            def stub(name, **kwargs):
                return stack.enter_context(patch.object(demos, name, **kwargs))
            stub("leader_state")
            stub("capture_alignment", return_value=reference)
            stub("print_collection_progress", return_value=card)
            stub("print_progress")
            stub("capture_episode", side_effect=capture)
            stub("teach_return", return_value=self.route)
            stub("write_json")
            keep = stub("keep_episode")
            run = stub("return_after_keep")
            stack.enter_context(patch.object(demos.collection, "read_collection", return_value=dict(annotation=annotation)))
            demos.operate(Path("."), Mock(), arm, manifest, "pick", "train", "one",
                          lambda timeout=None: next(keys) if timeout is None else None,
                          group="A", auto_reset=True)
        self.assertEqual(keep.call_count, 2)
        run.assert_called_once()
        self.assertEqual(out.getvalue().count("手动将 A 摆到"), 2)
