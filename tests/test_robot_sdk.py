import subprocess
import sys
import unittest
from unittest.mock import patch

from eai_robot import Robot
from eai_robot.robot import RobotState


class SDKTests(unittest.TestCase):
    def test_import(self):
        subprocess.run([sys.executable, "-c", """
import sys
from eai_robot import Robot
assert not any(m.startswith(('eai_robot.harness','eai_robot.runtime','cv2','serial','torch','lerobot')) for m in sys.modules)
"""], check=True)

    def test_fake_runtime(self):
        class Fake:
            def state(self):
                return RobotState("B", "run", True, "idle", (), None, None)

        with Robot.connect(reader=Fake()) as robot:
            self.assertEqual(robot.state().arm, "B")
            with self.assertRaises(RuntimeError):
                robot.goto(0, 0, 0)
        with self.assertRaises(RuntimeError):
            robot.state()

    @patch("eai_robot.runtime.arm_broker.request")
    def test_state_and_exception_detach(self, request):
        joint = dict(name="wrist_roll", raw=441, ratio=.4, voltage=5, torque=1,
                     status=0, temperature=32)
        request.return_value = dict(ok=True, arm="B", run="r", state=dict(
            connected=True, motion="idle", joints=[joint], feedback_age_ms=8,
            targets=[420], error=None))
        with self.assertRaises(InterruptedError):
            with Robot.connect() as robot:
                state = robot.state()
                self.assertIsNone(state.joints[0].goal_raw)
                self.assertEqual(state.joints[0].present_raw, 441)
                raise InterruptedError
        request.assert_called_once_with("state", {})

    @patch("eai_robot.runtime.camera_broker.Observer.read")
    def test_frame(self, read):
        read.return_value = b"jpeg", dict(monotonic=1., width=640, height=480,
                                          rotation=180, run="r", seq=42)
        with Robot.connect() as robot:
            frame = robot.look("top", max_age_ms=100)
            self.assertEqual((frame.rotation_deg, frame.sequence), (180, 42))
            read.assert_called_once_with("top", max_age_ms=100, timeout=1.0)
