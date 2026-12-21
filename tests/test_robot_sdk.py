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

    def test_from_config_lazy_imports_and_camera_handle_flow(self):
        subprocess.run([sys.executable, "-c", """
import sys
from eai_robot import Robot
robot = Robot.from_config("configs/workstation.example.toml")
robot.connect()
cam = robot.camera("top")
assert cam.name == "top" and cam.width == 640 and cam.height == 480
assert not any(m.startswith(('eai_robot.harness','eai_robot.runtime','cv2','serial','torch','lerobot')) for m in sys.modules)
"""], check=True)

        import tempfile
        from pathlib import Path
        import numpy as np
        from eai_robot.robot import CameraObservation
        from test_workstation import _write_station

        class FakeReader:
            def state(self):
                return RobotState("B", "sim-run", True, "idle", (), 5.0, None)

            def look(self, role, *, max_age_ms, timeout):
                return CameraObservation(b"jpg", 1.0, 640, 480, 0, role, "sim-run", 7)

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            profile = _write_station(root, with_wrist=True)
            robot = Robot.from_config(profile, root=root, reader=FakeReader(), backend="sim")
            self.assertIs(robot.connect(), robot)
            self.assertEqual(robot.backend, "sim")
            self.assertEqual(robot.state().arm, "B")
            cam = robot.camera("top")
            obs = cam.look()
            self.assertEqual(obs.sequence, 7)
            pt = robot.to_world(camera="top", pixel=(320, 240), height_mm=20, observation=obs)
            np.testing.assert_allclose(cam.to_pixel(pt, observation=obs), (320, 240), atol=1e-6)
            with self.assertRaises(RuntimeError):
                robot.goto(200, 0, 50)
            with self.assertRaisesRegex(ValueError, "Unsupported backend"):
                Robot.from_config(profile, root=root, backend="unknown_backend")
            with self.assertRaisesRegex(ValueError, "不存在"):
                Robot.from_config("configs/missing.toml", root=root)

    def test_robot_attached_perception_find_and_measure(self):
        from pathlib import Path
        import tempfile
        import cv2
        import numpy as np
        from eai_robot.robot import CameraObservation
        from test_workstation import _write_station

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            profile = _write_station(root)
            img = np.full((480, 640, 3), (120, 120, 120), dtype=np.uint8)
            img[220:260, 300:340] = (30, 80, 230)
            ok, jpeg = cv2.imencode(".jpg", cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
            assert ok

            class BlueReader:
                def state(self):
                    return RobotState("B", "sim-run", True, "idle", (), 5.0, None)

                def look(self, role, *, max_age_ms, timeout):
                    return CameraObservation(jpeg.tobytes(), 1.0, 640, 480, 0, role, "r1", 3)

            robot = Robot.from_config(profile, root=root, reader=BlueReader(), backend="sim")
            found = robot.find("blue cube", camera="top")
            self.assertEqual(len(found), 1)
            oid = found[0].object_id
            self.assertIn(oid, robot.things)
            meas = robot.measure(oid, plane_height_mm=20.0, frame="mat")
            self.assertEqual(meas.height_source, "plane:mat+20mm")
            self.assertAlmostEqual(meas.position_mm[2], 20.0, delta=0.5)
