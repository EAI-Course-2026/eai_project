import tempfile
from pathlib import Path
from unittest import TestCase

import numpy as np

from eai_robot import Robot
from eai_robot.robot import CameraObservation
from eai_robot.calibration.workstation import load_workstation
from test_workstation import _write_station


class ProjectionTests(TestCase):
    def client(self, **options):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        return Robot.connect(workstation=load_workstation(_write_station(root, **options), root=root))

    def test_base_mm(self):
        with self.client() as robot:
            point = robot.to_world((320, 240))
            np.testing.assert_allclose(point.xyz_mm, (200, 0, -18.5))
            top = robot.to_world((420, 240), plane_height_mm=20)
            np.testing.assert_allclose(top.xyz_mm, (296, 0, 1.5))
            depth = robot.to_world((420, 240), depth_mm=480)
            np.testing.assert_allclose(top.xyz_mm, depth.xyz_mm)
            with self.assertRaises(ValueError):
                robot.to_world((320, 240), plane_height_mm=0, depth_mm=25)

    def test_display_rotation(self):
        with self.client() as robot:
            for angle, pixel in [(0,(420,240)),(90,(239,420)),(180,(219,239)),(270,(240,219))]:
                size = (480,640) if angle % 180 else (640,480)
                obs = CameraObservation(b"", 0., *size, angle, "top", "r", 3)
                point = robot.to_world(pixel, observation=obs, plane_height_mm=20)
                np.testing.assert_allclose(point.xyz_mm, (296, 0, 1.5))
                self.assertEqual(point.frame_id, ("r", 3))
                np.testing.assert_allclose(robot.to_pixel(point, observation=obs), pixel)

    def test_missing_registration(self):
        with self.client(include_mat_registration=False) as robot:
            with self.assertRaises(ValueError):
                robot.to_world((320, 240))
            point = robot.to_world((320, 240), frame="mat")
            self.assertEqual(point.frame, "mat")
