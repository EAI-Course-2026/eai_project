"""Rotating and mirroring the picture: pure transform, live service state, HTTP, CLI."""

import contextlib
import importlib.util
import io
import json
from http.server import ThreadingHTTPServer
from pathlib import Path
from threading import Thread
from types import SimpleNamespace
import tempfile
import time
import unittest
from unittest import mock
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import cv2
import numpy as np

from eai_robot.runtime.camera import CameraService
from eai_robot.interfaces.desktop.server import make_handler
from eai_robot.perception.capture.orientation import (
    apply_orientation, describe, normalize_rotation,
)

ROOT = Path(__file__).resolve().parents[1]
SIZE = (240, 320)  # height, width — deliberately not square


def marked_frame():
    """Top-left pixel is the only bright one, so a turn shows up as a move."""
    frame = np.zeros((SIZE[0], SIZE[1], 3), np.uint8)
    frame[0, 0] = (0, 0, 255)
    return frame


class FakeCapture:
    def __init__(self, frame=None):
        self.frame = marked_frame() if frame is None else frame
        self.released = False

    def isOpened(self):
        return True

    def set(self, prop, value):
        return True

    def get(self, prop):
        return {3: SIZE[1], 4: SIZE[0]}.get(prop, 0)

    def read(self):
        return True, self.frame.copy()

    def release(self):
        self.released = True


def load_script():
    spec = importlib.util.spec_from_file_location(
        "camera_probe_orientation", ROOT / "scripts/diagnostics/camera_probe.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class TransformTests(unittest.TestCase):
    def test_quarter_turn_swaps_the_axes_and_moves_the_corner(self):
        turned = apply_orientation(marked_frame(), 90)
        self.assertEqual(turned.shape[:2], (SIZE[1], SIZE[0]))
        self.assertEqual(int(turned[0, SIZE[0] - 1, 2]), 255)

    def test_half_turn_moves_the_corner_to_the_far_side(self):
        turned = apply_orientation(marked_frame(), 180)
        self.assertEqual(turned.shape[:2], SIZE)
        self.assertEqual(int(turned[SIZE[0] - 1, SIZE[1] - 1, 2]), 255)

    def test_mirror_only_moves_the_corner_across_its_own_axis(self):
        sideways = apply_orientation(marked_frame(), 0, "horizontal")
        self.assertEqual(int(sideways[0, SIZE[1] - 1, 2]), 255)
        upside = apply_orientation(marked_frame(), 0, "vertical")
        self.assertEqual(int(upside[SIZE[0] - 1, 0, 2]), 255)

    def test_rotation_runs_before_mirroring(self):
        # Turn puts the corner at the top-right of a portrait frame; mirroring
        # then sends it back to the left. Mirroring first would land elsewhere.
        turned = apply_orientation(marked_frame(), 90, "horizontal")
        self.assertEqual(turned.shape[:2], (SIZE[1], SIZE[0]))
        self.assertEqual(int(turned[0, 0, 2]), 255)

    def test_negative_quarter_turns_fold_into_the_cycle(self):
        self.assertEqual(normalize_rotation(-90), 270)
        self.assertEqual(normalize_rotation(360 - 180), 180)
        self.assertEqual(apply_orientation(marked_frame(), -90).shape[:2], (SIZE[1], SIZE[0]))

    def test_rejects_angles_that_are_not_quarter_turns(self):
        with self.assertRaises(ValueError):
            normalize_rotation(45)
        with self.assertRaises(ValueError):
            apply_orientation(marked_frame(), 0, "diagonal")

    def test_label_reads_the_way_an_operator_thinks(self):
        self.assertEqual(describe(0, "none"), "0°")
        self.assertEqual(describe(90), "顺时针 90°")
        self.assertIn("镜像 左右", describe(0, "horizontal"))


class ServiceOrientationTests(unittest.TestCase):
    def service(self):
        return CameraService(capture_factory=lambda index: FakeCapture())

    def start(self, service, **kwargs):
        service.start(0, 'raw', SIZE[1], SIZE[0], **kwargs)
        self.addCleanup(service.stop)
        jpeg, generation = service.wait_frame(0, timeout=2.0)
        self.assertIsNotNone(jpeg)
        return jpeg, generation

    def test_start_can_apply_a_turn(self):
        service = self.service()
        jpeg, _ = self.start(service, rotation=90)
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(image.shape[:2], (SIZE[1], SIZE[0]))
        self.assertEqual(service.snapshot()['frame_width'], SIZE[0])
        self.assertEqual(service.snapshot()['frame_height'], SIZE[1])

    def test_turning_while_running_needs_no_restart(self):
        service = self.service()
        _, generation = self.start(service)
        service.set_orientation(90)
        # The frame already in flight when the turn was requested still arrives
        # unrotated; the session stays up and the next ones carry the turn.
        deadline, shape = time.monotonic() + 2.0, None
        while time.monotonic() < deadline:
            jpeg, generation = service.wait_frame(generation, timeout=0.5)
            if jpeg is None:
                break
            image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            shape = image.shape[:2]
            if shape == (SIZE[1], SIZE[0]):
                break
        self.assertEqual(shape, (SIZE[1], SIZE[0]))
        self.assertTrue(service.snapshot()['running'])
        self.assertEqual(service.snapshot()['rotation'], 90)

    def test_orientation_survives_a_stop_and_start(self):
        service = self.service()
        self.start(service)
        service.set_orientation(180, "vertical")
        service.stop()
        service.start(0, 'raw', SIZE[1], SIZE[0])
        self.addCleanup(service.stop)
        self.assertEqual(service.snapshot()['mirror'], 'vertical')

    def test_empty_request_is_refused(self):
        with self.assertRaises(ValueError):
            self.service().set_orientation()

    def test_bad_values_are_refused_before_the_thread_starts(self):
        service = self.service()
        with self.assertRaises(ValueError):
            service.start(0, 'raw', SIZE[1], SIZE[0], rotation=45)
        self.assertFalse(service.snapshot()['running'])


class OrientationHttpTests(unittest.TestCase):
    def setUp(self):
        service = CameraService(capture_factory=lambda index: FakeCapture())
        desk = SimpleNamespace(snapshot=lambda: {}, submit=lambda *args: None)
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(desk, 'FAKE', None, service))
        Thread(target=self.server.serve_forever, daemon=True).start()
        self.service = service
        self.base = f'http://127.0.0.1:{self.server.server_port}'
        self.addCleanup(service.stop)
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def post(self, path, payload):
        body = json.dumps(payload).encode()
        headers = {'Content-Type': 'application/json', 'X-Arm-Desk': '1'}
        return json.load(urlopen(Request(self.base + path, data=body, headers=headers)))

    def test_orientation_endpoint_turns_the_running_preview(self):
        started = self.post('/api/camera/start',
                            {'index': 0, 'mode': 'raw', 'width': SIZE[1], 'height': SIZE[0]})
        self.assertEqual(started['rotation'], 0)
        turned = self.post('/api/camera/orientation', {'rotation': 270})
        self.assertEqual(turned['rotation'], 270)
        self.assertEqual(turned['frame_width'], SIZE[0])
        self.assertTrue(turned['running'])

    def test_bad_orientation_is_a_client_error(self):
        with self.assertRaises(HTTPError) as caught:
            self.post('/api/camera/orientation', {'rotation': 45})
        self.assertEqual(caught.exception.code, 400)


class ProbeOrientationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.script = load_script()

    def test_saved_frame_carries_the_requested_turn(self):
        working = {'index': 0, 'opened': True, 'read': 30, 'width': SIZE[1],
                   'height': SIZE[0], 'fps': 30.0, 'error': None}
        with tempfile.TemporaryDirectory() as directory:
            output = io.StringIO()
            with mock.patch.object(self.script, 'list_devices',
                                   return_value=[{'index': 0, 'name': 'GENERAL WEBCAM'}]), \
                 mock.patch.object(self.script, 'run_probe', return_value=(working, '')), \
                 mock.patch.object(self.script, 'grab_frame',
                                   return_value=(marked_frame(), None)), \
                 contextlib.redirect_stdout(output):
                code = self.script.main(['--save', '--rotate', '90',
                                         '--output-dir', directory])
            self.assertEqual(code, 0)
            saved = cv2.imread(str(next(Path(directory).rglob('frame.jpg'))))
        self.assertEqual(saved.shape[:2], (SIZE[1], SIZE[0]))

    def test_unknown_rotation_is_refused_by_the_parser(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            self.script.parse_args(['--rotate', '45'])


if __name__ == '__main__':
    unittest.main()
