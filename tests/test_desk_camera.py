"""Camera preview: owner lifetime, mode overlay, frame publication and HTTP guards."""
import json
from http.server import ThreadingHTTPServer
from threading import Thread
import time
from types import SimpleNamespace
import unittest
from unittest import mock
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import cv2
import numpy as np

from eai_robot.applications.desktop.camera import (
    CameraBusy, CameraService, CameraUnavailable, parse_device_list,
)
from eai_robot.applications.desktop.server import make_handler

WIDTH, HEIGHT = 320, 240

FFMPEG_LISTING = """\
[AVFoundation indev @ 0x7a1008140] AVFoundation video devices:
[AVFoundation indev @ 0x7a1008140] [0] GENERAL WEBCAM
[AVFoundation indev @ 0x7a1008140] [1] MacBook Pro相机
[AVFoundation indev @ 0x7a1008140] [2] “yellow submarine”的相机
[AVFoundation indev @ 0x7a1008140] [5] Capture screen 0
[AVFoundation indev @ 0x7a1008140] AVFoundation audio devices:
[AVFoundation indev @ 0x7a1008140] [0] GENERAL WEBCAM
"""

DEVICES = [
    {'index': 0, 'name': 'GENERAL WEBCAM'},
    {'index': 1, 'name': 'MacBook Pro相机'},
]


def marker_frame():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker = cv2.aruco.generateImageMarker(dictionary, 0, 120)
    canvas = np.full((HEIGHT, WIDTH, 3), 255, np.uint8)
    canvas[60:180, 100:220] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
    return canvas


class FakeCapture:
    """Synthetic frames; never opens a device or a window."""

    def __init__(self, index, *, opened=True, failures=0, frame=None):
        self.index = index
        self.opened = opened
        self.failures = failures
        self.released = False
        self.image = marker_frame() if frame == 'marker' else np.zeros((HEIGHT, WIDTH, 3), np.uint8)
        self.props = {}

    def isOpened(self):
        return self.opened

    def set(self, prop, value):
        self.props[prop] = value
        return True

    def get(self, prop):
        return {
            cv2.CAP_PROP_FRAME_WIDTH: self.image.shape[1],
            cv2.CAP_PROP_FRAME_HEIGHT: self.image.shape[0],
        }.get(prop, 0)

    def read(self):
        if self.failures:
            self.failures -= 1
            return False, None
        return True, self.image.copy()

    def release(self):
        self.released = True


class DeviceListingTests(unittest.TestCase):
    def test_video_devices_keep_names_and_indices_and_drop_screen_capture(self):
        self.assertEqual(parse_device_list(FFMPEG_LISTING), [
            {'index': 0, 'name': 'GENERAL WEBCAM'},
            {'index': 1, 'name': 'MacBook Pro相机'},
            {'index': 2, 'name': '“yellow submarine”的相机'},
        ])

    def test_unrelated_output_yields_no_devices(self):
        self.assertEqual(parse_device_list('ffmpeg version 8.0\nError opening input file .'), [])


class CameraServiceTests(unittest.TestCase):
    def service(self, devices=None, **kwargs):
        kwargs.setdefault('device_resolver', lambda: list(devices if devices is not None else DEVICES))
        service = CameraService(**kwargs)
        self.addCleanup(service.stop)
        return service

    def wait_state(self, service, predicate, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            state = service.snapshot()
            if predicate(state):
                return state
            time.sleep(.01)
        self.fail(f'state never matched: {service.snapshot()}')

    def test_raw_mode_publishes_decodable_frames(self):
        service = self.service(capture_factory=lambda index: FakeCapture(index))
        self.assertTrue(service.start(0, 'raw', WIDTH, HEIGHT)['running'])
        jpeg, generation = service.wait_frame(0, timeout=2.0)
        self.assertIsNotNone(jpeg)
        self.assertGreater(generation, 0)
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(image.shape[:2], (HEIGHT, WIDTH))
        state = service.snapshot()
        self.assertGreater(state['frames'], 0)
        self.assertGreaterEqual(state['fps'], 0)
        self.assertLess(state['frame_age_s'], 1.0)

    def test_second_start_is_rejected_until_the_owner_stops(self):
        service = self.service(capture_factory=lambda index: FakeCapture(index))
        service.start(0, 'raw', WIDTH, HEIGHT)
        service.wait_frame(0, timeout=2.0)
        with self.assertRaises(CameraBusy):
            service.start(1, 'aruco', WIDTH, HEIGHT)
        self.assertFalse(service.stop()['running'])
        self.assertTrue(service.start(1, 'raw', WIDTH, HEIGHT)['running'])
        self.assertIsNotNone(service.wait_frame(0, timeout=2.0)[0])

    def test_start_by_name_resolves_the_listed_index(self):
        opened = []

        def factory(index):
            opened.append(index)
            return FakeCapture(index)

        service = self.service(capture_factory=factory)
        state = service.start(mode='raw', width=WIDTH, height=HEIGHT, name='MacBook Pro相机')
        self.assertEqual(state['name'], 'MacBook Pro相机')
        self.assertEqual(state['index'], 1)
        self.assertEqual(opened, [1])
        self.assertIsNotNone(service.wait_frame(0, timeout=2.0)[0])

    def test_unknown_name_is_refused_and_never_falls_back_to_another_camera(self):
        opened = []
        service = self.service(capture_factory=lambda index: opened.append(index) or FakeCapture(index))
        with self.assertRaises(CameraUnavailable) as caught:
            service.start(name='不存在的相机')
        self.assertIn('GENERAL WEBCAM', str(caught.exception))
        self.assertEqual(opened, [])

    def test_missing_selection_is_refused(self):
        service = self.service(capture_factory=lambda index: FakeCapture(index))
        with self.assertRaisesRegex(ValueError, '未选择相机'):
            service.start()

    def test_invalid_settings_are_rejected_before_opening_the_device(self):
        opened = []
        service = self.service(capture_factory=lambda index: opened.append(index) or FakeCapture(index))
        for arguments in ((-1, 'raw', WIDTH, HEIGHT), (9, 'raw', WIDTH, HEIGHT),
                          (0, 'edge', WIDTH, HEIGHT), (0, 'raw', 40, HEIGHT),
                          (0, 'raw', WIDTH, 4000), (True, 'raw', WIDTH, HEIGHT)):
            with self.assertRaises(ValueError):
                service.start(*arguments)
        self.assertEqual(opened, [])

    def test_device_open_failure_is_reported_and_a_new_session_can_start(self):
        devices = {'opened': False}
        service = self.service(capture_factory=lambda index: FakeCapture(index, opened=devices['opened']))
        service.start(0)
        state = self.wait_state(service, lambda item: item['error'] is not None)
        self.assertFalse(state['running'])
        self.assertIn('无法打开相机', state['error'])
        devices['opened'] = True
        self.assertTrue(service.start(0)['running'])
        self.assertIsNotNone(service.wait_frame(0, timeout=2.0)[0])

    def test_repeated_read_failures_end_the_session(self):
        service = self.service(capture_factory=lambda index: FakeCapture(index, failures=40))
        service.start(0)
        state = self.wait_state(service, lambda item: item['error'] is not None, timeout=5.0)
        self.assertIn('读帧失败', state['error'])
        self.assertFalse(state['running'])

    def test_aruco_mode_reports_detected_marker_ids(self):
        service = self.service(capture_factory=lambda index: FakeCapture(index, frame='marker'))
        service.start(0, 'aruco', WIDTH, HEIGHT)
        state = self.wait_state(service, lambda item: item['frames'] > 0)
        self.assertEqual(state['markers'], [0])
        self.assertIsNotNone(service.wait_frame(0, timeout=2.0)[0])

    def test_raw_mode_never_claims_marker_ids(self):
        service = self.service(capture_factory=lambda index: FakeCapture(index, frame='marker'))
        service.start(0, 'raw', WIDTH, HEIGHT)
        state = self.wait_state(service, lambda item: item['frames'] > 0)
        self.assertEqual(state['markers'], [])

    def test_stop_releases_the_device_and_ends_the_stream(self):
        created = []

        def factory(index):
            created.append(FakeCapture(index))
            return created[-1]

        service = self.service(capture_factory=factory)
        service.start(0)
        service.wait_frame(0, timeout=2.0)
        state = service.stop()
        self.assertFalse(state['running'])
        self.assertIsNone(state['frame_age_s'])
        self.assertTrue(created[0].released)
        self.assertIsNone(service.wait_frame(0, timeout=.1)[0])
        self.assertFalse(service.stop()['running'])


class CameraHttpTests(unittest.TestCase):
    def test_camera_routes_keep_local_host_and_header_guards(self):
        service = CameraService(capture_factory=lambda index: FakeCapture(index))
        desk = SimpleNamespace(snapshot=lambda: {}, submit=lambda *args: None)
        server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(desk, 'FAKE', None, service))
        Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(service.stop)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        base = f'http://127.0.0.1:{server.server_port}'
        self.assertFalse(json.load(urlopen(base + '/api/camera/state'))['running'])

        body = json.dumps({'index': 0, 'mode': 'raw', 'width': WIDTH, 'height': HEIGHT}).encode()
        headers = {'Content-Type': 'application/json'}
        with self.assertRaises(HTTPError) as caught:
            urlopen(Request(base + '/api/camera/start', data=body, headers=headers))
        self.assertEqual(caught.exception.code, 403)

        started = json.load(urlopen(Request(
            base + '/api/camera/start', data=body, headers={**headers, 'X-Arm-Desk': '1'})))
        self.assertTrue(started['running'])
        self.assertIsNotNone(service.wait_frame(0, timeout=2.0)[0])

        stopped = json.load(urlopen(Request(
            base + '/api/camera/stop', data=b'{}', headers={**headers, 'X-Arm-Desk': '1'})))
        self.assertFalse(stopped['running'])

        invalid = json.dumps({'index': 0, 'mode': 'nope'}).encode()
        with self.assertRaises(HTTPError) as caught:
            urlopen(Request(base + '/api/camera/start', data=invalid,
                            headers={**headers, 'X-Arm-Desk': '1'}))
        self.assertEqual(caught.exception.code, 400)

    def test_stream_endpoint_emits_multipart_jpeg_frames(self):
        service = CameraService(capture_factory=lambda index: FakeCapture(index))
        desk = SimpleNamespace(snapshot=lambda: {}, submit=lambda *args: None)
        server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(desk, 'FAKE', None, service))
        Thread(target=server.serve_forever, daemon=True).start()
        base = f'http://127.0.0.1:{server.server_port}'
        headers = {'Content-Type': 'application/json', 'X-Arm-Desk': '1'}
        body = json.dumps({'index': 0, 'mode': 'raw', 'width': WIDTH, 'height': HEIGHT}).encode()
        try:
            urlopen(Request(base + '/api/camera/start', data=body, headers=headers))
            service.stop()
            with self.assertRaises(HTTPError) as caught:
                urlopen(base + '/api/camera/stream.mjpg')
            self.assertEqual(caught.exception.code, 409)
            urlopen(Request(base + '/api/camera/start', data=body, headers=headers))
            response = urlopen(base + '/api/camera/stream.mjpg', timeout=5)
            try:
                self.assertEqual(response.headers.get_content_type(), 'multipart/x-mixed-replace')
                chunk = response.read(1024)
            finally:
                response.close()
            self.assertIn(b'--frame', chunk)
            self.assertIn(b'Content-Type: image/jpeg', chunk)
            self.assertIn(b'\xff\xd8', chunk)
        finally:
            service.stop()
            server.server_close()
            server.shutdown()


    def test_frame_endpoint_returns_one_jpeg_and_refuses_when_idle(self):
        service = CameraService(capture_factory=lambda index: FakeCapture(index))
        desk = SimpleNamespace(snapshot=lambda: {}, submit=lambda *args: None)
        server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(desk, 'FAKE', None, service))
        Thread(target=server.serve_forever, daemon=True).start()
        base = f'http://127.0.0.1:{server.server_port}'
        headers = {'Content-Type': 'application/json', 'X-Arm-Desk': '1'}
        body = json.dumps({'index': 0, 'mode': 'raw', 'width': WIDTH, 'height': HEIGHT}).encode()
        try:
            with self.assertRaises(HTTPError) as caught:
                urlopen(base + '/api/camera/frame.jpg')
            self.assertEqual(caught.exception.code, 409)
            urlopen(Request(base + '/api/camera/start', data=body, headers=headers))
            self.assertIsNotNone(service.wait_frame(0, timeout=2.0)[0])
            response = urlopen(base + '/api/camera/frame.jpg', timeout=5)
            payload = response.read()
            try:
                self.assertEqual(response.headers.get_content_type(), 'image/jpeg')
            finally:
                response.close()
            self.assertTrue(payload.startswith(b'\xff\xd8'))
        finally:
            service.stop()
            server.server_close()


class CameraDeviceListingTests(unittest.TestCase):
    """The page must not fall back to whichever lens enumerates at index 0."""

    def serve(self, service):
        desk = SimpleNamespace(snapshot=lambda: {}, submit=lambda *args: None)
        server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(desk, 'FAKE', None, service))
        Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        return f'http://127.0.0.1:{server.server_port}'

    def test_unconfigured_machine_prefers_the_external_camera(self):
        devices = [{'index': 1, 'name': 'MacBook Pro相机'},
                   {'index': 2, 'name': 'GENERAL WEBCAM'}]
        service = CameraService(device_resolver=lambda: devices)
        with mock.patch('eai_robot.applications.desktop.server.default_camera_index',
                        return_value=None):
            payload = json.load(urlopen(self.serve(service) + '/api/camera/devices'))
        self.assertEqual(payload['default_index'], 2)

    def test_configured_index_wins_over_the_ranking(self):
        devices = [{'index': 1, 'name': 'MacBook Pro相机'},
                   {'index': 2, 'name': 'GENERAL WEBCAM'}]
        service = CameraService(device_resolver=lambda: devices)
        with mock.patch('eai_robot.applications.desktop.server.default_camera_index',
                        return_value=1):
            payload = json.load(urlopen(self.serve(service) + '/api/camera/devices'))
        self.assertEqual(payload['default_index'], 1)

    def test_enumeration_failure_is_reported_not_raised(self):
        def broken():
            raise CameraUnavailable('ffmpeg 不可用')
        service = CameraService(device_resolver=broken)
        payload = json.load(urlopen(self.serve(service) + '/api/camera/devices'))
        self.assertEqual(payload['devices'], [])
        self.assertIsNone(payload['default_index'])
        self.assertIn('ffmpeg', payload['error'])


if __name__ == '__main__':
    unittest.main()
