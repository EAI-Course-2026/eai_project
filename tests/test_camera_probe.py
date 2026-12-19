"""Camera CLI: device ranking, probe report, and the advice printed on failure."""

import contextlib
import importlib.util
import io
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import numpy as np

from eai_robot.perception.capture.devices import (
    CameraUnavailable, default_device, grab_frame, is_internal, list_devices,
    open_capture, out_of_range, parse_avfoundation_listing, parse_device_list,
    permission_denied, probe_device, resolve_device,
)
from eai_robot.perception.capture.diagnosis import diagnose

ROOT = Path(__file__).resolve().parents[1]
DEVICES = [
    {'index': 0, 'name': 'MacBook Pro相机'},
    {'index': 2, 'name': 'GENERAL WEBCAM'},
]
PERMISSION_LOG = 'OpenCV: not authorized to capture video (status 0), requesting...'
FRAME = np.zeros((48, 64, 3), np.uint8)


def load_script():
    spec = importlib.util.spec_from_file_location(
        "camera_probe_under_test", ROOT / "scripts/diagnostics/camera_probe.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakeCapture:
    """Minimal VideoCapture stand-in with a fixed number of good reads."""

    def __init__(self, opened=True, good_reads=3):
        self._opened = opened
        self._good = good_reads
        self._width, self._height = 640, 480
        self.released = False

    def isOpened(self):
        return self._opened

    def set(self, prop, value):
        if prop == 3:
            self._width = int(value)
        elif prop == 4:
            self._height = int(value)
        return True

    def get(self, prop):
        return {3: self._width, 4: self._height}.get(prop, 0)

    def read(self):
        if self._good <= 0:
            return False, None
        self._good -= 1
        return True, FRAME.copy()

    def release(self):
        self.released = True


class DeviceSelectionTests(unittest.TestCase):
    def test_default_skips_internal_lenses(self):
        self.assertEqual(default_device(DEVICES)['name'], 'GENERAL WEBCAM')

    def test_internal_names_are_recognised(self):
        self.assertTrue(is_internal({'index': 1, 'name': 'MacBook Pro相机'}))
        self.assertTrue(is_internal({'index': 4, 'name': 'Built-in Camera'}))
        self.assertFalse(is_internal({'index': 0, 'name': 'GENERAL WEBCAM'}))

    def test_default_falls_back_to_first_device(self):
        self.assertEqual(default_device([{'index': 1, 'name': 'MacBook Pro相机'}])['index'], 1)
        self.assertIsNone(default_device([]))

    def test_resolution_refuses_to_guess(self):
        with self.assertRaises(CameraUnavailable) as missing:
            resolve_device('不存在的相机', DEVICES)
        self.assertIn('GENERAL WEBCAM', str(missing.exception))

    def test_resolution_matches_exact_name(self):
        self.assertEqual(resolve_device('GENERAL WEBCAM', DEVICES)['index'], 2)

    def test_screen_capture_is_not_a_camera(self):
        listing = ('AVFoundation video devices:\n'
                   '[0] GENERAL WEBCAM\n[1] Capture screen 0\n')
        self.assertEqual(parse_device_list(listing), [{'index': 0, 'name': 'GENERAL WEBCAM'}])

    def test_avfoundation_listing_keeps_opencv_order(self):
        listing = ('0\tGENERAL WEBCAM\t0x11400001b3f2247\n'
                   '1\tMacBook Pro相机\t6C707041-05AC-0011-0002-000000000001\n'
                   '2\t“yellow submarine”的相机\tBF883E85-5BA5-4957-91E4-DC5C00000001\n')
        self.assertEqual(parse_avfoundation_listing(listing), [
            {'index': 0, 'name': 'GENERAL WEBCAM'},
            {'index': 1, 'name': 'MacBook Pro相机'},
            {'index': 2, 'name': '“yellow submarine”的相机'},
        ])

    def test_avfoundation_listing_ignores_compiler_noise(self):
        listing = ('swift-frontend@1234: warning: deprecated API\n'
                   '0\tGENERAL WEBCAM\t0x114\n'
                   '\n')
        self.assertEqual(parse_avfoundation_listing(listing), [{'index': 0, 'name': 'GENERAL WEBCAM'}])


class ListDevicesTests(unittest.TestCase):
    """ffmpeg lists desk-view lenses OpenCV cannot open, so its table is not OpenCV's."""

    def run_listing(self, platform, swift=None, ffmpeg=None):
        """swift/ffmpeg: CompletedProcess-like return, or an exception to raise."""
        def fake_run(command, **kwargs):
            if command[0] == 'swift':
                if isinstance(swift, Exception):
                    raise swift
                return swift
            if isinstance(ffmpeg, Exception):
                raise ffmpeg
            return ffmpeg
        with mock.patch('eai_robot.perception.capture.devices.sys.platform', platform), \
                 mock.patch('eai_robot.perception.capture.devices.subprocess.run', side_effect=fake_run):
            return list_devices()

    def completed(self, stdout='', returncode=0, stderr=''):
        return mock.Mock(stdout=stdout, stderr=stderr, returncode=returncode)

    def test_macos_prefers_the_opencv_table_over_ffmpeg(self):
        devices = self.run_listing(
            'darwin',
            swift=self.completed('0\tGENERAL WEBCAM\tuid0\n1\tMacBook Pro相机\tuid1\n'),
            ffmpeg=self.completed(stderr='AVFoundation video devices:\n[0] GENERAL WEBCAM\n'
                                         '[1] MacBook Pro相机\n[2] desk view\n'))
        self.assertEqual([d['name'] for d in devices], ['GENERAL WEBCAM', 'MacBook Pro相机'])

    def test_macos_empty_swift_listing_is_final_and_does_not_fall_back(self):
        devices = self.run_listing(
            'darwin', swift=self.completed(''),
            ffmpeg=self.completed(stderr='AVFoundation video devices:\n[0] desk view\n'))
        self.assertEqual(devices, [])

    def test_missing_swift_refuses_ffmpeg_indices_on_macos(self):
        with self.assertRaisesRegex(CameraUnavailable, 'Swift'):
            self.run_listing('darwin', swift=FileNotFoundError('swift'),
                             ffmpeg=AssertionError('ffmpeg indices are not safe'))

    def test_failed_swift_reports_the_error_without_guessing_indices(self):
        with self.assertRaisesRegex(CameraUnavailable, 'no such module'):
            self.run_listing('darwin', swift=self.completed(stderr='error: no such module', returncode=1),
                             ffmpeg=AssertionError('ffmpeg indices are not safe'))

    def test_non_macos_never_calls_swift(self):
        def fake_run(command, **kwargs):
            self.assertEqual(command[0], 'ffmpeg')
            return self.completed(stderr='AVFoundation video devices:\n[0] GENERAL WEBCAM\n')
        with mock.patch('eai_robot.perception.capture.devices.sys.platform', 'linux'), \
             mock.patch('eai_robot.perception.capture.devices.subprocess.run', side_effect=fake_run):
            self.assertEqual(list_devices(), [{'index': 0, 'name': 'GENERAL WEBCAM'}])

    def test_ffmpeg_unavailable_on_non_macos_is_reported(self):
        with self.assertRaisesRegex(CameraUnavailable, '无法列出相机设备'):
            self.run_listing('linux', ffmpeg=FileNotFoundError('ffmpeg'))


class ProbeTests(unittest.TestCase):
    def test_report_counts_frames_and_size(self):
        capture = FakeCapture(good_reads=4)
        report = probe_device(2, frames=4, width=320, height=240,
                              capture_factory=lambda index: capture)
        self.assertTrue(report['opened'])
        self.assertEqual(report['read'], 4)
        self.assertEqual((report['width'], report['height']), (320, 240))
        self.assertIsNone(report['error'])
        self.assertTrue(capture.released)

    def test_unopened_device_reports_without_frames(self):
        report = probe_device(9, capture_factory=lambda index: FakeCapture(opened=False))
        self.assertFalse(report['opened'])
        self.assertEqual(report['read'], 0)
        self.assertIn('无法打开', report['error'])

    def test_opened_but_silent_device_names_the_likely_cause(self):
        report = probe_device(2, capture_factory=lambda index: FakeCapture(good_reads=0))
        self.assertTrue(report['opened'])
        self.assertEqual(report['read'], 0)
        self.assertIn('占用', report['error'])

    def test_grab_frame_keeps_the_last_warmup_frame(self):
        frame, error = grab_frame(2, warmup=3, capture_factory=lambda index: FakeCapture())
        self.assertIsNone(error)
        self.assertEqual(frame.shape, FRAME.shape)

    def test_grab_frame_reports_a_silent_device(self):
        frame, error = grab_frame(2, capture_factory=lambda index: FakeCapture(good_reads=0))
        self.assertIsNone(frame)
        self.assertIn('占用', error)

    def test_permission_warning_is_detected(self):
        self.assertTrue(permission_denied(PERMISSION_LOG))
        self.assertFalse(permission_denied('OpenCV: camera failed to properly initialize!'))

    def test_out_of_range_reports_the_bounds_opencv_saw(self):
        self.assertEqual(out_of_range('OpenCV: out device of bound (0-2): 4'), (2, 4))
        self.assertIsNone(out_of_range(PERMISSION_LOG))
        self.assertIsNone(out_of_range(''))


class DiagnosisTests(unittest.TestCase):
    def failed(self, **overrides):
        report = {'index': 2, 'opened': False, 'read': 0, 'width': 0, 'height': 0,
                  'fps': 0.0, 'error': '无法打开设备'}
        report.update(overrides)
        return report

    def test_working_camera_reports_resolution_and_rate(self):
        result = diagnose({'index': 2, 'opened': True, 'read': 30, 'width': 640,
                           'height': 480, 'fps': 30.0, 'error': None},
                          devices=DEVICES, target='GENERAL WEBCAM')
        self.assertEqual(result['verdict'], 'ok')
        self.assertIn('640×480', result['summary'])
        self.assertEqual(result['actions'], [])

    def test_slow_stream_suggests_a_fix(self):
        result = diagnose({'index': 2, 'opened': True, 'read': 3, 'width': 640,
                           'height': 480, 'fps': 1.5, 'error': None}, devices=DEVICES)
        self.assertEqual(result['verdict'], 'ok')
        self.assertIn('帧率', result['actions'][0])

    def test_permission_denial_outranks_every_other_cause(self):
        result = diagnose(self.failed(), PERMISSION_LOG, DEVICES, 'GENERAL WEBCAM')
        self.assertEqual(result['verdict'], 'permission')
        self.assertIn('宿主进程', result['summary'])
        self.assertIn('隐私与安全性', result['actions'][0])
        self.assertTrue(any('重开' in action for action in result['actions']))

    def test_empty_device_list_is_not_a_permission_problem(self):
        result = diagnose(self.failed(), '', [], 'GENERAL WEBCAM')
        self.assertEqual(result['verdict'], 'empty')
        self.assertIn('不是权限问题', result['summary'])

    def test_opened_without_frames_points_at_occupancy(self):
        result = diagnose(self.failed(opened=True, error='打开成功但读不到帧'),
                          '', DEVICES, 'GENERAL WEBCAM')
        self.assertEqual(result['verdict'], 'no_frames')
        self.assertTrue(any('eai-robot desk' in action for action in result['actions']))

    def test_index_past_opencvs_table_is_a_stale_device_list(self):
        # The ffmpeg listing offered a desk-view lens at 4; OpenCV only has 0-2.
        result = diagnose(self.failed(index=4), 'OpenCV: out device of bound (0-2): 4',
                          DEVICES, 'MacBook Pro桌上视角相机')
        self.assertEqual(result['verdict'], 'out_of_range')
        self.assertIn('序号 4', result['summary'])
        self.assertIn('最大 2', result['summary'])
        self.assertTrue(any('按名字' in action for action in result['actions']))
        self.assertFalse(any('隐私与安全性' in action for action in result['actions']))

    def test_permission_denial_outranks_an_out_of_range_index(self):
        result = diagnose(self.failed(index=4),
                          'OpenCV: out device of bound (0-2): 4\n' + PERMISSION_LOG,
                          DEVICES, 'MacBook Pro相机')
        self.assertEqual(result['verdict'], 'permission')

    def test_unexplained_failure_lists_checks_in_order(self):
        result = diagnose(self.failed(), '', DEVICES, 'GENERAL WEBCAM')
        self.assertEqual(result['verdict'], 'open_failed')
        self.assertIn('--list', result['actions'][0])
        self.assertIn('隐私与安全性', ' '.join(result['actions']))


class ScriptTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.script = load_script()

    def run_main(self, argv, devices=None, probe=None):
        output = io.StringIO()
        patches = [mock.patch.object(self.script, 'list_devices',
                                     return_value=DEVICES if devices is None else devices)]
        if probe is not None:
            patches.append(mock.patch.object(self.script, 'run_probe', return_value=probe))
        with contextlib.ExitStack() as stack:
            for patch in patches:
                stack.enter_context(patch)
            with contextlib.redirect_stdout(output):
                code = self.script.main(argv)
        return code, output.getvalue()

    def test_list_marks_the_default_and_built_in(self):
        code, text = self.run_main(['--list'])
        self.assertEqual(code, 0)
        self.assertIn('GENERAL WEBCAM  [默认]', text)
        self.assertIn('MacBook Pro相机  [内置/虚拟]', text)

    def test_permission_failure_exits_with_its_own_code(self):
        failed = {'index': 2, 'opened': False, 'read': 0, 'width': 0, 'height': 0,
                  'fps': 0.0, 'error': '无法打开设备'}
        code, text = self.run_main([], probe=(failed, PERMISSION_LOG))
        self.assertEqual(code, 2)
        self.assertIn('隐私与安全性', text)

    def test_unknown_device_is_rejected_before_touching_hardware(self):
        code, text = self.run_main(['--device', '腕部相机'])
        self.assertEqual(code, 1)
        self.assertIn('找不到相机', text)

    def test_successful_probe_saves_a_frame_and_a_report(self):
        working = {'index': 2, 'opened': True, 'read': 30, 'width': 640,
                   'height': 480, 'fps': 30.0, 'error': None}
        with tempfile.TemporaryDirectory() as directory:
            with mock.patch.object(self.script, 'grab_frame',
                                   return_value=(FRAME, None)):
                code, text = self.run_main(['--save', '--output-dir', directory],
                                           probe=(working, ''))
            saved = list(Path(directory).rglob('frame.jpg'))
        self.assertEqual(code, 0)
        self.assertEqual(len(saved), 1)
        self.assertIn('已保存', text)

    def test_json_mode_keeps_stdout_parseable(self):
        failed = {'index': 2, 'opened': False, 'read': 0, 'width': 0, 'height': 0,
                  'fps': 0.0, 'error': '无法打开设备'}
        code, text = self.run_main(['--json'], probe=(failed, ''))
        self.assertEqual(code, 1)
        import json
        payload = json.loads(text)
        self.assertEqual(payload['target'], 'GENERAL WEBCAM')
        self.assertEqual(payload['diagnosis']['verdict'], 'open_failed')

    def test_preview_rotation_shortcut_changes_display_and_snapshot(self):
        frame = np.arange(18, dtype=np.uint8).reshape(2, 3, 3)
        capture = mock.Mock()
        capture.read.return_value = (True, frame)
        with tempfile.TemporaryDirectory() as directory, contextlib.redirect_stdout(io.StringIO()), \
             mock.patch.object(self.script, 'open_capture', return_value=capture), \
             mock.patch.object(self.script.cv2, 'imshow') as show, \
             mock.patch.object(self.script.cv2, 'waitKey', side_effect=map(ord, 'rrsq')), \
             mock.patch.object(self.script.cv2, 'imwrite') as save, \
             mock.patch.object(self.script.cv2, 'destroyAllWindows'):
            args = self.script.parse_args(['--preview', '--output-dir', directory])
            self.assertEqual(self.script.preview(1, 'GENERAL WEBCAM', args), 0)
        np.testing.assert_array_equal(show.call_args_list[0].args[1], frame)
        np.testing.assert_array_equal(show.call_args_list[1].args[1], np.rot90(frame, -1))
        np.testing.assert_array_equal(show.call_args_list[2].args[1], np.rot90(frame, 2))
        np.testing.assert_array_equal(save.call_args.args[1], np.rot90(frame, 2))
        capture.release.assert_called_once()


if __name__ == '__main__':
    unittest.main()
