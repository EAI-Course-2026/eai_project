"""Regression checks for module ownership, compact hierarchy and calibration isolation."""
import ast
import importlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from eai_robot.calibration.servo.results import JOINTS, load
from eai_robot.calibration.servo.workflow import save_manual_candidate

ROOT = Path(__file__).resolve().parents[1]


class SourceArchitectureTests(unittest.TestCase):
    def test_ownership(self):
        root = ROOT / 'src/eai_robot'
        packages = {p.name for p in root.iterdir() if (p / '__init__.py').is_file()}
        self.assertEqual(packages, {
            'applications', 'policy', 'vision',  # import compatibility only
            'hardware', 'calibration', 'geometry', 'perception', 'control', 'core',
            'runtime', 'skills', 'policies', 'data', 'harness', 'interfaces'})

    def test_legacy_modules_are_only_redirects(self):
        root = ROOT / 'src/eai_robot'
        destinations = set()
        for package in ('applications', 'policy', 'vision', 'control/execution', 'control/kinematics'):
            for path in (root / package).rglob('*.py'):
                tree = ast.parse(path.read_text())
                if path.name == '__init__.py':
                    self.assertFalse(any(isinstance(n, (ast.ClassDef, ast.FunctionDef)) for n in tree.body))
                    continue
                with self.subTest(path=path):
                    _, helper, redirect = tree.body
                    self.assertEqual(helper.module, 'eai_robot._compat')
                    self.assertEqual(redirect.value.func.id, 'redirect')
                    target = redirect.value.args[1].value
                    self.assertTrue((ROOT / 'src' / (target.replace('.', '/') + '.py')).is_file())
                    self.assertNotIn(target, destinations)
                    destinations.add(target)

    def test_shared_module_identity(self):
        for old, new in [('control.kinematics.position_ik', 'geometry.position_ik'),
                         ('applications.arm_broker', 'runtime.arm_broker'),
                         ('applications.camera_broker', 'runtime.camera_broker'),
                         ('policy.execution.pair_ready', 'skills.ready.pair_ready'),
                         ('vision.perception.registry', 'perception.perception.registry')]:
            self.assertIs(importlib.import_module('eai_robot.' + old),
                          importlib.import_module('eai_robot.' + new))

    def test_camera_contract_is_shared(self):
        from eai_robot.core.snapshot import Snapshot
        from eai_robot.harness.robot.episode import Snapshot as EpisodeSnapshot
        self.assertIs(Snapshot, EpisodeSnapshot)

    def test_entrypoints_and_package_data(self):
        from importlib.resources import files
        from eai_robot.cli import COMMANDS
        for target in COMMANDS.values():
            self.assertTrue(callable(importlib.import_module('eai_robot.' + target).main))
        for file in ('geometry/so101_new_calib.urdf', 'control/planning/poses.reference.json',
                     'harness/prompts/system.txt', 'harness/robot/provider_presets.json',
                     'interfaces/desktop/assets/index.html', 'interfaces/desktop/assets/app.js',
                     'interfaces/desktop/assets/camera.js', 'perception/targets/black_ball.html'):
            self.assertTrue(files('eai_robot').joinpath(file).read_bytes())

    def test_command_names_are_preserved(self):
        from eai_robot.cli import COMMANDS
        self.assertEqual(set(COMMANDS), {'reset', 'desk', 'arm-serial', 'arm-lerobot', 'mapping', 'fk', 'plan', 'keyboard', 'vision', 'aruco-experiment',
                         'aruco-preview', 'visual-servo', 'voice', 'agent', 'agent-config', 'speech', 'poses', 'record-pose', 'reindex'})

    def test_runtime_results_and_pure_motion_do_not_load_workflows_or_devices(self):
        code = '''
import sys
from eai_robot.calibration.servo.results import load
from eai_robot.geometry import SO101_URDF
from eai_robot.control.planning.poses import POSES_PATH, load_poses
from eai_robot.control.planning.demo import build_plan
from eai_robot.control.planning.cartesian import DeskCartesian
from eai_robot.control.visual_servo.aruco_ibvs import corner_error_px
from eai_robot.control.visual_servo.empirical import choose_step
for name in sys.modules:
    assert not name.startswith(('cv2', 'lerobot', 'serial', 'pynput',
        'eai_robot.interfaces', 'eai_robot.calibration.servo.workflow')), name
assert POSES_PATH.is_file() and SO101_URDF.is_file()
'''
        result = subprocess.run([sys.executable, '-c', code], cwd=ROOT,
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_plugin_calibration_has_no_application_dependency(self):
        code = '''
import sys
import lerobot_robot_scs215.calibration
assert not any(n == 'eai_robot' or n.startswith('eai_robot.') for n in sys.modules)
'''
        result = subprocess.run([sys.executable, '-c', code], cwd=ROOT,
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_capability_modules_do_not_import_application_or_legacy_packages(self):
        for folder in ('calibration', 'control', 'hardware', 'perception', 'geometry', 'core', 'data', 'runtime', 'skills', 'policies', 'harness', 'interfaces'):
            for file in (ROOT / 'src/eai_robot' / folder).rglob('*.py'):
                tree = ast.parse(file.read_text())
                for node in ast.walk(tree):
                    names = ([node.module or ''] if isinstance(node, ast.ImportFrom)
                             else [item.name for item in node.names] if isinstance(node, ast.Import) else [])
                    for name in names:
                        if folder not in ('harness', 'interfaces'):
                            self.assertFalse(name.startswith('eai_robot.harness'), file)
                        if folder != 'interfaces':
                            self.assertFalse(name.startswith('eai_robot.interfaces'), file)
                        self.assertFalse(name.startswith(('eai_robot.applications', 'eai_robot.policy',
                                                          'eai_robot.vision', 'eai_robot.control.execution',
                                                          'eai_robot.control.kinematics', 'eai_robot.arm', 'eai_robot.poses')),
                                         f'{file.relative_to(ROOT)} imports {name}')

    def test_gui_candidate_is_local_and_preserves_shared_result(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            shared = root / 'calibration/scs215_so101.json'
            shared.parent.mkdir()
            shared.write_text('reviewed result must remain unchanged\n')
            captures = {name: (600, 200) for name in JOINTS}
            path = save_manual_candidate(captures, dict.fromkeys(range(1, 7), (100, 800)), root)
            self.assertTrue(path.is_relative_to(root / 'local_artifacts/experiments'))
            result = load(path)
            self.assertTrue(all(c.drive_mode == 1 and c.range_min == 200 and c.range_max == 600
                                for c in result.values()))
            self.assertEqual(shared.read_text(), 'reviewed result must remain unchanged\n')
            self.assertEqual(json.loads(path.with_suffix('.meta.json').read_text())['method'],
                             'manual_endpoints_gui')

    def test_invalid_gui_samples_create_no_candidate(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for pair in ((None, 500), (300, 310), (50, 500)):
                with self.subTest(pair=pair):
                    with self.assertRaises(ValueError):
                        save_manual_candidate(dict.fromkeys(JOINTS, pair),
                                              dict.fromkeys(range(1, 7), (100, 800)), root)
                    self.assertEqual(list(root.iterdir()), [])
