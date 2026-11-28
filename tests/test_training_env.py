"""The acceptance gate must distinguish software installation from GPU execution."""
import contextlib
import importlib.util
import io
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

spec = importlib.util.spec_from_file_location(
    "training_check", Path(__file__).resolve().parents[1] / "scripts/check_training_env.py"
)
checker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(checker)


class TrainingEnvironmentTests(unittest.TestCase):
    def run_check(self, *, require_cuda=False, available=False, version="2.11.0+cu128",
                  runtime="12.8", lerobot_version=checker.LEROBOT_VERSION, source=None,
                  installed=(), kernel_error=None):
        cuda = SimpleNamespace(
            is_available=lambda: available,
            get_device_name=lambda _: "Fake GPU",
            get_device_capability=lambda _: (8, 6),
            get_arch_list=lambda: ["sm_86"],
            synchronize=Mock(),
        )
        ones = Mock(side_effect=kernel_error) if kernel_error else Mock(return_value=np.ones((32, 32)))
        torch = SimpleNamespace(__version__=version, version=SimpleNamespace(cuda=runtime),
                                cuda=cuda, ones=ones, all=np.all)
        dist = SimpleNamespace(version=lerobot_version, read_text=lambda _: source)

        def distribution(name):
            if name == "lerobot":
                return dist
            if name.replace("-", "_") in installed:
                return SimpleNamespace(version="0.1.0", read_text=lambda _: None)
            raise checker.importlib.metadata.PackageNotFoundError(name)

        out, err = io.StringIO(), io.StringIO()
        with patch.object(checker.platform, "system", return_value="Linux"), \
             patch.object(checker.sys, "version_info", (3, 12, 13)), \
             patch.object(checker.importlib.metadata, "distribution", side_effect=distribution), \
             patch.object(checker.importlib.metadata, "packages_distributions",
                          return_value={"eai_robot": ["eai-robot-lab"]} if "eai_robot" in installed else {}), \
             patch.dict("sys.modules", {"torch": torch}), \
             contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = checker.check(require_cuda=require_cuda)
        return code, out.getvalue() + err.getvalue(), ones, cuda

    def test_no_gpu_can_pass_software_installation_without_claiming_gpu_acceptance(self):
        code, text, ones, _ = self.run_check()
        self.assertEqual(code, 0)
        self.assertIn("GPU execution and training are NOT verified", text)
        ones.assert_not_called()

    def test_required_gpu_unavailable_fails_instead_of_falling_back_to_cpu(self):
        code, text, ones, _ = self.run_check(require_cuda=True)
        self.assertEqual(code, 1)
        self.assertIn("CUDA is unavailable", text)
        ones.assert_not_called()

    def test_cpu_control_wheel_is_rejected_in_cuda_training_environment(self):
        code, text, _, _ = self.run_check(version="2.11.0+cpu", runtime=None)
        self.assertEqual(code, 1)
        self.assertIn("Expected the locked PyTorch", text)

    def test_other_framework_version_is_rejected(self):
        code, text, _, _ = self.run_check(lerobot_version="0.6.2")
        self.assertEqual(code, 1)
        self.assertIn("official LeRobot release", text)

    def test_git_installation_of_the_same_version_is_rejected(self):
        code, text, _, _ = self.run_check(source=json.dumps({
            "url": "https://github.com/huggingface/lerobot.git",
            "vcs_info": {"vcs": "git", "commit_id": "410c095eacc0011d998a73383eb94abed2715af0"},
        }))
        self.assertEqual(code, 1)
        self.assertIn("not a Git checkout", text)

    def test_hardware_plugin_in_training_environment_is_rejected(self):
        for name in ("lerobot_robot_scs215", "feetech_servo_sdk"):
            code, text, _, _ = self.run_check(installed=(name,))
            self.assertEqual(code, 1, name)
            self.assertIn(f"must not install the hardware package {name}", text)

    def test_control_application_in_training_environment_is_rejected(self):
        code, text, _, _ = self.run_check(installed=("eai_robot",))
        self.assertEqual(code, 1)
        self.assertIn("must not install the control application", text)

    def test_available_gpu_with_kernel_failure_is_not_accepted(self):
        code, text, _, _ = self.run_check(require_cuda=True, available=True,
                                         kernel_error=RuntimeError("unsupported architecture"))
        self.assertEqual(code, 1)
        self.assertIn("unsupported architecture", text)

    def test_gpu_acceptance_requires_compute_and_synchronization(self):
        code, text, ones, cuda = self.run_check(require_cuda=True, available=True)
        self.assertEqual(code, 0)
        ones.assert_called_once_with((32, 32), device="cuda:0")
        cuda.synchronize.assert_called_once()
        self.assertIn("CUDA matrix multiplication: OK", text)


if __name__ == "__main__":
    unittest.main()
