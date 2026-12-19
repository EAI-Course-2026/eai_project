"""Exercise the shared Git boundary for generated outputs."""

from pathlib import Path
import runpy
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(shutil.which("git"), "Git is required for repository boundary checks")
class ArtifactBoundaryTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.git("init", "--quiet")
        for name in ("README.md", "CONTRIBUTING.md", "AGENTS.md", "outputs/README.md",
                     "environments/training/README.md"):
            self.put(name, "# Synthetic guide\n")
        for name in (".github/repository-policy.json", ".github/CODEOWNERS", ".gitignore"):
            self.put(name, (ROOT / name).read_text(encoding="utf-8"))
        namespace = runpy.run_path(str(ROOT / "scripts/check_repository.py"))
        self.check = namespace["check"]
        self.check.__globals__["ROOT"] = self.root

    def git(self, *args, check=True):
        return subprocess.run(
            ["git", *args], cwd=self.root, check=check,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        )

    def put(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")

    def test_outputs_guide_is_trackable(self):
        self.git("add", "--", "outputs/README.md")
        self.assertEqual(self.check(), [])

    def test_generated_outputs_are_rejected_when_tracked(self):
        self.put("outputs/policy/run.json", "synthetic local payload\n")
        self.git("add", "--force", "--", "outputs/policy/run.json")
        failures = self.check()
        self.assertTrue(any("outputs/policy/run.json" in failure for failure in failures))
        self.assertEqual(len(failures), 1)
