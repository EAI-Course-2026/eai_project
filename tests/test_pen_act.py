"""Offline tests for D-box pen ACT dataset preparation helpers."""
from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from eai_robot.core.contracts import JOINTS, UNITS

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("pen_act", ROOT / "scripts/deployment/pen_act.py")
pen_act = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pen_act)


def _build_dataset(root: Path) -> Path:
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    features = {
        "observation.state": {"dtype": "float32", "shape": (6,), "names": [f"{name}.pos" for name in JOINTS]},
        "action": {"dtype": "float32", "shape": (6,), "names": [f"{name}.pos" for name in JOINTS]},
        "observation.images.top": {"dtype": "image", "shape": (480, 640, 3), "names": ["height", "width", "channels"]},
        "observation.images.wrist": {"dtype": "image", "shape": (480, 640, 3), "names": ["height", "width", "channels"]},
    }
    dataset = LeRobotDataset.create(
        repo_id="local/pen_act_test", root=root, fps=15, features=features,
        robot_type="scs215_so101_follower", use_videos=False, image_writer_threads=0,
    )
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    actions = {0: np.array([1, 2, 3, 4, 5, 6], dtype=np.float32),
               1: np.array([100, 100, 100, 100, 100, 100], dtype=np.float32)}
    try:
        for episode in range(2):
            for frame in range(2):
                dataset.add_frame({
                    "observation.state": np.zeros(6, dtype=np.float32),
                    "action": actions[episode] + frame,
                    "task": pen_act.TASK,
                    "observation.images.top": image,
                    "observation.images.wrist": image,
                })
            dataset.save_episode()
    finally:
        dataset.finalize()
    plan = json.loads((root / "meta/info.json").read_text())
    rows = []
    for index, split in enumerate(("train", "evaluation")):
        rows.append({
            "schema_version": 1, "plan_id": "so101-pnp-v1", "slot": f"D-box-{index + 1:02d}",
            "collection_group": "D-box", "task_family": "pen_to_box", "scene_id": f"scene-{index}",
            "scene": {"pen_id": "pen-01", "container_id": "rectangular_box", "target_zone": "中间",
                      "pen_angle_band": "easy", "container_pose_id": "primary"},
            "source_episode_id": f"session/episode-{index}", "episode_index": index, "split": split,
            "task": pen_act.TASK, "segments": [{"frames": [0, 2], "kind": "manipulation", "instruction": pen_act.TASK}],
            "recorded_frames": 2, "outcome": {"success": True, "task_end_frame_exclusive": 2, "targets_placed": 1},
            "recoveries": [], "exported_frames": 2,
        })
    (root / "meta/eai_episodes.jsonl").write_text("\n".join(json.dumps(row, ensure_ascii=False) for row in rows) + "\n")
    (root / "meta/eai_provenance.json").write_text(json.dumps({
        "schema_version": 1, "manifest_fingerprint": "a" * 64, "state_units": UNITS, "action_units": UNITS,
        "calibration_sha256": "b" * 64, "split": {"train": [0], "evaluation": [1]},
        "episodes": [{"index": 0, "journal_sha256": "c" * 64, "frames": 2},
                     {"index": 1, "journal_sha256": "d" * 64, "frames": 2}],
        "export_profile": "task",
    }, indent=2))
    assert plan["total_episodes"] == 2
    return root


def _checkpoint(root: Path) -> Path:
    root.mkdir()
    (root / "config.json").write_text(json.dumps({
        "type": "act", "n_obs_steps": 1, "chunk_size": 50, "n_action_steps": 6,
        "input_features": {
            "observation.state": {"type": "STATE", "shape": [6]},
            "observation.images.top": {"type": "VISUAL", "shape": [3, 480, 640]},
            "observation.images.wrist": {"type": "VISUAL", "shape": [3, 480, 640]},
        },
        "output_features": {"action": {"type": "ACTION", "shape": [6]}},
    }))
    (root / "model.safetensors").write_bytes(b"fixture weights")
    (root / "policy_preprocessor.json").write_text("{}")
    (root / "policy_postprocessor.json").write_text("{}")
    return root


class PenActTests(unittest.TestCase):
    def test_dataset_contract_train_only_stats_limits_sample_and_manifest(self):
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            dataset = _build_dataset(directory / "dataset")
            info, provenance, rows = pen_act.dataset_contract(dataset)
            self.assertEqual(info["total_episodes"], 2)
            self.assertEqual(provenance["split"], {"train": [0], "evaluation": [1]})

            class Args:
                pass

            prepare = Args()
            prepare.dataset = dataset
            pen_act.prepare_dataset(prepare)
            stats = json.loads((dataset / "meta/stats.json").read_text())
            self.assertEqual(stats["action"]["count"], [2])

            args = Args()
            args.dataset, args.output, args.force = dataset, directory / "limits.json", False
            pen_act.pilot_limits(args)
            limits = json.loads((directory / "limits.json").read_text())
            np.testing.assert_allclose(limits["max_step_per_joint"], [2, 3, 4, 5, 6, 7])
            self.assertEqual(limits["training_frames"], 2)
            self.assertEqual(limits["train_episodes"], 1)
            self.assertEqual(limits["calibration_sha256"], "b" * 64)
            self.assertEqual(limits["action_order"], list(JOINTS))
            with self.assertRaises(FileExistsError):
                pen_act.pilot_limits(args)

            args.output = directory / "sample.npz"
            args.episode = None
            pen_act.sample(args)
            with np.load(args.output, allow_pickle=False) as sample:
                self.assertEqual(sample["state"].shape, (6,))
                self.assertEqual(sample["top"].shape, (480, 640, 3))
                self.assertEqual(sample["wrist"].shape, (480, 640, 3))

            manifest_args = Args()
            manifest_args.dataset = dataset
            manifest_args.checkpoint = _checkpoint(directory / "checkpoint")
            manifest_args.output = directory / "manifest.json"
            manifest_args.force = False
            manifest_args.evidence = None
            pen_act.deployment_manifest(manifest_args)
            manifest = json.loads(manifest_args.output.read_text())
            self.assertEqual(manifest["policy_type"], "act")
            self.assertEqual(manifest["state_units"], UNITS)
            self.assertEqual(manifest["action_mode"], "absolute")
            self.assertEqual(manifest["calibration_sha256"], "b" * 64)
            self.assertEqual(manifest["max_chunk_steps"], 50)
            self.assertFalse(manifest["motion_verified"])

            rows[0]["collection_group"] = "A"
            (dataset / "meta/eai_episodes.jsonl").write_text("\n".join(json.dumps(row, ensure_ascii=False) for row in rows) + "\n")
            with self.assertRaisesRegex(ValueError, "D-box"):
                pen_act.dataset_contract(dataset)


if __name__ == "__main__":
    unittest.main()
