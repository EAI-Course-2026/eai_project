"""Read a local LeRobot dataset and check the contract needed for ACT training.

Usage: python scripts/inspect_dataset.py <dataset_root> [image_size]

Runs in environments/training. Prints the framework identity, features, fps, per-episode
action/state/image statistics and the number of non-zero action frames. Exit status is 1
when a frame is missing a six-joint state/action, an RGB image, finite values, or when no
frame carries a non-zero action. Read-only; opens no device.
"""

import importlib.metadata
import json
from pathlib import Path
import sys

import numpy as np

root = Path(sys.argv[1]).resolve()
size = int(sys.argv[2]) if len(sys.argv) > 2 else 48

dist = importlib.metadata.distribution("lerobot")
source_text = dist.read_text("direct_url.json")
source = json.loads(source_text) if source_text else {}
print("framework:", dist.version, source.get("url", "package index"), source.get("vcs_info", {}).get("commit_id"))

from lerobot.datasets.lerobot_dataset import LeRobotDataset, LeRobotDatasetMetadata  # noqa: E402

info = json.loads((root / "meta/info.json").read_text())
meta = LeRobotDatasetMetadata(repo_id=info.get("repo_id", "local/dataset"), root=root)
print("codebase_version:", info.get("codebase_version"), "fps:", meta.fps)
print("episodes:", meta.total_episodes, "frames:", meta.total_frames, "robot_type:", info.get("robot_type"))
for key, feat in meta.features.items():
    print(f"feature {key}: {feat}")

images = [key for key, feat in meta.features.items() if feat["dtype"] == "image"]
ok = len(images) == 1
nonzero_total = 0
for episode in range(meta.total_episodes):
    dataset = LeRobotDataset(repo_id=info.get("repo_id", "local/dataset"), root=root, episodes=[episode])
    actions, states, frames = [], [], []
    for index in range(len(dataset)):
        frame = dataset[index]
        actions.append(np.asarray(frame["action"]))
        states.append(np.asarray(frame["observation.state"]))
        frames.append(np.asarray(frame[images[0]]))
    action, state, image = map(np.asarray, (actions, states, frames))
    nonzero = int((np.abs(action).sum(1) > 0).sum())
    nonzero_total += nonzero
    count = len(dataset)
    print(f"episode {episode}: frames={count} action={action.shape} state={state.shape} image={image.shape} {image.dtype}")
    print(f"   action min={np.round(action.min(0), 1)} max={np.round(action.max(0), 1)} first={np.round(action[0], 2)}")
    # The frame getter returns float32 CHW images in [0, 1].
    ok = ok and action.shape == (count, 6) and state.shape == (count, 6) and image.shape == (count, 3, size, size)
    ok = ok and bool(np.isfinite(action).all() and np.isfinite(state).all() and np.isfinite(image).all())
    ok = ok and image.min() >= 0.0 and image.max() <= 1.0 and len(np.unique(image)) > 2
ok = ok and nonzero_total > 0
print("non-zero action frames:", nonzero_total)
print("RESULT:", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
