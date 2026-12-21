"""Reload a trained policy checkpoint and check one offline inference per selected frame.

Usage: python scripts/evaluation/verify_checkpoint.py <checkpoint_dir> <dataset_root> <device> <episode_index>

Runs in environments/training. Checks that the saved weights are the ones the reloaded policy
holds, that loader -> preprocessor -> forward -> postprocessor returns a finite
[1, n_action_steps, 6] action chunk for a held-out episode, and that the postprocessor equals
the checkpoint normalisation (mean/std) applied to the raw policy output. Exit status is 1
on any failed check. Read-only; opens no device.
"""

import importlib.metadata
import json
from pathlib import Path
import sys
import time

import numpy as np
import torch
from safetensors.torch import load_file

checkpoint, root = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
device, episode = sys.argv[3], int(sys.argv[4])
print("framework:", importlib.metadata.version("lerobot"), "torch:", torch.__version__, "device:", device)

from lerobot.configs import PreTrainedConfig  # noqa: E402
from lerobot.datasets.lerobot_dataset import LeRobotDataset  # noqa: E402
from lerobot.policies.factory import get_policy_class, make_pre_post_processors  # noqa: E402
from lerobot.processor import bind_relative_anchor  # noqa: E402

print("checkpoint files:", sorted(p.name for p in checkpoint.iterdir() if p.is_file()))
config = PreTrainedConfig.from_pretrained(checkpoint, local_files_only=True)
config.device = device
if hasattr(config, "compile_model"):
    config.compile_model = False
print("type:", config.type, "chunk_size:", config.chunk_size, "n_action_steps:", config.n_action_steps)
print("input_features:", {key: tuple(value.shape) for key, value in config.input_features.items()})
print("output_features:", {key: tuple(value.shape) for key, value in config.output_features.items()})

pre, post = make_pre_post_processors(
    config, pretrained_path=checkpoint, preprocessor_overrides={"device_processor": {"device": device}}
)
policy = get_policy_class(config.type).from_pretrained(checkpoint, config=config, local_files_only=True, strict=True)
bind_relative_anchor(policy, pre)
policy.eval()

saved = load_file(str(checkpoint / "model.safetensors"))
live = policy.state_dict()
compared = sum(1 for key, value in saved.items() if key in live and live[key].shape == value.shape)
mismatched = sum(
    1 for key, value in saved.items() if key in live and not torch.equal(live[key].detach().cpu(), value)
)
print(f"state dict: saved={len(saved)} compared={compared} mismatched={mismatched}")

info = json.loads((root / "meta/info.json").read_text())
names = list(info["features"]["action"]["names"])
print("dataset action names:", names)
stats = json.loads((root / "meta/stats.json").read_text())["action"]
mean, std = np.asarray(stats["mean"], dtype=np.float32), np.asarray(stats["std"], dtype=np.float32)
print("dataset action mean:", np.round(mean, 2), "std:", np.round(std, 2))

dataset = LeRobotDataset(repo_id=info.get("repo_id", "local/dataset"), root=root, episodes=[episode])
ok = compared == len(saved) and mismatched == 0 and tuple(config.output_features["action"].shape) == (6,)
ok = ok and tuple(config.input_features["observation.state"].shape) == (6,) and len(names) == 6
outputs = []
for index in (0, len(dataset) // 2, len(dataset) - 1):
    frame = dataset[index]
    batch = {
        "observation.state": torch.as_tensor(np.asarray(frame["observation.state"])).unsqueeze(0),
        "observation.images.front": torch.as_tensor(np.asarray(frame["observation.images.front"])).float().unsqueeze(0),
        "task": ["simulated scs215 joint tracking"],
    }
    policy.reset()
    pre.reset()
    post.reset()
    started = time.perf_counter()
    with torch.inference_mode():
        raw = policy.predict_action_chunk(pre(batch))
        action = post(raw)
    elapsed = time.perf_counter() - started
    raw_array = (raw["action"] if isinstance(raw, dict) else raw).detach().float().cpu().numpy()
    array = action.detach().float().cpu().numpy()
    outputs.append(array[0, 0])
    # Postprocessor semantics: unnormalised == normalised * std + mean.
    residual = float(np.abs(raw_array[0, 0] * std[:6] + mean[:6] - array[0, 0]).max())
    print(f"frame {index}: raw={raw_array.shape} -> chunk={array.shape} finite={bool(np.isfinite(array).all())} infer_s={elapsed:.3f}")
    print(f"   predicted action = {np.round(array[0, 0], 2)}")
    print(f"   state            = {np.round(np.asarray(frame['observation.state']), 2)}")
    print(f"   recorded action  = {np.round(np.asarray(frame['action']), 2)}")
    print(f"   |post - (raw*std+mean)| max = {residual:.4f}")
    ok = ok and array.shape == (1, config.n_action_steps, 6) and bool(np.isfinite(array).all())
    ok = ok and residual < 1e-2
outputs = np.asarray(outputs)
varies = bool(max(np.abs(outputs[0] - outputs[1]).max(), np.abs(outputs[0] - outputs[2]).max()) > 1e-4)
print("first step varies across three inputs:", varies)
print("RESULT:", "PASS" if ok and varies else "FAIL")
sys.exit(0 if ok and varies else 1)
