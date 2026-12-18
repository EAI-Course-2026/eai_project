"""Summarize training starts without connecting hardware or generating motion targets."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from eai_robot.policy.contracts import JOINTS, Manifest, UNITS, vector
from eai_robot.policy.execution.ready import settled_at


def summarize(session, export, group):
    meta = session / export / "meta"
    m = Manifest.load(session / "manifest.json")
    prov = json.loads((meta / "eai_provenance.json").read_text())
    if prov["manifest_fingerprint"] != m.fingerprint or prov["state_units"] != UNITS:
        raise ValueError("Dataset and capture manifest differ")
    starts = []
    stable = 0
    for line in (meta / "eai_episodes.jsonl").read_text().splitlines():
        row = json.loads(line)
        if row["collection_group"] != group or row["episode_index"] not in prov["split"]["train"]:
            continue
        if row["split"] != "train":
            raise ValueError("Conflicting split")
        path = session / "episodes/train" / Path(row["source_episode_id"]).name
        samples = []
        for i in range(5):
            with np.load(path / f"frame-{i:06d}.npz", allow_pickle=False) as frame:
                samples.append(vector(frame["state"]))
        starts.append(samples[0])
        stable += int(settled_at(samples, samples[0]))
    if not starts:
        raise ValueError("No matching training episodes")
    lo, mid, hi = np.percentile(starts, [10, 50, 90], axis=0)
    return dict(group=group, units=UNITS, joints=list(JOINTS), training_episodes=len(starts),
                stable_first_five=stable, p10=lo.tolist(), median=mid.tolist(), p90=hi.tolist(),
                within_one_of_median=int(np.sum(np.max(abs(np.asarray(starts)-mid),axis=1)<=1)),
                status="descriptive_only")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("session", type=Path)
    p.add_argument("export")
    p.add_argument("--group", default="A")
    args = p.parse_args()
    print(json.dumps(summarize(args.session, args.export, args.group), indent=2))
