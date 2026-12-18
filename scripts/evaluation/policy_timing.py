"""Compare block timing and action discontinuities in saved rollout logs."""

import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np


def percentiles(values):
    if len(values) == 0:
        return None
    return dict(zip(("p50", "p95", "max"), np.round(np.percentile(values, [50, 95, 100]), 2).tolist()))


def analyze(directory, leads):
    episode = json.loads((directory / "episode.json").read_text())
    rows = [json.loads(line) for line in (directory / "frames.jsonl").read_text().splitlines()]
    sent = [row for row in rows if row.get("sent") is not None]
    if not sent or any("chunk_index" not in row for row in sent):
        raise ValueError(f"{directory}: expected a rollout with chunk timing")
    starts = np.r_[True, np.diff([row["chunk_index"] for row in sent]) != 0]
    then = np.diff([row["feedback_at"] for row in sent])
    jumps = np.abs(np.diff([row["sent"] for row in sent], axis=0)).max(axis=1)
    warm = [row for row, start in zip(sent, starts) if start][1:]
    inference = [row["inference_s"] for row in warm if row.get("inference_s") is not None]
    # The recorded prefetch observations precede several already-queued commands.
    # Use only synchronous chunks to estimate request-to-first-feedback coverage.
    synchronous = [row for row in warm if row.get("plan_source") != "prefetch"]
    turnaround = np.array([row["feedback_at"] - row["captured_at"] for row in synchronous])
    hz = episode["action_hz"]
    return {
        "run": str(directory),
        "complete": episode.get("complete"),
        "error": episode.get("error"),
        "confirmed_actions": len(sent),
        "plan_sources": dict(Counter(row.get("plan_source") or "sync" for row in warm)),
        "within_chunk_ms": percentiles(then[~starts[1:]] * 1000),
        "between_chunks_ms": percentiles(then[starts[1:]] * 1000),
        "inference_ms": percentiles(np.asarray(inference) * 1000),
        "same_chunk_joint_jump_pct": percentiles(jumps[~starts[1:]]),
        "boundary_joint_jump_pct": percentiles(jumps[starts[1:]]),
        "sync_capture_to_first_feedback_ms": percentiles(turnaround * 1000),
        "offline_playback_cover": [
            {"lead_steps": lead, "cover_ms": round(1000 * lead / hz, 2),
             "exceeds_cover": int((turnaround > lead / hz).sum()), "warm_sync_chunks": len(turnaround)}
            for lead in leads
        ],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", type=Path, nargs="+")
    parser.add_argument("--leads", type=int, nargs="+", default=[2, 4, 6, 8])
    args = parser.parse_args()
    if min(args.leads) <= 0:
        parser.error("--leads must be positive")
    print(json.dumps([analyze(path, args.leads) for path in args.directories], indent=2))


if __name__ == "__main__":
    main()
