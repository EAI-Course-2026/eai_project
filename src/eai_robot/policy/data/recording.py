"""Append-only local episode journal: request, sent action and encoder feedback differ."""
import json
from pathlib import Path
import numpy as np

from eai_robot.policy.contracts import KEYS, vector
from eai_robot.policy.observations import Observation


class Journal:
    def __init__(self, directory, manifest, *, mode, scene_id=None):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.manifest = manifest
        (self.directory / "manifest.json").write_text(json.dumps(manifest.data, indent=2) + "\n")
        (self.directory / "episode.json").write_text(json.dumps({"schema_version": 1, "mode": mode, "scene_id": scene_id, "manifest_fingerprint": manifest.fingerprint, "action_hz": manifest.data["action_hz"], "complete": False}, indent=2) + "\n")
        self.stream = (self.directory / "frames.jsonl").open("x", encoding="utf-8")
        self.index = 0

    def append(self, observation, *, requested=None, sent=None, feedback=None, feedback_at=None, rejection=None, leader_state=None, leader_at=None, gripper=None, control_slot=None, chunk_index=None, chunk_step=None, inference_s=None, plan_source=None, prediction_offset=None):
        observation.validate(self.manifest)
        requested = None if requested is None else vector(requested, bounded=False).tolist()
        if sent is not None and set(sent) != set(KEYS):
            raise ValueError("Sent action must contain all six canonical joint keys")
        sent = None if sent is None else vector([sent[key] for key in KEYS]).tolist()
        feedback = None if feedback is None else vector(feedback).tolist()
        filename = f"frame-{self.index:06d}.npz"
        # Deflate costs ~30 ms per 1.8 MB frame and runs inside the 15 Hz control tick.
        np.savez(self.directory / filename, state=observation.state, **observation.images)
        row = {"index": self.index, "frame": filename, "task": observation.task, "captured_at": observation.captured_at, "completed_at": observation.completed_at, "camera_times": observation.camera_times, "requested": requested, "sent": sent, "feedback": feedback, "feedback_at": feedback_at, "rejection": rejection}
        if leader_state is not None:
            row["leader_state"] = vector(leader_state).tolist()
            row["leader_at"] = leader_at
        if gripper is not None:
            row["gripper"] = gripper
        if control_slot is not None:
            row["control_slot"] = control_slot
        if chunk_index is not None:
            row.update(chunk_index=chunk_index, chunk_step=chunk_step, inference_s=inference_s,
                       plan_source=plan_source, prediction_offset=prediction_offset)
        self.stream.write(json.dumps(row, allow_nan=False) + "\n")
        self.stream.flush()
        self.index += 1

    def close(self, *, complete=False, outcome="unlabeled", error=None):
        self.stream.close()
        path = self.directory / "episode.json"
        header = json.loads(path.read_text())
        header.update(complete=complete, outcome=outcome, frames=self.index)
        if error is not None:
            header["error"] = error
        path.write_text(json.dumps(header, indent=2) + "\n")


def validate_episode(directory, manifest, *, demonstrations=False, budgets=None, allow_empty=False, require_success=True):
    from eai_robot.policy.execution.safety import Budgets
    budgets = budgets or Budgets()
    directory = Path(directory)
    header = json.loads((directory / "episode.json").read_text())
    if header["manifest_fingerprint"] != manifest.fingerprint or header["action_hz"] != manifest.data["action_hz"]:
        raise ValueError("Episode model/frequency mismatch")
    if demonstrations:
        accepted = not require_success or header["outcome"] == "success"
        if not header["complete"] or header["mode"] != "demonstration" or not accepted:
            raise ValueError("Only complete, explicitly successful demonstrations are trainable")
        max_gap = 2.0 / header["action_hz"]
    rows = [json.loads(line) for line in (directory / "frames.jsonl").read_text().splitlines()]
    if (not rows and not allow_empty) or (header["complete"] and header.get("frames") != len(rows)):
        raise ValueError("Empty or truncated episode")
    previous = None
    previous_slot = None
    for index, row in enumerate(rows):
        if row["index"] != index or row["frame"] != f"frame-{index:06d}.npz":
            raise ValueError("Episode sequence/frame mismatch")
        with np.load(directory / row["frame"], allow_pickle=False) as frame:
            images = {c["source"]: frame[c["source"]] for c in manifest.data["cameras"].values()}
            obs = Observation(frame["state"], images, row["task"], row["captured_at"], row["completed_at"], row["camera_times"])
            obs.validate(manifest, max_skew_s=budgets.max_acquisition_skew_s)
        if previous is not None and (row["captured_at"] < previous or (demonstrations and row["captured_at"] == previous)):
            raise ValueError("Episode timestamps must increase")
        if demonstrations:
            if row["sent"] is None or row["feedback"] is None or row["rejection"] or row["feedback_at"] is None or row["feedback_at"] < row["completed_at"]:
                raise ValueError("Demonstration requires actual sent action and subsequent feedback")
            vector(row["sent"])
            vector(row["feedback"])
            if previous is not None:
                gap = row["captured_at"] - previous
                limit = max_gap
                slot = row.get("control_slot")
                if type(slot) is int and type(previous_slot) is int and slot - previous_slot == 2:
                    # An isolated skipped slot has a two-period gap plus capture jitter.
                    limit = 2.5 / header["action_hz"]
                if gap > limit:
                    raise ValueError(
                        f"Demonstration timing gap exceeds two action periods "
                        f"(frames {index - 1}–{index}: {gap * 1000:.2f} ms > {limit * 1000:.2f} ms)"
                    )
        previous = row["captured_at"]
        previous_slot = row.get("control_slot")
        for field in ("requested", "sent", "feedback"):
            if row.get(field) is not None:
                vector(row[field], bounded=field != "requested")
        if row.get("feedback_at") is not None:
            stamp = row["feedback_at"]
            if isinstance(stamp, bool) or not isinstance(stamp, (int, float)) or not np.isfinite(stamp) or stamp < row["completed_at"]:
                raise ValueError("Invalid subsequent feedback time")
    return {"frames": len(rows), "header": header, "rows": rows}
