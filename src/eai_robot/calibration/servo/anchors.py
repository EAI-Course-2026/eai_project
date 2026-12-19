"""Paired SCS215 anchors. Never treat clipped feedback as a valid reset target."""
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path
import json
import time

import numpy as np

from eai_robot.calibration.servo.results import load
from eai_robot.core.contracts import JOINTS, sha256
from eai_robot.control.teleoperation.leader_follower import Alignment
from eai_robot.runtime.execution.feedback import read_raw

MARGIN = 20
N = 24


def identity(settings, arms):
    return dict(roles=[settings.get("leader", "arm_01"), settings.get("follower", "arm_02")],
                calibration=[sha256(Path(c["calibration"])) for c in arms],
                joints=list(JOINTS), invert=list(dict.fromkeys(settings.get("invert_joints", []))))


def capture(settings, arms, root, *, owner_factory):
    data = identity(settings, arms)
    data["samples"] = []
    with ExitStack() as stack:
        pair = []
        for arm in arms:
            owner = owner_factory(None, arm)
            stack.callback(owner.close)
            owner.connect()
            pair.append(owner)
        for _ in range(N):
            row = []
            for owner in pair:
                stamp = time.perf_counter()
                row.append(dict(t=stamp, raw=read_raw(owner), end=time.perf_counter()))
            data["samples"].append(row)
            time.sleep(.06)
    root.mkdir(parents=True, exist_ok=True)
    path = root / datetime.now().strftime("%Y%m%d-%H%M%S-%f.json")
    with path.open("x") as out:
        json.dump(data, out, indent=2)
    print(path)
    return path


def inspect(path, settings, arms):
    data = json.loads(Path(path).read_text())
    if any(data.get(k) != v for k, v in identity(settings, arms).items()):
        raise ValueError("角色、标定或方向设置已变化，请重新采样")
    raw = np.asarray([[d["raw"] for d in row] for row in data["samples"]])
    if raw.shape != (N, 2, 6) or raw.dtype.kind not in "iu" or raw.min() < 0 or raw.max() > 1023:
        raise ValueError("双臂采样不完整或读数无效")
    cal = [load(Path(c["calibration"])) for c in arms]
    lo, hi, drive = [np.array([[getattr(c[j], key) for j in JOINTS] for c in cal])
                     for key in ("range_min", "range_max", "drive_mode")]
    step = np.array([200.]*5 + [100.]) / (hi-lo)
    q = (raw-lo)*step - np.array([100.]*5+[0.])
    q = np.where(drive, np.array([0.]*5+[100.])-q, q)
    scale = step[1]/step[0]
    scale[-1] = 1
    for name in data["invert"]:
        scale[JOINTS.index(name)] *= -1
    centers = np.median(q,axis=0)
    residual = q[:,1] - centers[1] - scale*(q[:,0] - centers[0])
    margin = np.minimum(raw-lo,hi-raw).min(axis=0)
    span = np.ptp(q,axis=0)
    peak = np.max(abs(residual),axis=0)
    for i, j in zip(*np.where(margin < MARGIN)):
        print(f"{'AB'[i]} {JOINTS[j]} 参考位要求 {lo[i,j]+MARGIN}–{hi[i,j]-MARGIN}，"
              f"实测 {raw[:,i,j].min()}–{raw[:,i,j].max()}")
    return dict(raw=np.median(raw,axis=0), margin=margin, span=span, peak=peak,
                centers=centers, scale=scale, tolerance_counts=np.floor(1/step).astype(int),
                eligible=bool(np.all(margin>=MARGIN) and span.max()<=.5 and peak.max()<=1))


def reference(report):
    if not report["eligible"]:
        raise ValueError("参考位不符合端点余量或稳定性要求，禁止作为回位目标")
    a,b = report["centers"]
    return Alignment(b.copy(), a.copy(), report["scale"].copy())


def offset(ref, leader, follower):
    return np.stack([leader-ref.leader, follower-ref.follower, follower-ref.target(leader)])
