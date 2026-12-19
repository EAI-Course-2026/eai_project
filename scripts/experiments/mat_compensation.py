"""Fit an inverse affine map for one fixed approach, from measured contacts (mm).

CSV columns: x,y,land_x,land_y,touch_z. x,y are requested mat coordinates;
land_x,land_y must be measured independently on that mat. touch_z is the
controller height at observed contact. Repeat the same command on separate rows.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def estimate(data):
    rows = np.asarray(data, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 5 or not np.isfinite(rows).all():
        raise ValueError("需要五列有效毫米读数")
    targets = np.unique(rows[:, :2], axis=0)
    means, repeats = [], []
    for target in targets:
        group = rows[(rows[:, :2] == target).all(axis=1), 2:]
        means.append(group.mean(axis=0))
        if len(group) >= 3:
            delta = group[:, None, :2] - group[None, :, :2]
            repeats.append(dict(target=target.tolist(), n=len(group),
                                max_xy_mm=float(np.linalg.norm(delta, axis=2).max()),
                                z_span_mm=float(np.ptp(group[:, 2]))))
    result = dict(units="mm", sites=len(targets), repeats=repeats,
                  repeat_pass=len(repeats)>=3 and all(r["max_xy_mm"]<=3 for r in repeats))
    if len(targets)<9 or not result["repeat_pass"]:
        return result
    measured = np.array(means)
    design = np.c_[np.ones(len(targets)), measured[:, :2]]
    outputs = np.c_[targets-measured[:, :2], measured[:, 2]]

    def fit(mask):
        coef, _, rank, _ = np.linalg.lstsq(design[mask], outputs[mask], rcond=None)
        if rank < 3:
            raise ValueError("实际落点不足以确定平面")
        return coef

    residual = np.array([design[i] @ fit(np.arange(len(targets))!=i)-outputs[i]
                         for i in range(len(targets))])
    result.update(basis=["1","desired_mat_x","desired_mat_y"],
                  outputs=["add_x","add_y","touch_z"], coefficients=fit(slice(None)).tolist(),
                  loo_xy_rms_mm=float(np.sqrt(np.mean(np.sum(residual[:, :2]**2,axis=1)))),
                  loo_z_rms_mm=float(np.sqrt(np.mean(residual[:, 2]**2))))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv",type=Path)
    with parser.parse_args().csv.open() as src:
        rows = [[r[k] for k in ("x","y","land_x","land_y","touch_z")] for r in csv.DictReader(src)]
    print(json.dumps(estimate(rows),indent=2,allow_nan=False))
