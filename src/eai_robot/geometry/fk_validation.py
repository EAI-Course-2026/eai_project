"""Offline FK accuracy check against planar cutting-mat readings.

Pure numpy: no device access, no calibration or trajectory writes.
FK points must already include the probe/tip offset and be expressed in the
same robot base frame as the FK model.
"""

from __future__ import annotations

from typing import Any, Mapping, Sequence

import numpy as np

FK_UNIT_TO_MM = {"m": 1000.0, "mm": 1.0}


def _points(values: Any, columns: int, name: str) -> np.ndarray:
    array = np.asarray(values, dtype=float)
    if array.ndim != 2 or array.shape[1] != columns:
        raise ValueError(f"{name} 必须是 N×{columns} 数值数组")
    if len(array) < 3:
        raise ValueError(f"{name} 至少需要 3 个点")
    if not np.all(np.isfinite(array)):
        raise ValueError(f"{name} 包含非有限值")
    return array


def _require_non_collinear(points: np.ndarray, name: str) -> None:
    centered = points - points.mean(axis=0)
    singular = np.linalg.svd(centered, compute_uv=False)
    scale = float(singular[0]) if singular.size else 0.0
    if scale == 0.0:
        raise ValueError(f"{name} 重合，无法确定刚体旋转")
    tolerance = max(centered.shape) * np.finfo(float).eps * scale
    if int(np.sum(singular > tolerance)) < 2:
        raise ValueError(f"{name} 共线，无法确定刚体旋转")


def fit_plane(points_mm: Sequence[Sequence[float]]) -> tuple[np.ndarray, np.ndarray]:
    """Return signed distances to the least-squares plane and its unit normal."""
    points = _points(points_mm, 3, "三维点集")
    _require_non_collinear(points, "三维点集")
    centered = points - points.mean(axis=0)
    _, _, vt = np.linalg.svd(centered)
    normal = vt[-1]
    if normal[int(np.argmax(np.abs(normal)))] < 0:
        normal = -normal
    return centered @ normal, normal


def kabsch_align(
    model_points: Sequence[Sequence[float]],
    real_points: Sequence[Sequence[float]],
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Best proper rigid transform mapping model points to measured points."""
    model = _points(model_points, 3, "模型点")
    real = _points(real_points, 3, "实测板点")
    if len(model) != len(real):
        raise ValueError("模型点数和实测点数必须一致")
    _require_non_collinear(model, "模型点")
    _require_non_collinear(real, "实测板点")

    mu_model = model.mean(axis=0)
    mu_real = real.mean(axis=0)
    h = (model - mu_model).T @ (real - mu_real)
    u, _, vt = np.linalg.svd(h)
    determinant = float(np.linalg.det(vt.T @ u.T))
    correction = np.diag([1.0, 1.0, 1.0 if determinant >= 0 else -1.0])
    rotation = vt.T @ correction @ u.T
    translation = mu_real - rotation @ mu_model
    aligned = model @ rotation.T + translation
    return rotation, translation, aligned


def _pairwise_distances(model: np.ndarray, real: np.ndarray) -> list[dict[str, float | int]]:
    pairs = []
    for i in range(len(model)):
        for j in range(i + 1, len(model)):
            d_model = float(np.linalg.norm(model[i] - model[j]))
            d_real = float(np.linalg.norm(real[i] - real[j]))
            pairs.append(
                dict(
                    index_a=i + 1,
                    index_b=j + 1,
                    model_mm=d_model,
                    real_mm=d_real,
                    error_mm=d_model - d_real,
                )
            )
    return pairs


def _rms(values: np.ndarray) -> float:
    return float(np.sqrt(np.mean(np.square(values))))


def analyse(
    fk_points: Sequence[Sequence[float]],
    mat_points: Sequence[Sequence[float]],
    *,
    fk_unit: str,
    mat_unit_mm: float,
    joints_deg: Sequence[Sequence[float]] | None = None,
    metadata: Mapping[str, Any] | None = None,
    good_rms_mm: float = 5.0,
    good_max_mm: float = 8.0,
    usable_rms_mm: float = 12.0,
) -> dict[str, Any]:
    """Compare FK coordinates with planar cutting-mat coordinates.

    ``mat_unit_mm`` converts one input mat unit to millimetres: 5.0 for 5 mm
    cells, 10.0 for centimetres and 1.0 for millimetres.
    """
    if fk_unit not in FK_UNIT_TO_MM:
        raise ValueError(f"fk_unit 只能是 {sorted(FK_UNIT_TO_MM)}")
    mat_scale = float(mat_unit_mm)
    if not np.isfinite(mat_scale) or mat_scale <= 0:
        raise ValueError("mat_unit_mm 必须为正有限数")
    if not (0 < good_rms_mm <= usable_rms_mm and good_max_mm > 0):
        raise ValueError("诊断阈值必须满足 0 < good_rms_mm <= usable_rms_mm 且 good_max_mm > 0")

    fk_raw = _points(fk_points, 3, "FK 点")
    mat_raw = _points(mat_points, 2, "切割板点")
    if len(fk_raw) != len(mat_raw):
        raise ValueError("FK 点数和切割板点数必须一致")
    n = len(fk_raw)

    saved_joints = None
    if joints_deg is not None:
        saved_joints = np.asarray(joints_deg, dtype=float)
        if saved_joints.shape != (n, 6) or not np.all(np.isfinite(saved_joints)):
            raise ValueError(f"joints_deg 必须是 {n}×6 的有限数值数组")
        saved_joints = saved_joints.tolist()

    model_mm = fk_raw * FK_UNIT_TO_MM[fk_unit]
    mat_mm = mat_raw * mat_scale
    real_mm = np.hstack([mat_mm, np.zeros((n, 1), dtype=float)])

    plane_distances, plane_normal = fit_plane(model_mm)

    pairs = _pairwise_distances(model_mm, real_mm)
    pair_errors = np.asarray([pair["error_mm"] for pair in pairs], dtype=float)
    model_total = float(sum(pair["model_mm"] for pair in pairs))
    real_total = float(sum(pair["real_mm"] for pair in pairs))
    if real_total <= 0:
        raise ValueError("切割板点距离全为零")
    scale_ratio = model_total / real_total
    worst_pair = max(pairs, key=lambda pair: abs(pair["error_mm"]))

    rotation, translation, aligned = kabsch_align(model_mm, real_mm)
    difference = aligned - real_mm
    error_3d = np.linalg.norm(difference, axis=1)
    error_xy = np.linalg.norm(difference[:, :2], axis=1)
    error_z = difference[:, 2]

    rmse_3d = _rms(error_3d)
    max_3d = float(np.max(error_3d))
    status = "good" if rmse_3d < good_rms_mm and max_3d < good_max_mm else (
        "usable" if rmse_3d < usable_rms_mm else "check"
    )

    messages: list[str] = []
    if status == "good":
        messages.append("3D 综合误差在良好区间内。")
    elif status == "usable":
        messages.append("存在轻度误差，检查重力下垂、回差、个别关节零点或探针偏置。")
    else:
        messages.append("误差偏大，先核对测点顺序、网格读数和探针偏置。")
    if abs(scale_ratio - 1.0) > 0.05:
        messages.append("尺度比例明显偏离 1.0，检查 URDF 连杆长度及探针长度是否计入 TCP。")
    if float(np.max(np.abs(plane_distances))) > 8.0:
        messages.append("模型点共面性偏差超过 8 mm，检查关节零点/方向或几何模型。")
    if status != "good":
        worst_point = int(np.argmax(error_3d)) + 1
        messages.append(f"最大残差在点 #{worst_point}，优先核对这一点与其邻近点的读数。")

    points = [
        dict(
            index=i + 1,
            fk_mm=model_mm[i].tolist(),
            mat_mm=mat_mm[i].tolist(),
            plane_distance_mm=float(plane_distances[i]),
            error_3d_mm=float(error_3d[i]),
            error_xy_mm=float(error_xy[i]),
            error_z_mm=float(error_z[i]),
            aligned_mm=aligned[i].tolist(),
        )
        for i in range(n)
    ]

    transform = np.eye(4, dtype=float)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation

    report: dict[str, Any] = {
        "schema_version": 1,
        "point_count": n,
        "units": {
            "fk_input": fk_unit,
            "mat_unit_mm": mat_scale,
            "output": "mm",
        },
        "plane": {
            "normal": plane_normal.tolist(),
            "distances_mm": plane_distances.tolist(),
            "rms_mm": _rms(plane_distances),
            "max_abs_mm": float(np.max(np.abs(plane_distances))),
        },
        "pairwise": {
            "count": len(pairs),
            "rms_mm": _rms(pair_errors),
            "mean_mm": float(np.mean(pair_errors)),
            "max_abs_mm": float(np.max(np.abs(pair_errors))),
            "scale_ratio": float(scale_ratio),
            "worst_pair": worst_pair,
            "pairs": pairs,
        },
        "alignment": {
            "board_from_base": transform.tolist(),
            "rotation": rotation.tolist(),
            "translation_mm": translation.tolist(),
            "rms_3d_mm": rmse_3d,
            "max_3d_mm": max_3d,
            "rms_xy_mm": _rms(error_xy),
            "max_xy_mm": float(np.max(error_xy)),
            "rms_z_mm": _rms(error_z),
            "max_abs_z_mm": float(np.max(np.abs(error_z))),
        },
        "points": points,
        "diagnosis": {
            "status": status,
            "thresholds_mm": {
                "good_rms": good_rms_mm,
                "good_max": good_max_mm,
                "usable_rms": usable_rms_mm,
            },
            "messages": messages,
        },
    }
    if saved_joints is not None:
        report["joints_deg"] = saved_joints
    if metadata is not None:
        report["metadata"] = dict(metadata)
    return report


def format_report(report: Mapping[str, Any]) -> str:
    """Render a concise terminal summary from an analysis report."""
    alignment = report["alignment"]
    pairwise = report["pairwise"]
    plane = report["plane"]
    diagnosis = report["diagnosis"]
    lines = [
        "=" * 72,
        f"SO101 FK 精度校验（{report['point_count']} 点，单位 mm）",
        "=" * 72,
        "",
        "[1] 模型点共面性",
        f"    平面拟合 RMSE {plane['rms_mm']:.2f} mm | 最大偏离 {plane['max_abs_mm']:.2f} mm",
        "    平面法向量 [" + ", ".join(f"{value:.3f}" for value in plane["normal"]) + "]",
        "",
        "[2] 点间距离比对（模型 3D 距离 vs 切割板 2D 距离）",
        f"    RMSE {pairwise['rms_mm']:.2f} mm | 平均偏差 {pairwise['mean_mm']:+.2f} mm | "
        f"最大绝对偏差 {pairwise['max_abs_mm']:.2f} mm",
        f"    综合尺度比例（FK / 实测）{pairwise['scale_ratio']:.4f}",
    ]
    worst = pairwise["worst_pair"]
    lines.append(
        f"    最差点对 #{worst['index_a']} <-> #{worst['index_b']}: "
        f"{worst['model_mm']:.1f} mm vs {worst['real_mm']:.1f} mm，差 {worst['error_mm']:+.2f} mm"
    )
    lines += [
        "",
        "[3] Kabsch 刚体对齐（模型坐标 → 板面坐标）",
        f"    3D RMSE {alignment['rms_3d_mm']:.2f} mm | 最大单点残差 {alignment['max_3d_mm']:.2f} mm",
        f"    XY RMSE {alignment['rms_xy_mm']:.2f} mm | Z RMSE {alignment['rms_z_mm']:.2f} mm",
        "",
        "    逐点误差明细 (mm):",
        f"    {'点号':<4} {'3D总残差':>9} {'XY误差':>9} {'Z残差':>9} {'模型共面偏离':>12}",
        "    " + "-" * 52,
    ]
    for point in report["points"]:
        lines.append(
            f"    #{point['index']:<3} {point['error_3d_mm']:>9.2f} "
            f"{point['error_xy_mm']:>9.2f} {point['error_z_mm']:>+9.2f} "
            f"{point['plane_distance_mm']:>+12.2f}"
        )
    lines += ["", f"[4] 诊断：{diagnosis['status']}"]
    for message in diagnosis["messages"]:
        lines.append(f"    - {message}")
    lines += [
        "",
        "    board_from_base（模型坐标到板面坐标的刚体变换，单位 mm）：",
    ]
    for row in alignment["board_from_base"]:
        lines.append("    [" + ", ".join(f"{value: .4f}" for value in row) + "]")
    return "\n".join(lines)
