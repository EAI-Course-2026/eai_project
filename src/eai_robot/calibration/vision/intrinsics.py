"""Read OpenCV pinhole calibration files."""
import json
from pathlib import Path

import numpy as np


def load_intrinsics(path):
    """Read rehearsal or collaborator pinhole results without changing the file."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("intrinsics must be a JSON object")

    def field(primary, alternate):
        if primary in data and alternate in data and data[primary] != data[alternate]:
            raise ValueError(f"conflicting intrinsics fields: {primary} and {alternate}")
        if primary in data:
            return data[primary]
        if alternate in data:
            return data[alternate]
        raise ValueError(f"missing intrinsics field: {primary} or {alternate}")

    if field("distortion_model", "model") != "opencv_pinhole":
        raise ValueError("distortion_model must be opencv_pinhole")
    if "schema_version" in data and (type(data["schema_version"]) is not int
                                     or data["schema_version"] != 1):
        raise ValueError("unsupported intrinsics schema_version (expected 1)")
    try:
        size_data = data["image_size"]
        if isinstance(size_data, dict):
            size = (size_data["width"], size_data["height"])
        elif isinstance(size_data, list):
            size = tuple(size_data)
        else:
            raise ValueError("image_size must be [width, height] or a width/height object")
        matrix = np.asarray(data["camera_matrix"], dtype=float)
        distortion = np.asarray(field("distortion", "distortion_coefficients"), dtype=float)
    except (KeyError, TypeError) as exc:
        raise ValueError("missing or invalid intrinsics fields") from exc
    if (len(size) != 2 or any(type(v) is not int or v <= 0 for v in size)
            or matrix.shape != (3, 3) or not np.all(np.isfinite(matrix))
            or matrix[0, 0] <= 0 or matrix[1, 1] <= 0
            or not np.allclose(matrix[2], [0, 0, 1])
            or matrix[0, 1] != 0 or matrix[1, 0] != 0
            or distortion.ndim != 1 or distortion.size not in (4, 5, 8, 12, 14)
            or not np.all(np.isfinite(distortion))):
        raise ValueError("invalid pinhole intrinsics, distortion, or image_size")
    return size, matrix, distortion
