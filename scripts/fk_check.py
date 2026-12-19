"""Offline FK accuracy check from FK points and cutting-mat readings.

Reads a JSON file and never opens a serial port or moves the arm.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

from eai_robot.geometry.fk_validation import analyse, format_report


def _read_input(source: str) -> dict:
    text = sys.stdin.read() if source == "-" else Path(source).read_text(encoding="utf-8")
    data = json.loads(text)
    if not isinstance(data, dict):
        raise ValueError("输入 JSON 顶层必须是对象")
    return data


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", help="输入 JSON 文件；- 表示从标准输入读取")
    parser.add_argument("--output", type=Path, help="保存完整 JSON 报告；默认只打印摘要")
    parser.add_argument("--fk-unit", choices=("m", "mm"), help="覆盖输入文件的 fk_unit")
    parser.add_argument("--mat-unit-mm", type=float, help="覆盖输入文件的 mat_unit_mm，例如 5mm 格填 5.0")
    parser.add_argument("--good-rms-mm", type=float, default=5.0, help="良好区间 3D RMSE 阈值")
    parser.add_argument("--good-max-mm", type=float, default=8.0, help="良好区间最大单点残差阈值")
    parser.add_argument("--usable-rms-mm", type=float, default=12.0, help="可用区间 3D RMSE 阈值")
    args = parser.parse_args(argv)

    try:
        data = _read_input(args.input)
        fk_unit = args.fk_unit or data.get("fk_unit")
        if fk_unit is None:
            raise ValueError("缺少 fk_unit：在输入 JSON 填写 m 或 mm，或用 --fk-unit 指定")
        mat_unit_mm = (
            args.mat_unit_mm if args.mat_unit_mm is not None else data.get("mat_unit_mm")
        )
        if mat_unit_mm is None:
            raise ValueError(
                "缺少 mat_unit_mm：5mm 格填 5.0，厘米填 10.0，毫米填 1.0；"
                "也可用 --mat-unit-mm 指定"
            )
        if "fk_points" not in data or "mat_points" not in data:
            raise ValueError("输入 JSON 缺少 fk_points 或 mat_points")
        known = {"fk_unit", "mat_unit_mm", "fk_points", "mat_points", "joints_deg", "metadata"}
        extra = {key: value for key, value in data.items() if key not in known}
        metadata = data.get("metadata") or {}
        if not isinstance(metadata, dict):
            raise ValueError("metadata 必须是对象")
        if extra:
            metadata = {**extra, **metadata}
        report = analyse(
            data["fk_points"],
            data["mat_points"],
            fk_unit=fk_unit,
            mat_unit_mm=mat_unit_mm,
            joints_deg=data.get("joints_deg"),
            metadata=metadata or None,
            good_rms_mm=args.good_rms_mm,
            good_max_mm=args.good_max_mm,
            usable_rms_mm=args.usable_rms_mm,
        )
        print(format_report(report))
        if args.output is not None:
            if args.output.exists():
                raise ValueError(f"输出已存在，拒绝覆盖：{args.output}")
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(
                json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                encoding="utf-8",
            )
            print(f"\n报告已保存：{args.output}")
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        raise SystemExit(f"错误：{exc}") from exc
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
