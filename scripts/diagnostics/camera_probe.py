"""Probe one OpenCV camera and say why it did or did not produce a picture.

Run it from the terminal that is allowed to use the camera; the permission is
granted to the host application of the process, not to the repository.

    uv run python scripts/diagnostics/camera_probe.py              # list, pick, probe
    uv run python scripts/diagnostics/camera_probe.py --list       # devices only
    uv run python scripts/diagnostics/camera_probe.py --preview    # live window, q quits
    uv run python scripts/diagnostics/camera_probe.py --save       # one JPEG under outputs/
"""

from __future__ import annotations

import argparse
import contextlib
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

import cv2  # noqa: E402

from eai_robot.perception.capture.devices import (  # noqa: E402
    CameraUnavailable, default_device, grab_frame, is_internal, list_devices,
    open_capture, probe_device, resolve_device,
)
from eai_robot.perception.capture.diagnosis import SETTINGS_PANE, diagnose  # noqa: E402
from eai_robot.perception.capture.orientation import (  # noqa: E402
    MIRRORS, ROTATIONS, apply_orientation, describe,
)

EXIT_OK, EXIT_FAILED, EXIT_PERMISSION = 0, 1, 2
NOISE = ("not authorized", "error", "fail", "cannot", "denied", "warning", "bound")


@contextlib.contextmanager
def captured_stderr():
    """Collect the warnings OpenCV's C++ layer writes straight to descriptor 2.

    Python cannot see those writes, and the macOS permission denial arrives only
    that way, so the descriptor is redirected to a temporary file for the length
    of one probe. Safe here because this process opens a single camera.
    """
    sys.stderr.flush()
    with tempfile.TemporaryFile(mode="w+b") as buffer:
        saved = os.dup(2)
        try:
            os.dup2(buffer.fileno(), 2)
            yield buffer
        finally:
            os.dup2(saved, 2)
            os.close(saved)


def read_log(buffer) -> str:
    buffer.seek(0)
    return buffer.read().decode("utf-8", "replace")


def noisy_lines(log: str) -> list[str]:
    return [line.strip() for line in log.splitlines()
            if any(word in line.lower() for word in NOISE)]


def select(args, devices: list[dict]) -> tuple[int, str]:
    if args.device:
        match = resolve_device(args.device, devices)
        return match["index"], match["name"]
    if args.index is not None:
        known = next((item["name"] for item in devices if item["index"] == args.index), "")
        return args.index, known
    match = default_device(devices)
    if match is None:
        raise CameraUnavailable("没有枚举到任何相机")
    return match["index"], match["name"]


def print_devices(devices: list[dict], chosen: dict | None = None) -> None:
    if not devices:
        print("没有枚举到相机（枚举不需要相机权限）")
        return
    print(f"发现 {len(devices)} 个相机:")
    for device in devices:
        marks = []
        if chosen is not None and device["index"] == chosen["index"]:
            marks.append("默认")
        if is_internal(device):
            marks.append("内置/虚拟")
        suffix = f"  [{' '.join(marks)}]" if marks else ""
        print(f"  {device['index']}: {device['name']}{suffix}")


def print_report(report: dict, result: dict, log: str) -> None:
    print()
    print(f"结论：{result['summary']}")
    lines = noisy_lines(log)
    if lines:
        print("OpenCV 输出：")
        for line in lines[:6]:
            print(f"  {line}")
    if result["actions"]:
        print("下一步：")
        for number, action in enumerate(result["actions"], 1):
            print(f"  {number}. {action}")


def snapshot_dir(args) -> Path:
    stamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
    return Path(args.output_dir).expanduser() / f"{stamp}_camera"


def save_report(frame, report: dict, result: dict, destination: Path) -> bool:
    destination.mkdir(parents=True, exist_ok=True)
    image = destination / "frame.jpg"
    if not cv2.imwrite(str(image), frame):
        print(f"写图片失败：{image}")
        return False
    payload = {"report": report, "diagnosis": result}
    (destination / "report.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"已保存：{image}")
    return True


def preview(index: int, label: str, args) -> int:
    capture = open_capture(index)
    if not capture.isOpened():
        capture.release()
        print(f"无法打开 {label}，先不加 --preview 跑一次看诊断")
        return EXIT_FAILED
    window = f"camera {index} {label}"[:60]
    print(f"预览 {label}；点一下预览窗口，按 r 顺时针转 90°，按 s 存一帧，"
          "按 q 或 Esc 退出。也可回到终端按 Ctrl+C 退出。", flush=True)
    rotation = args.rotate
    saved = 0
    try:
        while True:
            ok, frame = capture.read()
            if not ok or frame is None:
                print("读帧中断（设备被拔掉或被其他程序抢占）")
                return EXIT_FAILED
            frame = apply_orientation(frame, rotation, args.mirror)
            try:
                cv2.imshow(window, frame)
            except cv2.error as exc:
                print(f"无法打开预览窗口：{exc}；改用 --save 存一帧检查画面")
                return EXIT_FAILED
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                return EXIT_OK
            if key == ord("r"):
                rotation = (rotation + 90) % 360
                print(f"预览方向：{describe(rotation, args.mirror)}", flush=True)
            elif key == ord("s"):
                saved += 1
                target = snapshot_dir(args) / f"key-{saved}.jpg"
                target.parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(target), frame)
                print(f"已保存：{target}")
    except KeyboardInterrupt:
        return 130
    finally:
        capture.release()
        cv2.destroyAllWindows()


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="列出相机、探测能否出图，并给出下一步该查什么。")
    parser.add_argument("--list", action="store_true", help="只列出设备，不打开相机")
    parser.add_argument("--device", help="按名字选择相机（用 --list 里的完整名字）")
    parser.add_argument("--index", type=int, help="按序号选择相机（插拔后序号会变）")
    parser.add_argument("--frames", type=int, default=30, help="探测时读多少帧")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--rotate", type=int, default=0, choices=list(ROTATIONS),
                        help="顺时针旋转角度，用于把腕部相机的画面转正")
    parser.add_argument("--mirror", default="none", choices=list(MIRRORS),
                        help="镜像方式，安装方向反了时使用")
    parser.add_argument("--preview", action="store_true", help="打开实时预览窗口")
    parser.add_argument("--save", action="store_true", help="把一帧和报告存到 outputs/")
    parser.add_argument("--output-dir", default=str(ROOT / "outputs/camera"))
    parser.add_argument("--json", action="store_true", help="只输出机器可读结果")
    parser.add_argument("--open-settings", action="store_true",
                        help="打开 macOS 相机权限面板后退出")
    parser.add_argument("--verbose", action="store_true", help="打印完整 OpenCV 输出")
    return parser.parse_args(argv)


def run_probe(index: int, args) -> tuple[dict, str]:
    """Probe one index and keep the C++ warnings that explain a failure."""
    with captured_stderr() as buffer:
        report = probe_device(index, frames=args.frames,
                              width=args.width, height=args.height)
        return report, read_log(buffer)


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.open_settings:
        subprocess.run(["open", SETTINGS_PANE], check=False)
        return EXIT_OK

    try:
        devices = list_devices()
    except CameraUnavailable as exc:
        if args.index is None:
            print(f"{exc}\n修复枚举后重试，或用已通过实际画面核对的 --index 序号")
            return EXIT_FAILED
        devices = []

    if args.list:
        print_devices(devices, default_device(devices))
        return EXIT_OK

    try:
        index, label = select(args, devices)
    except CameraUnavailable as exc:
        print(f"{exc}\n先运行 --list 看当前有哪些设备")
        return EXIT_FAILED
    target = label or f"序号 {index}"

    report, log = run_probe(index, args)
    result = diagnose(report, log, devices, target=target)

    if args.json:
        print(json.dumps({"target": target, "report": report, "diagnosis": result,
                          "orientation": describe(args.rotate, args.mirror)},
                         ensure_ascii=False, indent=2))
    else:
        print_devices(devices, {"index": index})
        print(f"目标：{target}（序号 {index}）")
        if args.rotate or args.mirror != "none":
            print(f"方向：{describe(args.rotate, args.mirror)}")
        print_report(report, result, log)
        if args.verbose and log.strip():
            print(log.strip())

    if result["verdict"] != "ok":
        return EXIT_PERMISSION if result["verdict"] == "permission" else EXIT_FAILED

    if args.preview:
        return preview(index, target, args)

    if args.save:
        frame, error = grab_frame(index, args.width, args.height)
        if error:
            print(f"取帧失败：{error}")
            return EXIT_FAILED
        frame = apply_orientation(frame, args.rotate, args.mirror)
        return EXIT_OK if save_report(frame, report, result, snapshot_dir(args)) else EXIT_FAILED

    print("加 --preview 看实时画面，加 --save 存一帧核对成像。")
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
