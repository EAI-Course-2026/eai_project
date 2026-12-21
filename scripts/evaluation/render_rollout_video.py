"""Render a dual-view (top + wrist) MP4 demo video from a recorded policy rollout."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import shutil
import subprocess
import sys

import cv2
import numpy as np


def _stage_label(fb: np.ndarray, *, reached_grasp: bool, reached_lift: bool, reached_box: bool, released: bool) -> str:
    if released:
        return "DONE / RELEASED"
    if reached_box:
        return "PLACE"
    if reached_lift:
        return "LIFT & TRANSFER"
    if reached_grasp:
        return "GRASP"
    return "APPROACH"


def _draw_hud(
    canvas: np.ndarray,
    *,
    frame_idx: int,
    total_frames: int,
    t_s: float,
    task: str,
    stage: str,
    row: dict,
) -> None:
    h, w = canvas.shape[:2]
    hud_y = 480
    canvas[hud_y:h, :] = (24, 24, 28)
    cv2.line(canvas, (0, hud_y), (w, hud_y), (68, 72, 82), 1)

    font = cv2.FONT_HERSHEY_SIMPLEX
    fb = row.get("feedback") or [0.0] * 6
    grip = float(fb[5])
    chunk = row.get("chunk_index")
    src = row.get("plan_source") or "sync"
    inf_s = row.get("inference_s")
    inf_txt = f"{inf_s * 1000:.0f}ms" if inf_s is not None else "--"

    # Left: timestamp + frame number (large & crisp for easy trim selection)
    cv2.putText(
        canvas,
        f"t={t_s:05.2f}s  |  f={frame_idx:03d}/{total_frames - 1}",
        (18, hud_y + 38),
        font,
        0.78,
        (90, 235, 255),
        2,
        cv2.LINE_AA,
    )

    # Center: task + stage
    cv2.putText(
        canvas,
        f"{task}   [{stage}]",
        (390, hud_y + 38),
        font,
        0.64,
        (235, 238, 245),
        1,
        cv2.LINE_AA,
    )

    # Right: chunk/prefetch/latency + gripper bar
    meta_txt = f"chunk={chunk} ({src})  infer={inf_txt}  grip={grip:4.1f}%"
    cv2.putText(
        canvas,
        meta_txt,
        (860, hud_y + 24),
        font,
        0.52,
        (175, 185, 200),
        1,
        cv2.LINE_AA,
    )
    bar_x, bar_y, bar_w, bar_h = 860, hud_y + 34, 390, 12
    cv2.rectangle(canvas, (bar_x, bar_y), (bar_x + bar_w, bar_y + bar_h), (65, 70, 80), 1)
    fill_w = int(np.clip(grip / 40.0, 0.0, 1.0) * (bar_w - 2))
    if fill_w > 0:
        cv2.rectangle(canvas, (bar_x + 1, bar_y + 1), (bar_x + 1 + fill_w, bar_y + bar_h - 1), (80, 210, 130), -1)


def _draw_view_badge(img: np.ndarray, label: str) -> None:
    font = cv2.FONT_HERSHEY_SIMPLEX
    (tw, th), _ = cv2.getTextSize(label, font, 0.58, 1)
    cv2.rectangle(img, (10, 10), (22 + tw, 18 + th + 6), (20, 20, 24), -1)
    cv2.putText(img, label, (16, 14 + th), font, 0.58, (235, 240, 245), 1, cv2.LINE_AA)


def render_rollout(
    rollout_dir: Path,
    output_path: Path,
    *,
    start_s: float | None = None,
    end_s: float | None = None,
    start_frame: int | None = None,
    end_frame: int | None = None,
    speed: float = 1.0,
    hud: bool = True,
) -> dict:
    rollout_dir = Path(rollout_dir).resolve()
    output_path = Path(output_path).resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)

    header = json.loads((rollout_dir / "episode.json").read_text(encoding="utf-8"))
    fps = float(header.get("action_hz", 15.0))
    rows = [
        json.loads(line)
        for line in (rollout_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    if not rows:
        raise ValueError(f"No frames in {rollout_dir}")

    total = len(rows)
    i0 = start_frame if start_frame is not None else (int(round(start_s * fps)) if start_s is not None else 0)
    i1 = end_frame if end_frame is not None else (int(round(end_s * fps)) if end_s is not None else total)
    i0 = max(0, min(i0, total - 1))
    i1 = max(i0 + 1, min(i1, total))

    out_fps = fps * speed
    width = 1280
    height = 540 if hud else 480

    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        raise RuntimeError("ffmpeg not found in PATH; install ffmpeg to export H.264 MP4")

    cmd = [
        ffmpeg,
        "-y",
        "-f", "rawvideo",
        "-vcodec", "rawvideo",
        "-pix_fmt", "bgr24",
        "-s", f"{width}x{height}",
        "-r", f"{out_fps:.3f}",
        "-i", "-",
        "-an",
        "-vcodec", "libx264",
        "-preset", "medium",
        "-crf", "18",
        "-pix_fmt", "yuv420p",
        "-movflags", "+faststart",
        str(output_path),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    assert proc.stdin is not None

    reached_grasp = reached_lift = reached_box = released = False
    canvas = np.zeros((height, width, 3), dtype=np.uint8)
    try:
        for idx in range(total):
            row = rows[idx]
            fb = np.asarray(row.get("feedback") or [0.0] * 6, dtype=float)
            if not reached_grasp and fb[1] > 4.0 and fb[5] < 13.0:
                reached_grasp = True
            if reached_grasp and not reached_lift and fb[1] < 0.0:
                reached_lift = True
            if fb[0] > 35.0:
                reached_box = True
            if reached_box and fb[5] > 18.0:
                released = True

            if idx < i0 or idx >= i1:
                continue

            with np.load(rollout_dir / row["frame"], allow_pickle=False) as frame_npz:
                top_bgr = frame_npz["top"][:, :, ::-1].copy()
                wrist_bgr = frame_npz["wrist"][:, :, ::-1].copy()
            if top_bgr.shape[:2] != (480, 640):
                top_bgr = cv2.resize(top_bgr, (640, 480))
            if wrist_bgr.shape[:2] != (480, 640):
                wrist_bgr = cv2.resize(wrist_bgr, (640, 480))

            _draw_view_badge(top_bgr, "TOP VIEW")
            _draw_view_badge(wrist_bgr, "WRIST VIEW")
            canvas[0:480, 0:640] = top_bgr
            canvas[0:480, 640:1280] = wrist_bgr

            if hud:
                stage = _stage_label(
                    fb,
                    reached_grasp=reached_grasp,
                    reached_lift=reached_lift,
                    reached_box=reached_box,
                    released=released,
                )
                _draw_hud(
                    canvas,
                    frame_idx=idx,
                    total_frames=total,
                    t_s=idx / fps,
                    task=str(row.get("task", "")),
                    stage=stage,
                    row=row,
                )

            proc.stdin.write(canvas.tobytes())
    finally:
        proc.stdin.close()
        stderr = proc.stderr.read().decode("utf-8", errors="replace") if proc.stderr else ""
        rc = proc.wait()
        if rc != 0:
            raise RuntimeError(f"ffmpeg failed (rc={rc}): {stderr[-500:]}")

    return {
        "input": str(rollout_dir),
        "output": str(output_path),
        "source_fps": fps,
        "output_fps": out_fps,
        "frames_rendered": i1 - i0,
        "start_frame": i0,
        "end_frame": i1,
        "start_s": round(i0 / fps, 2),
        "end_s": round(i1 / fps, 2),
        "duration_s": round((i1 - i0) / out_fps, 2),
        "resolution": [width, height],
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("rollout", type=Path, help="Rollout directory containing episode.json & frames.jsonl")
    parser.add_argument("-o", "--output", type=Path, help="Output .mp4 path")
    parser.add_argument("--start-s", type=float, default=None, help="Start time in seconds (inclusive)")
    parser.add_argument("--end-s", type=float, default=None, help="End time in seconds (exclusive)")
    parser.add_argument("--start-frame", type=int, default=None, help="Start frame index (overrides --start-s)")
    parser.add_argument("--end-frame", type=int, default=None, help="End frame index (overrides --end-s)")
    parser.add_argument("--speed", type=float, default=1.0, help="Playback speed multiplier (default: 1.0)")
    parser.add_argument("--no-hud", action="store_true", help="Omit bottom telemetry HUD bar (1280x480)")
    args = parser.parse_args(argv)

    out = args.output or args.rollout.with_name(f"{args.rollout.name}.mp4")
    summary = render_rollout(
        args.rollout,
        out,
        start_s=args.start_s,
        end_s=args.end_s,
        start_frame=args.start_frame,
        end_frame=args.end_frame,
        speed=args.speed,
        hud=not args.no_hud,
    )
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
