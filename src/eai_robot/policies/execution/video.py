"""Live 30 fps dual-view (top + wrist) MP4 recorder for policy rollouts.

Reads ``camera.latest_frame`` under ``camera.frame_lock`` in a background thread
so video capture stays smooth regardless of the policy replanning horizon
(e.g. ``chunk_steps=30``) without blocking the 15 Hz hardware control loop.
"""
from __future__ import annotations

from pathlib import Path
import shutil
import subprocess
import threading
import time

import cv2
import numpy as np


def _draw_badge(img: np.ndarray, label: str) -> None:
    font = cv2.FONT_HERSHEY_SIMPLEX
    (tw, th), _ = cv2.getTextSize(label, font, 0.56, 1)
    cv2.rectangle(img, (10, 10), (22 + tw, 18 + th + 6), (20, 20, 24), -1)
    cv2.putText(img, label, (16, 14 + th), font, 0.56, (235, 240, 245), 1, cv2.LINE_AA)


class DualViewVideoRecorder:
    """Background 30 fps H.264 recorder pulling live frames from ``owner.robot.cameras``."""

    def __init__(
        self,
        cameras: dict,
        output_path: Path | str,
        *,
        fps: float = 30.0,
        task: str = "",
        hud: bool = True,
    ) -> None:
        self.cameras = cameras
        self.output_path = Path(output_path).resolve()
        self.fps = float(fps)
        self.task = task
        self.hud = hud
        self.width = 1280
        self.height = 528 if hud else 480
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._proc: subprocess.Popen | None = None
        self.frames_written = 0
        self.error: str | None = None

    def start(self) -> None:
        if self._thread is not None:
            raise RuntimeError("Recorder already started")
        ffmpeg = shutil.which("ffmpeg")
        if not ffmpeg:
            raise RuntimeError("ffmpeg not found in PATH; install ffmpeg to record MP4")
        self.output_path.parent.mkdir(parents=True, exist_ok=True)
        cmd = [
            ffmpeg,
            "-y",
            "-f", "rawvideo",
            "-vcodec", "rawvideo",
            "-pix_fmt", "bgr24",
            "-s", f"{self.width}x{self.height}",
            "-r", f"{self.fps:.3f}",
            "-i", "-",
            "-an",
            "-vcodec", "libx264",
            "-preset", "veryfast",
            "-crf", "18",
            "-pix_fmt", "yuv420p",
            "-movflags", "+faststart",
            str(self.output_path),
        ]
        self._proc = subprocess.Popen(
            cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE
        )
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="policy-video-recorder", daemon=True)
        self._thread.start()

    def _grab_bgr(self, role: str) -> np.ndarray | None:
        cam = self.cameras.get(role)
        if cam is None:
            return None
        with cam.frame_lock:
            frame = cam.latest_frame
            if frame is None:
                return None
            rgb = frame.copy()
        bgr = rgb[:, :, ::-1].copy()
        if bgr.shape[:2] != (480, 640):
            bgr = cv2.resize(bgr, (640, 480))
        return bgr

    def _loop(self) -> None:
        assert self._proc is not None and self._proc.stdin is not None
        interval = 1.0 / self.fps
        started = time.perf_counter()
        next_tick = started
        canvas = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        last_top: np.ndarray | None = None
        last_wrist: np.ndarray | None = None
        font = cv2.FONT_HERSHEY_SIMPLEX
        try:
            while not self._stop.is_set():
                top = self._grab_bgr("top")
                wrist = self._grab_bgr("wrist")
                if top is not None:
                    last_top = top
                if wrist is not None:
                    last_wrist = wrist
                if last_top is not None and last_wrist is not None:
                    t_frame = last_top.copy()
                    w_frame = last_wrist.copy()
                    _draw_badge(t_frame, "TOP VIEW")
                    _draw_badge(w_frame, "WRIST VIEW")
                    canvas[0:480, 0:640] = t_frame
                    canvas[0:480, 640:1280] = w_frame
                    if self.hud:
                        elapsed = time.perf_counter() - started
                        canvas[480:self.height, :] = (24, 24, 28)
                        cv2.line(canvas, (0, 480), (self.width, 480), (68, 72, 82), 1)
                        cv2.putText(
                            canvas,
                            f"t={elapsed:05.2f}s  |  30fps LIVE",
                            (18, 513),
                            font,
                            0.70,
                            (90, 235, 255),
                            2,
                            cv2.LINE_AA,
                        )
                        if self.task:
                            cv2.putText(
                                canvas,
                                self.task,
                                (380, 513),
                                font,
                                0.64,
                                (235, 238, 245),
                                1,
                                cv2.LINE_AA,
                            )
                    self._proc.stdin.write(canvas.tobytes())
                    self.frames_written += 1
                next_tick += interval
                sleep_s = next_tick - time.perf_counter()
                if sleep_s > 0:
                    self._stop.wait(sleep_s)
                else:
                    next_tick = time.perf_counter()
        except Exception as exc:
            self.error = f"{type(exc).__name__}: {exc}"

    def stop(self) -> dict:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            self._thread = None
        stderr = ""
        if self._proc is not None:
            if self._proc.stdin is not None:
                try:
                    self._proc.stdin.close()
                except OSError:
                    pass
            try:
                if self._proc.stderr is not None:
                    stderr = self._proc.stderr.read().decode("utf-8", errors="replace")
                    self._proc.stderr.close()
                rc = self._proc.wait(timeout=10.0)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                rc = self._proc.wait()
            self._proc = None
            if rc != 0 and self.error is None:
                self.error = f"ffmpeg exited {rc}: {stderr[-300:]}"
        return {
            "path": str(self.output_path),
            "fps": self.fps,
            "frames_written": self.frames_written,
            "duration_s": round(self.frames_written / self.fps, 2),
            "error": self.error,
        }
