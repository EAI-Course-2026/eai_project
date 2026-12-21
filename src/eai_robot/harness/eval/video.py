"""Record an evaluation turn from both existing Camera Broker streams."""

from contextlib import ExitStack, contextmanager
import shutil
import subprocess
from threading import Event, Thread
import time

from eai_robot.runtime.camera_broker import Observer, ROLES, Unavailable

FPS = 12
VIDEO_NAMES = {role: f"{role}.mp4" for role in ROLES}


@contextmanager
def _record_view(path, role, ffmpeg, result):
    observer = Observer()
    first, _ = observer.read(role)
    encoder = subprocess.Popen(
        [ffmpeg, "-nostdin", "-loglevel", "error", "-n",
         "-f", "mjpeg", "-framerate", str(FPS), "-i", "pipe:0",
         "-an", "-c:v", "libx264", "-preset", "veryfast", "-threads", "2",
         "-crf", "17", "-pix_fmt", "yuv420p", "-g", str(FPS * 2),
         "-movflags", "+frag_keyframe+empty_moov+default_base_moof", str(path)],
        stdin=subprocess.PIPE,
    )
    stop = Event()
    result.update(fps=FPS, frames=0, repeated_frames=0)

    def capture():
        frame = first
        tick = time.monotonic()
        try:
            with encoder.stdin as stream:
                while True:
                    stream.write(frame)
                    result["frames"] += 1
                    tick += 1 / FPS
                    if stop.wait(max(0, tick - time.monotonic())):
                        return
                    try:
                        frame, _ = observer.read(role, timeout=1 / FPS)
                    except Unavailable:
                        result["repeated_frames"] += 1
        except Exception as exc:
            result["error"] = str(exc)

    worker = Thread(target=capture, name=f"eval-video-{role}", daemon=True)
    try:
        worker.start()
        yield
    finally:
        stop.set()
        if worker.ident is not None:
            worker.join(timeout=2)
        else:
            encoder.stdin.close()
        if worker.is_alive():
            result["error"] = "Video encoder stopped responding"
            encoder.kill()
        try:
            code = encoder.wait(timeout=5)
        except subprocess.TimeoutExpired:
            encoder.kill()
            code = encoder.wait()
        if worker.is_alive():
            worker.join()
        if code or not path.is_file() or not result["frames"]:
            result.setdefault("error", f"Video encoder did not finalize ({code})")
        if path.is_file():
            result["file"] = path.name


@contextmanager
def record_rollout(folder, info):
    """Write directly into the episode and finalize before operator review."""
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        raise RuntimeError("ffmpeg is required for evaluation video")
    streams = info["videos"] = {}
    try:
        with ExitStack() as writers:
            for role, name in VIDEO_NAMES.items():
                streams[role] = {}
                writers.enter_context(_record_view(folder / name, role, ffmpeg, streams[role]))
            yield
    finally:
        if any("file" in stream for stream in streams.values()):
            info["video_status"] = "pending"
        for role, stream in streams.items():
            if "error" in stream:
                print(f"录像 {role} 不完整：{stream['error']}", flush=True)
