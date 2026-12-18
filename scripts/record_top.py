"""Record top JPEGs from the running camera broker without opening hardware."""
import argparse
import fcntl
import shutil
import signal
import subprocess
import time
from datetime import datetime
from pathlib import Path

from eai_robot.applications.camera_broker import Observer, Unavailable

ROOT = Path(__file__).resolve().parents[1] / "outputs/top-recordings"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["start", "stop", "status"], default="start", nargs="?")
    parser.add_argument("--minutes", type=int, default=60)
    args = parser.parse_args()
    ROOT.mkdir(parents=True, exist_ok=True)
    lock = (ROOT / "recorder.lock").open("a+")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.seek(0)
        name = lock.read().strip()
        if not name or not name.replace("-", "").isdigit():
            raise SystemExit("Starting, retry shortly")
        directory = ROOT / name
        print("Recording", directory, flush=True)
        video = directory / "top.mp4"
        if video.exists():
            print(f"{video.stat().st_size / 2**20:.1f} MiB")
        if args.action == "stop":
            (directory / "STOP").touch()
            for _ in range(100):
                time.sleep(.05)
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    continue
                print("Stopped", video)
                break
            else:
                raise SystemExit("Stop requested, check status again")
        return
    if args.action != "start":
        print("Idle")
        return
    if args.minutes < 1:
        parser.error("minutes must be positive")
    observer = Observer()
    try:
        frame, meta = observer.read("top", timeout=1)
    except Unavailable as exc:
        raise SystemExit(f"Top camera unavailable: {exc}") from exc
    directory = ROOT / datetime.now().strftime("%Y%m%d-%H%M%S")
    directory.mkdir()
    lock.seek(0)
    lock.truncate()
    lock.write(directory.name)
    lock.flush()
    print("Recording", directory, flush=True)
    stop = directory / "STOP"
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.touch())
    fps = 12
    proc = subprocess.Popen([
        "ffmpeg", "-loglevel", "error", "-f", "mjpeg", "-framerate", str(fps),
        "-i", "pipe:0", "-an", "-c:v", "libx264", "-preset", "veryfast",
        "-threads", "2", "-crf", "17", "-pix_fmt", "yuv420p", "-g", str(fps * 2),
        "-movflags", "+frag_keyframe+empty_moov+default_base_moof", "top.mp4"
    ], cwd=directory, stdin=subprocess.PIPE, start_new_session=True)
    start = time.monotonic()
    source = meta["run"]
    i = 0
    try:
        with (directory / "frames.csv").open("w") as log:
            print("frame,seq,captured_at,rotation", file=log)
            while not stop.exists() and i < args.minutes * 60 * fps:
                if i % fps == 0:
                    log.flush()
                    if shutil.disk_usage(directory).free < 2**31:
                        break
                proc.stdin.write(frame)
                print(i, meta["seq"], meta["captured_at"], meta["rotation"], sep=",", file=log)
                i += 1
                time.sleep(max(0, start + i / fps - time.monotonic()))
                if time.monotonic() - start > i / fps + .08:
                    continue
                try:
                    new, info = observer.read("top", timeout=.15)
                except Unavailable:
                    if time.monotonic() - meta["monotonic"] > 2:
                        print("Top feed lost")
                        break
                else:
                    if info["run"] != source:
                        break
                    frame, meta = new, info
    finally:
        proc.stdin.close()
        if proc.wait():
            raise SystemExit("Encoding failed")
        print("Saved", directory / "top.mp4")


if __name__ == "__main__":
    main()
