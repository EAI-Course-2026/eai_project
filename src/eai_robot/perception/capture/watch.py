"""Best-effort local display tap. No device opens, control calls or frame queue."""
import fcntl
import mmap
from pathlib import Path
import struct
import threading
import time
import uuid
import zlib

from eai_robot.config import ROOT

CACHE = ROOT / "local_artifacts/tmp/camera-watch"
ROLES = ("top", "wrist")
# Monotonic publication time, applied clockwise rotation, JPEG length and checksum.
HEADER = struct.Struct("!dHII")
SIZE = 1024 * 1024
MAX_AGE = .65


class Slot:
    """One fixed, memory-mapped slot. Readers never block the writer."""
    def __init__(self, path):
        self.path = path
        self.file = path.open("x+b")
        self.file.truncate(SIZE)
        self.buffer = mmap.mmap(self.file.fileno(), SIZE)

    def put(self, jpeg, stamp, angle):
        if len(jpeg) > SIZE - HEADER.size:
            return
        try:
            fcntl.flock(self.file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return
        try:
            self.buffer[HEADER.size:HEADER.size+len(jpeg)] = jpeg
            self.buffer[:HEADER.size] = HEADER.pack(stamp, angle, len(jpeg), zlib.crc32(jpeg))
        finally:
            fcntl.flock(self.file, fcntl.LOCK_UN)

    def close(self):
        self.buffer.close()
        self.file.close()
        self.path.unlink(missing_ok=True)


def latest(path, after=0):
    """Drop missing, stale, changing or damaged frames."""
    try:
        with path.open("rb") as stream:
            fcntl.flock(stream, fcntl.LOCK_SH | fcntl.LOCK_NB)
            stamp, angle, length, checksum = HEADER.unpack(stream.read(HEADER.size))
            if (not 0 < length <= SIZE - HEADER.size or not stamp > after
                    or not 0 <= time.monotonic()-stamp <= MAX_AGE):
                return None
            jpeg = stream.read(length)
        if len(jpeg) == length and zlib.crc32(jpeg) == checksum:
            return jpeg, stamp, angle
    except (OSError, struct.error):
        pass
    return None


def policy_frame(camera, rotation):
    """Borrow only references to an already processed LeRobot image. Never consume its event."""
    if not camera.frame_lock.acquire(blocking=False):
        return None
    try:
        image, stamp = camera.latest_frame, camera.latest_timestamp
    finally:
        camera.frame_lock.release()
    if image is None or stamp is None:
        return None
    age = time.perf_counter()-stamp
    if not 0 <= age <= MAX_AGE:
        return None
    import cv2
    mode = getattr(camera, "color_mode", "rgb")
    if str(getattr(mode, "value", mode)).lower() == "rgb":
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
    if ok:
        return encoded.tobytes(), stamp, rotation % 360
    return None


def start(source, readers, directory=CACHE):
    """Return a stop event immediately. All I/O and encoding run off the owner thread."""
    stop = threading.Event()

    def publish():
        slots = {}
        run = uuid.uuid4().hex
        try:
            while not stop.is_set():
                try:
                    active = 0 <= time.time()-(directory/f"watching-{source}").stat().st_mtime < 2
                except OSError:
                    active = False
                if not active:
                    for role in list(slots):
                        try:
                            slots.pop(role).close()
                        except OSError:
                            pass
                    stop.wait(.4)
                    continue
                for role, read in readers.items():
                    try:
                        frame = read()
                        if frame is None or stop.is_set():
                            continue
                        if role not in slots:
                            slots[role] = Slot(directory / f"{source}-{run}-{role}.slot")
                        slots[role].put(*frame)
                    except Exception:
                        # A display failure must never propagate to the controller.
                        continue
                stop.wait(1/15)
        finally:
            for slot in slots.values():
                try:
                    slot.close()
                except OSError:
                    pass

    if readers:
        try:
            threading.Thread(target=publish, name="camera-display-tap", daemon=True).start()
        except RuntimeError:
            stop.set()
    return stop


def watch_policy(cameras, configs):
    readers = {}
    for role in ROLES:
        if role in cameras:
            camera = cameras[role]
            angle = configs[role].get("rotation") or 0
            readers[role] = lambda c=camera, a=angle: policy_frame(c, a)
    return start("policy", readers)


def watch_broker(cameras, views):
    def read(role):
        frame = cameras[role].latest_frame()
        if frame:
            return frame[0], frame[2], views[role]["rotation"]
        return None
    return start("broker", {role: lambda r=role: read(r) for role in cameras})
