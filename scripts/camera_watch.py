"""Watch existing top/wrist feeds. Never start a device or take over the arm."""
import argparse
from io import BytesIO
import json
from pathlib import Path
import sys
import time

from PIL import Image, ImageOps

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from eai_robot.applications import camera_broker
from eai_robot.config import load_config
from eai_robot.vision.capture.watch import CACHE, MAX_AGE, ROLES, latest


class Feeds:
    def __init__(self, source="auto", directory=CACHE, broker=camera_broker.DIRECTORY):
        self.source = source
        self.directory = directory
        self.observer = camera_broker.Observer(broker)
        self.last_request = self.last_signal = -1
        self.last = dict.fromkeys(ROLES, 0)
        self.angles = load_config().get("camera_broker", {})
        self.label = "等待画面"
        self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)

    def poll(self):
        now = time.monotonic()
        if now - self.last_signal >= .5:
            for source in (("broker", "policy") if self.source == "auto" else (self.source,)):
                (self.directory / f"watching-{source}").touch()
            self.last_signal = now
        frames = {}
        for source in ("policy", "broker"):
            if self.source not in ("auto", source):
                continue
            groups = {}
            for path in self.directory.glob(f"{source}-*.slot"):
                role = path.stem.rsplit("-", 1)[-1]
                if role not in ROLES:
                    continue
                frame = latest(path)
                if frame:
                    groups.setdefault(path.stem.rsplit("-", 1)[0], {})[role] = frame
            if groups:
                # Keep both views on one producer even if another process is also alive.
                frames = max(groups.values(), key=lambda pair: max(item[1] for item in pair.values()))
                self.label = "Policy" if source == "policy" else "Agent Broker"
                break
        if not frames and self.source != "policy":
            frames = self.legacy(now)
        if not frames and now-max(self.last.values()) > MAX_AGE:
            self.label = "等待画面"
        result = {}
        for role, (jpeg, stamp, angle) in frames.items():
            if stamp <= self.last[role]:
                continue
            try:
                with Image.open(BytesIO(jpeg)) as image:
                    display = self.angles.get(role+"_rotation", angle)
                    image = image.convert("RGB").rotate(angle-display, expand=True)
            except (OSError, ValueError):
                continue
            self.last[role] = stamp
            result[role] = image, stamp, display
        return result

    def legacy(self, now):
        """Older running brokers publish on request. Never call a motion endpoint."""
        result = {}
        try:
            state = camera_broker.status(self.observer.directory)
            if state.get("display_tap"):
                return result
            if not state["continuous"] and now-self.last_request >= .12:
                for role in ROLES:
                    (self.observer.directory/f"{role}.request").touch()
                self.last_request = now
            for role in ROLES:
                try:
                    jpeg, meta = self.observer.read(role, timeout=0, request=False)
                except camera_broker.Unavailable:
                    continue
                result[role] = jpeg, meta["monotonic"], meta["rotation"]
            self.label = "Agent Broker"
        except (camera_broker.Unavailable, OSError, KeyError):
            pass
        return result


def show(feeds, seconds):
    import tkinter as tk
    from PIL import ImageTk
    window = tk.Tk()
    window.title("SO-101  ·  双路旁观")
    window.geometry(f"{min(1360, window.winfo_screenwidth()-60)}x570")
    window.minsize(600, 300)
    window.configure(bg="#10151b")
    window.grid_rowconfigure(1, weight=1)
    panels, labels, images, sizes, counts = {}, {}, {}, {}, dict.fromkeys(ROLES, 0)
    rates = dict(counts)
    start = sampled = time.monotonic()
    for i, role in enumerate(ROLES):
        window.grid_columnconfigure(i, weight=1, uniform="camera")
        tk.Label(window, text=("顶视   TOP" if role == "top" else "腕部   WRIST"),
                 bg="#10151b", fg="#eff4f9", font=("TkDefaultFont", 15, "bold"),
                 anchor="w").grid(row=0, column=i, sticky="ew", padx=16, pady=12)
        panels[role] = tk.Label(window, bg="#080c10", fg="#a6bac8", text="等待画面", width=1, height=1)
        panels[role].grid(row=1, column=i, sticky="nsew", padx=8)
        labels[role] = tk.Label(window, bg="#10151b", fg="#9ee6d3", anchor="w")
        labels[role].grid(row=2, column=i, sticky="ew", padx=16, pady=12)

    def refresh():
        nonlocal sampled
        now = time.monotonic()
        if seconds and now-start >= seconds:
            window.destroy()
            return
        fresh = feeds.poll()
        images.update(fresh)
        for role in fresh:
            counts[role] += 1
        if now-sampled >= 1:
            for role in ROLES:
                rates[role] = counts[role]/(now-sampled)
                counts[role] = 0
            sampled = now
        for role, panel in panels.items():
            age = time.monotonic()-feeds.last[role]
            if role not in images or age > MAX_AGE:
                panel.configure(image="", text="等待画面")
                panel.photo = None
                labels[role].configure(text="无新帧 · 自动重连中", fg="#ffcd91")
                continue
            frame, _, angle = images[role]
            size = panel.winfo_width(), panel.winfo_height()
            if min(size) > 8 and (role in fresh or sizes.get(role) != size):
                picture = ImageOps.contain(frame, size, Image.Resampling.BILINEAR)
                panel.photo = ImageTk.PhotoImage(picture)
                panel.configure(image=panel.photo, text="")
                sizes[role] = size
            labels[role].configure(text=f"{feeds.label}   ·   {rates[role]:.1f} fps   ·   "
                                   f"{age*1000:.0f} ms   ·   {angle}°", fg="#9ee6d3")
        window.after(33, refresh)

    window.bind("<Escape>", lambda _: window.destroy())
    window.bind("q", lambda _: window.destroy())
    window.after(0, refresh)
    window.mainloop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", choices=("auto", "broker", "policy"), default="auto")
    parser.add_argument("--check", action="store_true", help="Count decoded frames without opening a window")
    parser.add_argument("--seconds", type=float, default=0, help="Optional viewing duration")
    args = parser.parse_args()
    feeds = Feeds(args.source)
    if not args.check:
        show(feeds, args.seconds)
        return 0
    counts = dict.fromkeys(ROLES, 0)
    deadline = time.monotonic() + (args.seconds or 3)
    while time.monotonic() < deadline:
        for role in feeds.poll():
            counts[role] += 1
        time.sleep(.03)
    print(json.dumps(dict(source=feeds.label, decoded=counts), ensure_ascii=False))
    return 0 if min(counts.values()) >= 2 else 1


if __name__ == "__main__":
    raise SystemExit(main())
