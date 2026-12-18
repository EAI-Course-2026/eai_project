"""Show two or three camera feeds in one resizable window."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from io import BytesIO
from pathlib import Path
import signal
import sys
import tkinter as tk

from PIL import Image, ImageOps, ImageTk

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from eai_robot.applications.desktop.camera import CameraBusy, CameraService
from eai_robot.applications.camera_broker import owner, Unavailable
from eai_robot.config import load_config
from eai_robot.vision.capture.devices import CameraUnavailable, list_devices
from eai_robot.vision.capture.orientation import normalize_rotation


@dataclass(frozen=True)
class View:
    label: str
    name: str
    index: int
    rotation: int


def resolve_views(specs, devices) -> list[View]:
    if not isinstance(specs, list) or len(specs) not in (2, 3):
        raise ValueError("请在 [camera_preview] 配置两路或三路 views，或重复传入 --camera 名称")
    views = []
    for spec in specs:
        if not isinstance(spec, dict):
            raise ValueError("每路 views 必须是一个 TOML 表")
        device = spec.get("device")
        index = spec.get("index")
        if (device is None) == (index is None):
            raise ValueError("每路相机指定一个 device 或 index")
        if index is not None and (type(index) is not int or index < 0):
            raise ValueError("相机 index 必须是非负整数")
        matches = [entry for entry in devices
                   if (entry["name"] == device if index is None else entry["index"] == index)]
        target = device if index is None else index
        if not matches:
            raise ValueError(f"未找到相机 {target}，请用 camera_probe.py --list 核对设备")
        if len(matches) > 1:
            raise ValueError(f"设备名 {target} 有重复，请用 camera_probe.py --list 核对后指定序号")
        match = matches[0]
        if any(view.index == match["index"] for view in views):
            raise ValueError(f"相机 {match['name']}（{match['index']}）被重复选择")
        label = spec.get("label") or match["name"]
        if not isinstance(label, str):
            raise ValueError("相机 label 必须是字符串")
        views.append(View(label, match["name"], match["index"],
                          normalize_rotation(spec.get("rotation", 0))))
    return views


class CameraTile:
    def __init__(self, parent, slot: int, view: View):
        self.view = view
        self.service = CameraService()
        self.generation = 0
        self.image = None
        self.photo = None
        self.display_size = None
        self.reported = False

        self.panel = tk.Frame(parent, background="#1b222a", highlightthickness=2)
        self.panel.grid(row=0, column=slot - 1, sticky="nsew", padx=4)
        tk.Label(self.panel, text=f"{slot}  {view.label}", anchor="w",
                 font=("TkDefaultFont", 15, "bold"), fg="#f5f7f9", bg="#1b222a",
                 padx=12, pady=7).pack(fill="x")
        tk.Label(self.panel, text=f"{view.name}  ·  #{view.index}", anchor="w",
                 fg="#b7c2cc", bg="#1b222a", padx=12).pack(fill="x")
        self.canvas = tk.Canvas(self.panel, bg="#101418", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True, padx=8, pady=8)
        self.picture = self.canvas.create_image(0, 0)
        self.readout = tk.Label(self.panel, anchor="w", justify="left", wraplength=380,
                                fg="#c9d3dc", bg="#1b222a", padx=12, pady=8)
        self.readout.pack(fill="x")

    def refresh(self):
        status = self.service.snapshot()
        jpeg, generation = self.service.wait_frame(self.generation, timeout=0)
        if jpeg is not None:
            with Image.open(BytesIO(jpeg)) as image:
                self.image = image.copy()
            self.generation = generation
            if not self.reported:
                print(f"{self.view.label} · {self.view.name} (#{self.view.index}) "
                      f"{status['width']}×{status['height']} 已出图", flush=True)
                self.reported = True

        size = self.canvas.winfo_width(), self.canvas.winfo_height()
        if self.image is not None and (jpeg is not None or size != self.display_size):
            display = ImageOps.contain(self.image, size)
            self.photo = ImageTk.PhotoImage(display)
            self.canvas.itemconfigure(self.picture, image=self.photo)
            self.canvas.coords(self.picture, size[0] // 2, size[1] // 2)
            self.display_size = size

        age = status["frame_age_s"]
        error = status["error"]
        if error:
            self.readout.configure(text=error, fg="#ffaaa2")
        elif age is None:
            self.readout.configure(text="正在打开相机…", fg="#c9d3dc")
        else:
            state = "画面停滞" if age >= 1 else "实时"
            self.readout.configure(
                text=f"{state}   {status['width']}×{status['height']}   "
                     f"{status['fps']:.1f} fps   帧龄 {age * 1000:.0f} ms   "
                     f"{status['rotation']}°",
                fg="#ffd28a" if age >= 1 else "#c9d3dc",
            )


def show(views):
    window = tk.Tk()
    window.title("机械臂相机预览")
    window.geometry(f"{min(1440, window.winfo_screenwidth() - 60)}x560")
    window.minsize(660, 300)
    window.configure(background="#101418")
    grid = tk.Frame(window, background="#101418")
    grid.pack(fill="both", expand=True, padx=8, pady=8)
    grid.rowconfigure(0, weight=1)
    tiles = []
    selected = 0
    closed = False

    def select(slot):
        nonlocal selected
        selected = slot
        for index, tile in enumerate(tiles):
            tile.panel.configure(highlightbackground="#74cdd3" if index == selected else "#343f49",
                                 highlightcolor="#74cdd3")

    def rotate(_event):
        service = tiles[selected].service
        service.set_orientation(rotation=(service.snapshot()["rotation"] + 90) % 360)

    def close(_event=None):
        nonlocal closed
        if not closed:
            closed = True
            window.quit()

    def refresh():
        if not closed:
            for tile in tiles:
                tile.refresh()
            window.after(40, refresh)

    exit_signal = False

    def interrupt(_signum, _frame):
        nonlocal exit_signal
        exit_signal = True
        close()

    old_signal = signal.signal(signal.SIGINT, interrupt)
    try:
        for slot, view in enumerate(views):
            grid.columnconfigure(slot, weight=1, uniform="camera")
            tile = CameraTile(grid, slot + 1, view)
            tiles.append(tile)
            tile.service.start(index=view.index, rotation=view.rotation)
            window.bind(str(slot + 1), lambda _event, slot=slot: select(slot))
            tile.canvas.bind("<Button-1>", lambda _event, slot=slot: select(slot))
        select(0)
        keys = "/".join(str(slot) for slot in range(1, len(tiles) + 1))
        tk.Label(window, text=f"{keys} 或点击画面选中相机    R  顺时针转 90°    Esc  退出",
                 fg="#b7c2cc", bg="#101418", pady=7).pack(fill="x")
        window.bind("<r>", rotate)
        window.bind("<R>", rotate)
        window.bind("<Escape>", close)
        window.protocol("WM_DELETE_WINDOW", close)
        window.after(0, refresh)
        if not closed:
            window.mainloop()
    finally:
        signal.signal(signal.SIGINT, old_signal)
        window.destroy()
        for tile in tiles:
            try:
                tile.service.stop()
            except CameraBusy as exc:
                print(f"{tile.view.label}：{exc}", file=sys.stderr)
    return 130 if exit_signal else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", action="append", metavar="LABEL=NAME",
                        help="相机名称或 LABEL=NAME。可用 #N 明确指定序号。重复两次或三次")
    args = parser.parse_args()
    try:
        if args.camera:
            specs = []
            for raw in args.camera:
                label, separator, target = raw.partition("=")
                if not separator:
                    label, target = "", label
                device = {"index": int(target[1:])} if target.startswith("#") else {"device": target}
                specs.append({"label": label, **device})
        else:
            specs = load_config().get("camera_preview", {}).get("views")
        with owner():
            return show(resolve_views(specs, list_devices()))
    except (CameraUnavailable, Unavailable, OSError, ValueError, tk.TclError) as exc:
        print(f"无法预览相机：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
