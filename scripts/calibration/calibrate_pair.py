"""Read-only B then A range capture. All motor access is on the calling thread."""
import argparse
from contextlib import contextmanager
from datetime import datetime
import hashlib
import json
from pathlib import Path
import statistics as stats
import subprocess
import sys
import time

from eai_robot.skills.collection.demos import single_keys
from eai_robot.calibration.servo.results import JOINTS, load
from eai_robot.config import ROOT, load_config
from eai_robot.policies.execution.runner import PortLease

BASE = ROOT / "local_artifacts/experiments/arm-ranges"
LABELS = ("底座旋转", "肩抬", "肘弯曲", "腕俯仰", "腕旋转", "夹爪")
ARMS = {"B": "arm_02", "A": "arm_01"}


def save(path, data):
    tmp = path.with_suffix(".pending")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n")
    tmp.replace(path)


@contextmanager
def connect(settings):
    from lerobot_robot_scs215.bus import SCS215MotorsBus

    port = settings["port"]
    lease = PortLease(port)
    lease.acquire()
    try:
        for device in {port, port.replace("/cu.", "/tty.")}:
            if not Path(device).is_char_device():
                raise RuntimeError(f"未找到串口 {device}")
            check = subprocess.run(["lsof", "-t", "--", device], capture_output=True)
            if check.returncode != 1 or check.stderr or check.stdout:
                raise RuntimeError(f"串口占用或无法确认 {device}")
        bus = SCS215MotorsBus(port, baudrate=settings.get("baudrate", 1_000_000))
        bus.connect(validate_calibration=False)
        try:
            yield bus
        finally:
            bus.disconnect(disable_torque=False)
    finally:
        lease.release()


def summary(values):
    return dict(n=len(values), minimum=min(values), maximum=max(values),
                median=stats.median(values), std=round(stats.pstdev(values), 3),
                spread=max(values)-min(values))


def report(old, limits, marks, jumps):
    candidate, details = {}, {}
    for j, name in enumerate(JOINTS):
        rows = marks[j*6:j*6+6]
        first, second = ([r["median"] for r in group] for group in (rows[::2], rows[1::2]))
        lo, hi = sorted((stats.median(first), stats.median(second)))
        warnings = []
        if max(first) >= min(second) and max(second) >= min(first):
            warnings.append("两端重复测量重叠")
        if hi-lo < 20:
            warnings.append("跨度不足 20 格")
        if jumps[name]:
            warnings.append("轨迹有大跳变，核对是否跨界")
        if lo < limits[name][0] or hi > limits[name][1]:
            warnings.append("超出 EEPROM 窗口")
        c = old[name]
        details[name] = dict(first=summary(first), second=summary(second), measured=[lo, hi],
                             previous=[c.range_min, c.range_max], delta=[lo-c.range_min, hi-c.range_max],
                             jumps=jumps[name], warnings=warnings)
        if not warnings:
            candidate[name] = dict(vars(c), range_min=int(lo), range_max=int(hi))
    return details, candidate


def capture(label, settings, folder, bus, read_key, baseline):
    path = ROOT / settings["calibration"]
    old = load(path)
    folder.mkdir(parents=True)
    (folder / "original.json").write_bytes(path.read_bytes())
    zero = path.with_suffix(".zero.json")
    if zero.exists():
        (folder / "original.zero.json").write_bytes(zero.read_bytes())
    save(folder / "meta.json", dict(arm=label, asset=ARMS[label], time=datetime.now().astimezone().isoformat(),
         joints=JOINTS, eeprom=bus.hardware_limits, sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
         period_s=.05, baseline_only=baseline, direction="inherited", writes=0))
    print(f"\n{label} 臂  {folder}", flush=True)
    marks, window, noise = [], [], [[] for _ in JOINTS]
    jumps = {name: [] for name in JOINTS}
    previous = None
    start = due = diag_due = time.monotonic()
    tick = 0
    with (folder / "trace.jsonl").open("x", buffering=1) as stream:
        def log(**row):
            stream.write(json.dumps(dict(tick=tick, t=time.monotonic()-start, **row))+"\n")

        def read(reg, name):
            return bus.read(reg, name, normalize=False, num_retry=0)

        print("保持静止，采集约 5 秒基线。q 退出。", flush=True)
        while len(marks) < 36:
            time.sleep(max(0, due-time.monotonic()))
            now = time.monotonic()
            due = max(due+.05, now+.001)
            if now >= diag_due:
                diag = {n: dict(torque=read("Torque_Enable", n), status=read("Status", n),
                        voltage_v=read("Present_Voltage", n)/10, temperature_c=read("Present_Temperature", n),
                        load=read("Present_Load", n)) for n in JOINTS}
                log(event="diagnostics", motors=diag)
                if any(d["torque"] for d in diag.values()):
                    raise RuntimeError("检测到带扭矩关节，请勿手动扳动。未改变扭矩。")
                if any(d["status"] for d in diag.values()):
                    print("\n舵机报警", diag)
                diag_due = now+1
            raw, times = [], []
            for n in JOINTS:
                raw.append(read("Present_Position", n))
                times.append(time.monotonic()-start)
            j, k = divmod(len(marks), 6)
            name = JOINTS[j]
            if previous:
                for n, a, b in zip(JOINTS, previous, raw):
                    if abs(b-a) > 512:
                        jumps[n].append([tick, a, b])
            previous = raw
            log(event="sample", raw=raw, read_s=times, stage="baseline" if tick < 100 else name,
                mark_index=len(marks), holding=bool(window))
            key = read_key(0)
            if key in ("q", "\x1b"):
                raise KeyboardInterrupt
            tick += 1
            if tick <= 100:
                for arr, value in zip(noise, raw):
                    arr.append(value)
                if tick == 100:
                    save(folder / "baseline.json", {n: summary(v) for n,v in zip(JOINTS, noise)})
                    print("基线 min–max", " ".join(f"{min(v)}–{max(v)}" for v in noise))
                    if baseline:
                        return
                    print("逐轴慢移，任选一端开始，再到另一端，交替三轮。空格标记并保持到提示。u 撤销，q 退出。")
                continue
            if key == "u":
                if window:
                    window.clear()
                elif marks:
                    marks.pop()
                    save(folder / "marks.json", marks)
                log(event="undo", remaining=len(marks))
                continue
            if key == " " and not window:
                log(event="mark_start", joint=name, index=len(marks))
                window.append(raw[j])
            elif window:
                window.append(raw[j])
            side = ("第一端", "另一端")[k%2]
            mode = f"保持 {len(window)}/15" if window else "空格记录"
            print(f"\r\033[K{label} {j+1}/6 {LABELS[j]}  第{k//2+1}轮 {side}  raw {raw[j]:4}  "
                  f"旧 {old[name].range_min}–{old[name].range_max}  {mode}", end="", flush=True)
            if len(window) == 15:
                mark = dict(joint=name, side=k%2, round=k//2+1, tick=tick-1, **summary(window))
                marks.append(mark)
                save(folder / "marks.json", marks)
                log(event="mark", **{a:b for a,b in mark.items() if a!="tick"})
                print(f"  已记 {mark['median']}，波动 {mark['spread']} 格")
                window.clear()
    details, candidate = report(old, bus.hardware_limits, marks, jumps)
    save(folder / "report.json", details)
    for n, d in details.items():
        print(n, d["previous"], "→", d["measured"], *d["warnings"])
    if len(candidate) == 6:
        save(folder / "candidate.json", candidate)
        print("已另存六轴候选，方向沿用旧值。")
    else:
        print("有待核对轴，全部测量见 report.json。未生成可直接加载的整臂文件。")


def main():
    parser = argparse.ArgumentParser(description="零扭矩手动标定，默认 B → A，旧标定不变")
    parser.add_argument("--arm", choices=["B", "A", "both"], default="both")
    parser.add_argument("--baseline", action="store_true", help="只读采集静止基线，不登记端点")
    args = parser.parse_args()
    if not args.baseline and not sys.stdin.isatty():
        parser.error("请从交互终端启动")
    session = BASE / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    arms = load_config()["arms"]
    for label in (ARMS if args.arm=="both" else [args.arm]):
        if not args.baseline:
            input(f"托稳 {label} 臂，准备静止采样。按回车连接，确认零扭矩后再移动。")
        with connect(arms[ARMS[label]]) as bus:
            if args.baseline:
                capture(label, arms[ARMS[label]], session/label, bus, lambda _: None, True)
            else:
                with single_keys() as key:
                    capture(label, arms[ARMS[label]], session/label, bus, key, False)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n已停止，保留已采数据。")
        sys.exit(130)
    except (OSError, RuntimeError, ValueError, EOFError) as exc:
        sys.exit(f"采集停止，原标定不变。请确认已退出遥操及其他串口程序。{exc}")
