"""B 臂夹爪净开口采集。只读串口，手动开合，单位 mm。"""
import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from scripts.calibration import phone_tcp as ph
from scripts.calibration.calibrate_pair import single_keys

BASE = ph.ROOT / "local_artifacts/experiments/gripper-gap-B"
# Physical suggestions only. Never send them to the arm.
PLAN = [("张开", n) for n in (12, 16, 20, 24, 28, 32, 36, 40)] + [
    ("合拢", n) for n in (32, 24, 20, 16)]
GEOMETRY = dict(block_mm=[20,20,20], parallel_tip_distance_approx_mm=16,
                fixed_steps_mm=[10,10,20,20], step_drop_mm=2,
                assumed_bottom_clearance_mm=4, station_from_tip_mm=6,
                optional_entry_span_mm=[0,16])


def parse(line):
    fields = line.replace("，"," ").replace(","," ").split()
    if len(fields) not in (1,2):
        raise ValueError
    gap, *extra = map(float,fields)
    if not all(math.isfinite(v) and v >= 0 for v in [gap,*extra]):
        raise ValueError
    if extra and extra[0] > gap:
        raise ValueError
    return gap, extra[0] if extra else None


def export(folder, rows):
    ph.save(folder/"marks.json", rows)
    columns = ["direction","suggested_mm","raw","gap_mm","entry_min_mm","spread","time"]
    with (folder/"gaps.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    result = {}
    for direction in ("张开","合拢"):
        points = sorted((r["gap_mm"],r["raw"]) for r in rows if r["direction"]==direction and not r.get("skipped"))
        dx = [b[1]-a[1] for a,b in zip(points,points[1:])]
        valid = (len(points)>=3 and len({g for g,_ in points})==len(points)
                 and (all(d>0 for d in dx) or all(d<0 for d in dx)))
        result[direction] = dict(gap_raw=points, strictly_monotone=valid)
        if valid:
            import numpy as np
            result[direction]["interpolated_raw_at_station"] = {
                str(n):float(np.interp(n,*zip(*points))) for n in (20,26,30,32,36)
                if points[0][0]<=n<=points[-1][0]}
        elif len(points)>=3:
            print(direction, "有重复或非单调点，保留原数据，未插值")
    ph.save(folder/"lookup.json",result)


def capture(bus, folder, rows):
    print("从固定尖端往里 6 mm，在同一截面量两指内侧净距。单位毫米。")
    print("手动摆到附近即可。空格采样，u 撤销，s 跳过，q 保存退出。")
    while True:
        i = len(rows)
        if i==len(PLAN):
            print("已完成，q 退出，u 重测末条")
        else:
            direction, suggested = PLAN[i]
            print(f"[{i+1}/{len(PLAN)}] {direction}到约 {suggested} mm，量好后按空格")
        with single_keys() as key:
            while True:
                if i<len(PLAN):
                    raw = bus.read("Present_Position","gripper",normalize=False,num_retry=0)
                    print("\r夹爪 raw", raw, "    ",end="",flush=True)
                k = key(.15 if i<len(PLAN) else None)
                if k in ("q","u","\x1b") or (i<len(PLAN) and k in (" ","s")):
                    break
        print()
        if k in ("q","\x1b"):
            return
        if k=="u":
            if rows:
                rows.pop()
                export(folder,rows)
            continue
        if k=="s":
            rows.append(dict(direction=direction,suggested_mm=suggested,skipped=True))
            export(folder,rows)
            continue
        print("保持不动约 1 秒…",flush=True)
        data = ph.sample(bus)
        raw = data["raw"]["gripper"]
        spread = data["stats"]["gripper"]["spread"]
        print(f"已采样 raw {raw:g}，峰峰值 {spread:g}，可以松手。")
        while True:
            line = input("实际净距 mm（可选第二个数为入口最窄净距），空回车重测，q 退出 > ").strip()
            if line.lower()=="q":
                return
            if not line:
                break
            try:
                gap, entry = parse(line)
            except ValueError:
                print("输入一个非负数，例如 25.5；若输入两个数，第二个不能大于第一个。")
                continue
            rows.append(dict(direction=direction,suggested_mm=suggested,gap_mm=gap,
                             entry_min_mm=entry,raw=raw,spread=spread,time=data["time"],sample=data))
            export(folder,rows)
            print("已存",direction,raw,"→",gap,"mm")
            break


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--new",action="store_true",help="保留旧记录并另开一轮")
    parser.add_argument("--report",action="store_true",help="离线重算上一轮，不连接设备")
    args = parser.parse_args()
    sessions = sorted(BASE.glob("*/marks.json"))
    if args.report:
        if not sessions:
            parser.error("还没有记录")
        folder = sessions[-1].parent
        export(folder,json.loads(sessions[-1].read_text()))
        print(folder,(folder/"lookup.json").read_text())
        return
    if not sys.stdin.isatty():
        parser.error("请在交互终端运行")
    settings = ph.load_config()["arms"]["arm_02"]
    sha = ph.digest(ph.ROOT/settings["calibration"])
    folder = sessions[-1].parent if sessions and not args.new else BASE/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    print(folder)
    rows = []
    if folder.exists():
        meta = json.loads((folder/"meta.json").read_text())
        if meta["sha256"]!=sha or meta["geometry"]!=GEOMETRY:
            parser.error("测量基准有变化，用 --new 新建")
        rows = json.loads((folder/"marks.json").read_text())
        if len(rows)==len(PLAN):
            print("上一轮已完成。查看用 --report，另开一轮用 --new")
            return
    with ph.connect(settings) as bus:
        initial = ph.sample(bus)
        print("B 臂六轴零扭矩，托稳后手动摆放。")
        if not folder.exists():
            folder.mkdir(parents=True)
            ph.save(folder/"meta.json",dict(arm="arm_02",sha256=sha,geometry=GEOMETRY,initial=initial))
            export(folder,rows)
        try:
            capture(bus,folder,rows)
        finally:
            print("退出扭矩",[bus.read("Torque_Enable",n,normalize=False,num_retry=0) for n in ph.JOINTS])


if __name__=="__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError, ValueError, OSError, RuntimeError) as e:
        sys.exit(f"采集结束，已保存的记录保留。{e}")
