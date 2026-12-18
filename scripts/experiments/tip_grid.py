"""B fixed fingertip, manual pivot and independent cutting-mat grid. No writes to motors."""
import argparse
from datetime import datetime
from itertools import combinations
import json
from pathlib import Path
import shutil
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from scripts.calibration import phone_tcp as phone
from eai_robot.skills.collection.demos import single_keys

BASE = phone.DEFAULT.parent / "fixed-tip-B"
FIT = phone.DEFAULT / "fits/20261217-231035-967198"
GRID = "ABCDFGHI"
PLAN = "E"*10 + GRID + "EEE"
POSES = [
    "自然斜向下，固定尖角最低", "更接近竖直", "更接近水平",
    "回到中间倾角，沿工具轴滚转约 +25°", "保持这个滚转，稍立起",
    "保持这个滚转，稍放平", "从初始朝向反向滚转约 25°",
    "保持反向滚转，稍立起", "保持反向滚转，稍放平", "换一个斜向下的角度和滚转组合",
]
XY = {n: (i%3-1, 1-i//3) for i,n in enumerate("ABCDEFGHI")}


def read(path):
    return json.loads(path.read_text())


def prompt(i, cells):
    if i < 10:
        return f"E 拟合 {i+1}/10  " + POSES[i]
    if i >= 18:
        return "E 独立复测  " + ("自然斜向下", "稍立起并略滚转", "稍放平并反向滚转")[i-18]
    n = PLAN[i]
    x, y = XY[n]
    return f"{n} 相对 E " + ("左" if x<0 else "右" if x else "") + (
        f"{cells}格 " if x else "") + ("远" if y>0 else "近" if y else "") + (
        f"{cells}格" if y else "") + "  保持相近的自然倾角"


def analyse(poses, step):
    fit = phone.pivot(poses[:10], poses[18:])
    out = dict(fixed_corner=fit, units="mm", frame="gripper_frame_link")
    if len(poses) != len(PLAN):
        return out
    points = np.array([phone.point(t, fit["offset_mm"]) for t in poses])
    grid = dict(zip(GRID, points[10:18]))
    grid["E"] = points[18:].mean(axis=0)
    pairs = {}
    for a,b in combinations(XY,2):
        expected = float(np.linalg.norm(np.subtract(XY[a],XY[b]))*step)
        actual = float(np.linalg.norm(grid[a]-grid[b]))
        pairs[a+b] = dict(expected=expected, actual=actual, error=actual-expected)
    xyz = np.array([grid[n] for n in XY])
    centered = xyz-xyz.mean(axis=0)
    _, _, vh = np.linalg.svd(centered)
    normal = vh[-1]
    if normal[2]<0:
        normal = -normal
    out.update(grid_base_mm={n:v.tolist() for n,v in grid.items()}, pairs=pairs,
               distance_mm=phone.errors([v["error"] for v in pairs.values()]),
               plane_mm=phone.errors(centered@normal), plane_order="ABCDEFGHI",
               normal_base=normal.tolist(), z_span_mm=float(np.ptp(xyz[:,2])))
    return out


def evaluate(folder, rows):
    if len(rows)<10:
        print("还需",10-len(rows),"次 E 点采集")
        return
    path = folder/"arm.json"
    mapper = phone.SO101JointMapper(phone.load(path),**phone.load_sidecar(path))
    poses = [phone.FK.forward_kinematics(phone.angles(mapper,r["raw"])) for r in rows]
    try:
        result = analyse(poses,read(folder/"meta.json")["cells"]*5)
    except ValueError as exc:
        print(exc, "可用 u 撤销，或 --new 重新采集。")
        return False
    result["count"] = len(rows)
    phone.save(folder/"report.json",result)
    tip = result["fixed_corner"]
    print("固定尖角偏移 mm",np.round(tip["offset_mm"],2),"条件数",round(tip["condition"],1))
    for name,err in [("拟合",tip["train_mm"]),("复测",tip["validation_mm"]),
                     ("距离",result.get("distance_mm")),("平面",result.get("plane_mm"))]:
        if err:
            print(f"{name} RMS {err['rms']:.2f} mm  最大 {err['max_abs']:.2f} mm")
    return True


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--new",action="store_true",help="新建一轮，保留旧数据")
    parser.add_argument("--cells",type=int,choices=(5,10),help="相邻点间格数，新建默认 10")
    parser.add_argument("--fit",type=Path,default=FIT,help="新建时使用的五轴候选目录")
    parser.add_argument("--report",type=Path,help="离线复算指定采集目录")
    parser.add_argument("--check",action="store_true",help="仅检查 B 臂静态读数")
    args = parser.parse_args()
    if args.report:
        return evaluate(args.report,read(args.report/"marks.json"))
    settings = phone.load_config()["arms"]["arm_02"]
    if args.check:
        with phone.connect(settings) as bus:
            sample = phone.sample(bus)
            print(sample["raw"],sample["diagnostics"])
            BASE.mkdir(parents=True,exist_ok=True)
            phone.save(BASE/("check-"+datetime.now().strftime("%Y%m%d-%H%M%S")+".json"),sample)
        return
    if not sys.stdin.isatty():
        parser.error("请在终端运行")
    sessions = sorted(BASE.glob("*/marks.json"))
    folder = sessions[-1].parent if sessions and not args.new else None
    rows = read(folder/"marks.json") if folder else []
    if "".join(r["point"] for r in rows)!=PLAN[:len(rows)]:
        parser.error("点序不符，请检查 marks.json")
    if len(rows)==len(PLAN):
        print("已完成",folder,"另开一轮用 --new")
        return evaluate(folder,rows)
    model = folder or args.fit
    meta = read(model/("meta.json" if folder else "report.json"))
    if (meta["arm"]!="B" or meta["calibration_sha256"]!=phone.digest(model/"arm.json")
            or meta["calibration_sha256"]!=phone.digest(phone.ROOT/settings["calibration"])
            or meta["urdf_sha256"]!=phone.digest(phone.URDF)):
        parser.error("请核对 B 臂限位与 URDF 版本")
    cells = meta["cells"] if folder else args.cells or 10
    if args.cells and cells!=args.cells:
        parser.error("更换格距请加 --new")
    print("B 固定夹指尖角  远侧 ABC / 中排 DEF / 近侧 GHI，间距",cells,"小格")
    print("托稳机械臂。确认零扭矩后手动移动。空格记录，u 撤销，f 复算，q 保存退出。")
    with phone.connect(settings) as bus:
        try:
            initial = phone.sample(bus)
            if folder is None:
                folder = BASE/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
                folder.mkdir(parents=True)
                for name in ("arm.json","arm.zero.json"):
                    shutil.copyfile(model/name,folder/name)
                phone.save(folder/"meta.json",dict(arm="B",cells=cells,grid_mm=5,plan=PLAN,
                           source=str(model),initial=initial,urdf_sha256=meta["urdf_sha256"],
                           calibration_sha256=meta["calibration_sha256"],eeprom=bus.hardware_limits))
                phone.save(folder/"marks.json",[])
            print("六轴零扭矩。保持垫和底座不动，续采须沿用同一 E 点。",folder)
            with single_keys() as key:
                while True:
                    i = len(rows)
                    if i==len(PLAN):
                        evaluate(folder,rows)
                        print("完成，q 退出，u 重测最后一次。")
                    else:
                        print(f"[{i+1}/21] {prompt(i,cells)}",flush=True)
                    k = key()
                    if k in ("q","\x1b"):
                        return
                    if k=="f":
                        evaluate(folder,rows)
                    elif k=="u" and rows:
                        rows.pop()
                        phone.save(folder/"marks.json",rows)
                        (folder/"report.json").unlink(missing_ok=True)
                    elif k==" " and i<len(PLAN):
                        print("保持约 1 秒…",flush=True)
                        row = dict(point=PLAN[i],stage="pivot" if i<10 else "grid" if i<18 else "validation",
                                   **phone.sample(bus))
                        rows.append(row)
                        phone.save(folder/"marks.json",rows)
                        print("已存",i+1,"raw",list(row["raw"].values()),"峰峰值",
                              [v["spread"] for v in row["stats"].values()])
                        if len(rows)==10:
                            evaluate(folder,rows)
                        while key(0) is not None:
                            pass
        finally:
            print("退出扭矩", [bus.read("Torque_Enable",n,normalize=False,num_retry=0) for n in phone.JOINTS])


if __name__=="__main__":
    try:
        run()
    except (KeyboardInterrupt,EOFError,ValueError,RuntimeError,OSError) as e:
        sys.exit(f"已停止，保留已存记录。{e}")
