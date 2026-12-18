"""Manual inclinometer + fixed-point calibration. No motor writes."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import shutil
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from eai_robot.config import ROOT, load_config
from eai_robot.calibration.servo.results import JOINTS, load
from eai_robot.control.kinematics.joint_mapping import ARM_JOINT_NAMES as N, SO101JointMapper, load_sidecar
from eai_robot.control.kinematics.urdf_fk import URDFFK
from eai_robot.control.kinematics.position_ik import DampedLeastSquaresIK
from scripts.calibrate_pair import ARMS, connect, save, summary

URDF = ROOT / "src/eai_robot/control/kinematics/so101_new_calib.urdf"
FK = URDFFK(URDF, "gripper_frame_link", N)
DEFAULT = ROOT / "local_artifacts/experiments/phone-tcp/B"
HELP = """输入测量类型和角度（度），回车后保持约 1 秒。方向见 docs/phone_tcp.md
pan 底座顺时针角   upper 肩→肘仰角   fore 肘→腕仰角   tool 夹爪前向仰角   roll 横滚角
例如 upper 75 或 v fore -25（v 留作验证）。无可靠参考的轴可跳过。
p 同一固定点，v p 独立复测，x / y 可选工具坐标架标记点，xyz X Y Z 已知基座点(mm)
gap 净开口毫米（卡尺），s 查看姿态估计，u 撤销上一条，f 计算，q 保存退出。仅手动移动，保持夹爪开度一致。"""
KINDS = ("pan", "upper", "fore", "tool", "roll")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def angles(mapper, raw):
    return np.array([mapper.raw_to_urdf_degrees(n, raw[n], clip=False) for n in N])


def zero_angles():
    # Directed vectors in the pan plane at q=0, using actual URDF joint origins.
    upper = URDFFK(URDF, "upper_arm_link", N[:2]).forward_kinematics([0]*2)
    lower = URDFFK(URDF, "lower_arm_link", N[:3]).forward_kinematics([0]*3)
    wrist = URDFFK(URDF, "wrist_link", N[:4]).forward_kinematics([0]*4)
    tip = FK.forward_kinematics([0]*5)
    vectors = [lower[:3,3]-upper[:3,3], wrist[:3,3]-lower[:3,3], tip[:3,2]]
    return np.array([0, *(np.degrees(np.arctan2(v[2], v[0])) for v in vectors),
                     np.degrees(np.arctan2(-tip[1,0], -tip[2,0]))])


ZERO = zero_angles()


def reading(q, i):
    if i in (0, 4):
        return ZERO[i]+q[i]
    return ZERO[i]-sum(q[1:i+1])


def wrap(x):
    return (x+180) % 360-180


def errors(values):
    if not len(values):
        return None
    a = np.asarray(values)
    return dict(n=len(a), rms=float(np.mean(a*a)**.5), max_abs=float(abs(a).max()), residuals=a.tolist())


def fit_angles(cal, prior, rows):
    maps = dict(prior["raw_to_urdf_deg"])
    offsets = dict(prior["zero_offset_deg"])
    report = {}
    for i, n in enumerate(N):
        mapper = SO101JointMapper(cal, zero_offset_deg=offsets, raw_to_urdf_deg=maps)
        group = [r for r in rows if r["kind"] == KINDS[i]]
        train = [r for r in group if not r["validation"]]
        if not train:
            report[n] = {"source": "inherited"}
            continue
        raw = np.array([r["raw"][n] for r in train])
        targets = []
        for r in train:
            q = angles(mapper, r["raw"])
            diff = wrap(r["value"][0]-reading(q, i))
            targets.append(q[i]+diff*(1 if i in (0,4) else -1))
        if len(set(raw)) < 3:
            raise ValueError(f"{n} 至少需要三个不同位置")
        slope, intercept = np.polyfit(raw, targets, 1)
        if slope <= 0:
            raise ValueError(f"{n} 斜率非正，请检查角度符号及跨界")
        maps[n] = (float(slope), float(intercept))
        offsets.pop(n, None)
        report[n] = dict(source="fitted", raw_span=int(np.ptp(raw)),
                         slope=float(slope), intercept=float(intercept))
    mapper = SO101JointMapper(cal, zero_offset_deg=offsets, raw_to_urdf_deg=maps)
    for i, n in enumerate(N):
        for val, key in [(False,"train_deg"), (True,"validation_deg")]:
            report[n][key] = errors([wrap(reading(angles(mapper,r["raw"]),i)-r["value"][0])
                                     for r in rows if r["kind"] == KINDS[i] and r["validation"] == val])
    side = dict(schema_version=1, zero_offset_deg=offsets, raw_to_urdf_deg={
        n:dict(slope_deg_per_count=a, intercept_deg=b) for n,(a,b) in maps.items()})
    return mapper, side, report


def point(T, offset):
    return T[:3,:3] @ offset + 1000*T[:3,3]


def pivot(poses, validation):
    if len(poses) < 4:
        raise ValueError("同一固定点至少需要 4 个不同姿态，建议 10–15 个")
    A = np.vstack([np.column_stack((T[:3,:3], -np.eye(3))) for T in poses])
    b = np.concatenate([-1000*T[:3,3] for T in poses])
    solution, _, rank, singular = np.linalg.lstsq(A, b, rcond=None)
    if rank < 6 or singular[-1]/singular[0] < 1e-3:
        raise ValueError("固定点姿态方向过于相似，请同时改变腕俯仰和横滚")
    offset, center = solution[:3], solution[3:]
    def residual(ts):
        return errors([np.linalg.norm(point(t,offset)-center) for t in ts])
    return dict(offset_mm=offset.tolist(), base_point_mm=center.tolist(),
                condition=float(singular[0]/singular[-1]), train_mm=residual(poses),
                validation_mm=residual(validation))


def orientation(p, x, y):
    a, b = np.subtract(x,p), np.subtract(y,p)
    if min(np.linalg.norm(a),np.linalg.norm(b)) < 1:
        raise ValueError("工具轴标记间距不足")
    a = a/np.linalg.norm(a)
    z = np.cross(a,b)
    if np.linalg.norm(z) < .05*np.linalg.norm(b):
        raise ValueError("工具轴标记近共线")
    z /= np.linalg.norm(z)
    return np.column_stack((a,np.cross(z,a),z))


class ToolFK:
    def __init__(self, transform):
        self.transform = transform

    def forward_kinematics(self, q):
        return FK.forward_kinematics(q) @ self.transform


def fit(folder, rows):
    path = folder/"arm.json"
    cal = load(path)
    mapper, side, report = fit_angles(cal, load_sidecar(path), rows)
    result = dict(arm=json.loads((folder/"meta.json").read_text())["arm"], angles=report,
                  urdf_sha256=digest(URDF), calibration_sha256=digest(path),
                  issues=[vars(x) for x in mapper.validate()])
    print("各轴拟合 / 留出 RMS (°)")
    for n, d in report.items():
        print(n, d["source"], *[round(d[k]["rms"],3) if d[k] else "—" for k in ("train_deg","validation_deg")])
    def pose(row):
        return FK.forward_kinematics(angles(mapper,row["raw"]))
    result["gap_raw_mm"] = sorted([[r["raw"]["gripper"],r["value"][0]]
                                   for r in rows if r["kind"]=="gap"])
    transform = None
    pivots = {}
    for kind in ("p","x","y"):
        group = [r for r in rows if r["kind"]==kind]
        if group:
            pivots[kind] = pivot([pose(r) for r in group if not r["validation"]],
                                 [pose(r) for r in group if r["validation"]])
    if "p" in pivots:
        result["pivots"] = pivots
        result["tcp_gripper_raw"] = summary([r["raw"]["gripper"] for r in rows
                                              if r["kind"] in ("p","x","y","xyz")])
        print("TCP 采集夹爪读数",result["tcp_gripper_raw"])
        transform = np.eye(4)
        transform[:3,3] = np.array(pivots["p"]["offset_mm"])/1000
        result["orientation"] = "inherited"
        if "x" in pivots and "y" in pivots:
            transform[:3,:3] = orientation(*(pivots[k]["offset_mm"] for k in "pxy"))
            result["orientation"] = "measured"
        result["gripper_frame_link_T_tcp_m"] = transform.tolist()
        result["known_xyz_mm"] = errors([np.linalg.norm(point(pose(r),pivots["p"]["offset_mm"])-r["value"])
                                         for r in rows if r["kind"]=="xyz"])
        print("TCP", pivots["p"], "朝向", result["orientation"], "独立点", result["known_xyz_mm"])
    elif pivots or any(r["kind"]=="xyz" for r in rows):
        raise ValueError("请先采集 p")
    out = folder/"fits"/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    out.mkdir(parents=True)
    shutil.copyfile(path, out/"arm.json")
    save(out/"arm.zero.json", side)
    save(out/"report.json", result)
    save(out/"marks.json", rows)
    print("候选结果", out)
    return mapper, transform


def sample(bus):
    def read(reg,n):
        return bus.read(reg,n,normalize=False,num_retry=0)
    diag = {n:{k:read(k,n) for k in ("Torque_Enable","Status","Present_Voltage",
                                      "Present_Temperature","Present_Load")} for n in JOINTS}
    if any(d["Torque_Enable"] for d in diag.values()):
        raise ValueError("请先退出带扭矩控制，再手动标定")
    samples = []
    start = time.monotonic()
    for i in range(20):
        time.sleep(max(0,start+i*.05-time.monotonic()))
        raw = {n:read("Present_Position",n) for n in JOINTS}
        samples.append(dict(t=time.monotonic()-start,raw=raw))
    info = {n:summary([s["raw"][n] for s in samples]) for n in JOINTS}
    return dict(raw={n:d["median"] for n,d in info.items()}, stats=info, samples=samples,
                diagnostics=diag, time=datetime.now().astimezone().isoformat())


WRIST_TARGETS = (750, 800, 830, 850, 875, 900, 920)


def wrist_live(bus, folder, rows, key):
    if any(r.get("target_raw") != target for r, target in zip(rows, WRIST_TARGETS)) or len(rows)>7:
        raise ValueError("该目录已有其他采集记录，请使用独立目录")
    print("手动摆好，空格采样后再输入角度，u 撤销，q 退出。目标仅作参考。")
    print(folder)
    while True:
        i = len(rows)
        if i == len(WRIST_TARGETS):
            print("已完成 7 点，q 退出，u 重测末点")
            k = key()
        else:
            target = WRIST_TARGETS[i]
            shoulder, elbow, wrist, roll = [
                bus.read("Present_Position", n, normalize=False, num_retry=0) for n in N[1:5]]
            delta = target - wrist
            hint = "到位" if abs(delta)<=5 else f"差{delta:+d}"
            print(f"\r\033[K[{i+1}/7] 腕 {wrist} → {target} {hint}  肩 {shoulder} 肘 {elbow} 滚 {roll}",
                  end="", flush=True)
            k = key(.12)
        if k is None:
            continue
        if k in ("q", "\x1b"):
            print()
            return
        if k == "u" and rows:
            print("\n撤销", rows.pop()["target_raw"])
            save(folder/"marks.json", rows)
        elif k == " " and i < len(WRIST_TARGETS):
            print("\n保持不动约 1 秒…", flush=True)
            data = sample(bus)
            print("已采样，可放下手机。raw", list(data["raw"].values()),
                  "峰峰值", [v["spread"] for v in data["stats"].values()])
            buf = ""
            while True:
                print("\r\033[K前向仰角°（向下负数，空回车重测）> "+buf, end="", flush=True)
                ch = key()
                if ch in ("q", "\x1b"):
                    print()
                    return
                if ch in ("\n", "\r"):
                    print()
                    if not buf:
                        break
                    try:
                        angle = float(buf)
                        if not -90 <= angle <= 90:
                            raise ValueError
                    except ValueError:
                        print("请输入 -90 到 90 的角度")
                        buf = ""
                        continue
                    rows.append(dict(kind="tool", validation=False, value=[angle],
                                     target_raw=target, **data))
                    save(folder/"marks.json", rows)
                    print("已存", i+1, "腕 raw", data["raw"]["wrist_flex"], angle, "°")
                    break
                if ch in ("\x7f", "\b"):
                    buf = buf[:-1]
                elif ch and ch in "0123456789+-.":
                    buf += ch


TRIPLE = ("upper", "fore", "tool")


def triple_angles(line):
    text = line.lower().translate(str.maketrans("−，,°", "-   "))
    for name in TRIPLE:
        text = text.replace(name, " ")
    values = list(map(float, text.split()))
    if len(values) != 3 or not all(-180 <= a <= 180 for a in values):
        raise ValueError
    return values


def triple_live(bus, folder, rows):
    from eai_robot.applications.tools.demos import single_keys
    if len(rows)>9 or any(r.get("pose") != i//3+1 or r["kind"] != TRIPLE[i%3]
                          for i,r in enumerate(rows)):
        raise ValueError("请使用独立的三姿态目录")
    print("每个姿态量完三个角度，保持不动按空格。u 撤销上一组，q 退出。")
    while True:
        i = len(rows)
        if i == 9:
            print("三组已保存，q 退出，u 重测末组")
        else:
            print(f"姿态 {i//3+1}/3  大臂、小臂、夹爪")
        with single_keys() as key:
            while True:
                if i < 9:
                    live = [bus.read("Present_Position", n, normalize=False, num_retry=0) for n in N]
                    print("\r\033[K底 肩 肘 腕 滚 raw", *live, "  空格采样", end="", flush=True)
                k = key(.15 if i<9 else None)
                if k in ("u","r","q","\x1b") or (k==" " and i<9):
                    break
        print()
        if k in ("q","\x1b"):
            return
        if k in ("u","r"):
            if rows:
                del rows[(i-1)//3*3:]
                save(folder/"marks.json", rows)
            continue
        print("保持不动约 1 秒…", flush=True)
        data = sample(bus)
        print("已采样，峰峰值", [data["stats"][n]["spread"] for n in N])
        while True:
            line = input("大臂 小臂 夹爪，例 -5 -45 -102，空回车重测，q 退出 > ").strip()
            if line.lower()=="q":
                return
            if not line:
                break
            try:
                values = triple_angles(line)
            except ValueError:
                print("请输入三个角度，用空格分隔")
                continue
            for j in range(i%3,3):
                rows.append(dict(kind=TRIPLE[j], pose=i//3+1, validation=True, value=[values[j]],
                                 phone_input=line, interpretation="unverified", **data))
            save(folder/"marks.json", rows)
            print("已存姿态", i//3+1, "原读数", values)
            break


def capture(folder, arm, rows, wrist=False, triple=False):
    settings = load_config()["arms"][ARMS[arm]]
    path = ROOT/settings["calibration"]
    if folder.exists():
        meta = json.loads((folder/"meta.json").read_text())
        if (meta["arm"],meta["sha256"],meta["urdf"]) != (arm,digest(path),digest(URDF)):
            raise ValueError("臂、限位或 URDF 已变化，请换新目录")
    if not wrist and not triple:
        print(HELP)
    with connect(settings) as bus:
        initial = sample(bus)
        if not folder.exists():
            folder.mkdir(parents=True)
            shutil.copyfile(path,folder/"arm.json")
            if path.with_suffix(".zero.json").exists():
                shutil.copyfile(path.with_suffix(".zero.json"),folder/"arm.zero.json")
            save(folder/"meta.json",dict(arm=arm,sha256=digest(path),urdf=digest(URDF),
                                         eeprom=bus.hardware_limits,initial=initial))
            save(folder/"marks.json",[])
        print("零扭矩，当前 raw",initial["raw"])
        if wrist or triple:
            from eai_robot.applications.tools.demos import single_keys
            try:
                if triple:
                    return triple_live(bus, folder, rows)
                with single_keys() as key:
                    return wrist_live(bus, folder, rows, key)
            finally:
                print("退出扭矩", [bus.read("Torque_Enable", n, normalize=False, num_retry=0) for n in JOINTS])
        while True:
            line = input(f"{arm} [{len(rows)}] > ").strip().lower().split()
            if not line:
                continue
            if line == ["s"]:
                raw = sample(bus)["raw"]
                mapper = SO101JointMapper(load(folder/"arm.json"), **load_sidecar(folder/"arm.json"))
                q = angles(mapper,raw)
                print("原映射估计，仅帮助辨别方向",dict(zip(KINDS,[round(float(reading(q,i)),2) for i in range(5)])))
                continue
            if line == ["q"]:
                return
            if line == ["f"]:
                try:
                    fit(folder,rows)
                except ValueError as e:
                    print(e)
                continue
            if line == ["u"]:
                if rows:
                    print("撤销",rows.pop()["kind"])
                    save(folder/"marks.json",rows)
                continue
            validation = line[0]=="v"
            if validation:
                line = line[1:]
            if not line or line[0] not in (*KINDS,"p","x","y","xyz","gap"):
                print(HELP)
                continue
            kind = line[0]
            try:
                values = list(map(float,line[1:]))
            except ValueError:
                print("角度和坐标请输入数字")
                continue
            if len(values)!=(1 if kind in (*KINDS,"gap") else 3 if kind=="xyz" else 0) or not np.isfinite(values).all():
                print("参数数量或数值错误")
                continue
            row = dict(kind=kind,validation=validation or kind=="xyz",value=values,**sample(bus))
            rows.append(row)
            save(folder/"marks.json",rows)
            print(kind, "raw",list(row["raw"].values()),"峰峰值", [d["spread"] for d in row["stats"].values()])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["capture","wrist","triple","fit","check","ik"])
    parser.add_argument("--arm", choices=ARMS, default="B")
    parser.add_argument("--dir", type=Path)
    parser.add_argument("--target", nargs=3,type=float,metavar=("X","Y","Z"))
    parser.add_argument("--seed", nargs=5,type=int)
    args = parser.parse_args()
    folder = args.dir or DEFAULT.with_name(args.arm)
    if args.command in ("wrist","triple"):
        if args.arm != "B" or not sys.stdin.isatty():
            parser.error("请在交互终端使用 B 臂补测")
        folder = args.dir or DEFAULT.with_name("B-"+args.command)
    if args.command=="check":
        with connect(load_config()["arms"][ARMS[args.arm]]) as bus:
            row = sample(bus)
            print(args.arm,row["raw"],row["diagnostics"])
            out = BASE_CHECK / (args.arm+datetime.now().strftime("%Y%m%d-%H%M%S-%f")+".json")
            out.parent.mkdir(parents=True,exist_ok=True)
            save(out,row)
            print(out)
        return
    rows = json.loads((folder/"marks.json").read_text()) if (folder/"marks.json").exists() else []
    if args.command in ("capture","wrist","triple"):
        return capture(folder,args.arm,rows,wrist=args.command=="wrist",triple=args.command=="triple")
    meta = json.loads((folder/"meta.json").read_text())
    if meta["arm"]!=args.arm or meta["urdf"]!=digest(URDF) or meta["sha256"]!=digest(folder/"arm.json"):
        parser.error("请核对臂、标定和 URDF")
    mapper, transform = fit(folder,rows)
    if args.command=="ik":
        if transform is None or not args.seed or not args.target:
            parser.error("需要 p 标定、--seed 五轴 raw 和 --target X Y Z 毫米")
        seed = angles(mapper,dict(zip(N,args.seed)))
        solver = DampedLeastSquaresIK(ToolFK(transform))
        result = solver.solve(np.array(args.target)/1000, seed)
        print("离线位置 IK",result)
        print("未裁剪 raw", [mapper.urdf_degrees_to_raw(n,q,clip=False) for n,q in zip(N,result.joint_degrees)])


BASE_CHECK = DEFAULT.parent/"checks"
if __name__=="__main__":
    try:
        main()
    except (OSError,RuntimeError,ValueError,EOFError,KeyboardInterrupt) as exc:
        sys.exit(f"采集或计算结束 {exc}")
