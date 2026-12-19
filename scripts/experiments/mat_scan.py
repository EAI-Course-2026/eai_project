"""Local arm B, fixed fingertip on the existing A2 mat. All distances in mm except ruler inputs."""
import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from scripts.calibration import phone_tcp as ph
from eai_robot.runtime.arm_broker import exclusive
from eai_robot.runtime.execution.arm import ArmController
from eai_robot.runtime.execution.demo import check_status

BASE = ph.ROOT / "local_artifacts/experiments/mat-B"
GRID = {k: ((i%3-1)*20,(1-i//3)*20) for i,k in enumerate("ABCDEFGHI")}
GRID.update(J=(-10,10), K=(10,10), L=(-10,-10), M=(10,-10))
CENTER = np.array([578.,524.,635.,756.,229.,368.])


def read(path):
    return json.loads(path.read_text())


def ruler(line):
    w,l = map(float,line.replace("，"," ").replace(","," ").replace("；"," ").replace(";"," ").split())
    if not (17 <= w <= 27 and 16 <= l <= 26):
        raise ValueError("请核对厘米和读数顺序")
    return np.array([l*10-210,220-w*10])


def fit(rows):
    grid = [r for r in rows if r["point"] in "ABCDEFGHI"]
    if len({r["point"] for r in grid}) != 9:
        raise ValueError("需要完整九点")
    p = np.array([r["actual"] for r in grid])
    design = np.c_[np.ones(len(p)),p]
    target = np.c_[np.array([GRID[r["point"]] for r in grid])-p,[r["fk"][2] for r in grid]]
    coef,_,rank,_ = np.linalg.lstsq(design,target,rcond=None)
    if rank != 3:
        raise ValueError("落点不能确定平面")
    return dict(xy=coef[:,:2].tolist(),z=coef[:,2].tolist(),source="nine contacts; z from FK")


def corrected(point,model):
    return np.asarray(point)+np.r_[1,point]@np.array(model["xy"])


class Rig:
    def __init__(self,path):
        side=path.with_suffix(".zero.json")
        ref=read(side)
        if (ph.digest(side)!=read(BASE/"reference.json")["sidecar_sha256"]
                or ref["provenance"]["calibration_sha256"]!=ph.digest(path)
                or ref["provenance"]["urdf_sha256"]!=ph.digest(ph.URDF)):
            raise ValueError("B 臂标定或 URDF 已变更，请复核路径")
        self.cal=ph.load(path)
        self.mapper=ph.SO101JointMapper(self.cal,**ph.load_sidecar(path))
        self.tip=ref["fixed_finger_tip_mm"]

    def xyz(self,v):
        q=ph.angles(self.mapper,dict(zip(ph.N,v)))
        return ph.point(ph.FK.forward_kinematics(q),self.tip)

    def solve(self,xy):
        if not np.isfinite(xy).all() or max(abs(np.asarray(xy)))>23:
            raise ValueError("超出已测局部区域")
        goal=self.xyz(CENTER)+np.array([xy[1],-xy[0],0])
        v=CENTER.copy()
        for _ in range(7):
            J=np.array([self.xyz(v+d)-self.xyz(v) for d in np.eye(6)[[0,2,3]]]).T
            v[[0,2,3]]+=np.linalg.solve(J,goal-self.xyz(v))
        if np.linalg.norm(self.xyz(v)-goal)>.1:
            raise ValueError("未收敛")
        return v.round().astype(int)


def route(old,v):
    def at(r,s,e,w):
        return np.array([r[0]+2,s,r[2]+e,min(860,r[3]+w),229,368])
    path=[at(old,513,-30,27),at(old,513,-76,80),at(v,513,-76,80),
          at(v,513,-52,47),at(v,515,-30,23),at(v,517,-13,7),
          at(v,519,-5,1),at(v,523,1,-4)]
    if np.any(np.array(path)<[490,470,480,680,210,350]) or np.any(np.array(path)>[650,560,745,860,250,390]):
        raise ValueError("路径超出测试范围")
    return path


def sample(arm,rig,folder,goal):
    raw=arm.positions()
    arm._check_pose(raw)
    b=arm.backend
    check_status(b)
    if any(b.read(i,"Torque_Enable")!=1 for i in range(1,7)):
        raise RuntimeError("扭矩丢失")
    v=np.array([raw[i] for i in range(1,7)])
    row=dict(time=time.time(),raw=v.tolist(),goal=goal.tolist(),fk=rig.xyz(v).tolist(),
             load=[b.bus.read_word(i,60) for i in (2,3,4)],
             voltage=[b.read(i,"Present_Voltage") for i in range(1,7)])
    with (folder/"trial.jsonl").open("a") as f:
        f.write(json.dumps(row)+"\n")
    if np.any(abs(v-goal)>[12,18,26,12,12,12]):
        raise RuntimeError("跟随误差超出原试验范围")
    return row


def travel(arm,rig,folder,goal,path):
    for target in path:
        count=max(1,int(np.ceil(max(abs(target-goal))/3)))
        for v in np.linspace(goal,target,count+1)[1:]:
            sample(arm,rig,folder,goal)
            goal=v.round().astype(int)
            cmd=dict(enumerate(goal.tolist(),1))
            arm._check_pose(cmd)
            arm.backend.sync_positions(cmd)
            arm._verify_goals(cmd)
            time.sleep(.045)
        time.sleep(.32)
    return goal,sample(arm,rig,folder,goal)


def report(folder,rows):
    with (folder/"results.csv").open("w",newline="") as f:
        out=csv.writer(f)
        out.writerow(["point","width_cm","length_cm","error_mm","fk_z_mm"])
        for r in rows:
            x,y=r["actual"]
            out.writerow([r["point"],22-y/10,21+x/10,round(r["error"],3),r["fk"][2]])
    err=np.array([r["error"] for r in rows if r["point"] in "JKLM"])
    if len(err):
        print(f"验证 {len(err)} 次，平均 {err.mean():.2f}，RMS {np.sqrt(np.mean(err**2)):.2f}，最大 {err.max():.2f} mm，≤5 mm {sum(err<=5)}/{len(err)}")


def run(args):
    sequence=("EDABCFIHG" if args.scan else "")+args.points*args.repeat
    model=read(args.profile)
    folder=BASE/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    folder.mkdir(parents=True)
    rows=[]
    print("保存至",folder)
    ph.save(folder/"profile.json",model)
    with exclusive("arm_02") as (bus,path,_):
        rig=Rig(path)
        arm=ArmController(bus,rig.cal,allow_wide_range=True)
        raw=arm.inspect()
        goal=np.array([raw[i] for i in range(1,7)])
        print("当前 raw",goal)
        if np.any(abs(goal-CENTER)>[34,7,9,34,5,7]) or abs(rig.xyz(goal)[2])>10:
            raise ValueError("请在零扭矩下将固定指轻放回原 E 点，保持原腕向和夹爪开度")
        old=goal.copy()
        try:
            for i,k in enumerate(sequence):
                xy=GRID[k] if k in "ABCDEFGHI" else corrected(GRID[k],model)
                v=rig.solve(xy)
                path=route(old,v)
                while True:
                    ans=input(f"[{i+1}/{len(sequence)}] {k}  手离开，回车移动，u 改上条，q 退出 > ").strip().lower()
                    if ans=="q":
                        return
                    if ans=="u" and rows:
                        if rows[-1]["point"]=="G":
                            print("拟合参数已冻结。请用新一轮重新采集。")
                            continue
                        enter(rows[-1])
                        ph.save(folder/"marks.json",rows)
                        report(folder,rows)
                    if ans=="":
                        break
                if not arm.enabled:
                    if any(abs(bus.read(n,"Present_Position")-goal[n-1])>3 for n in range(1,7)):
                        raise RuntimeError("起点已移动，请重启")
                    arm.enable()
                print("移动中，请勿靠近",flush=True)
                goal,row=travel(arm,rig,folder,goal,path)
                old=v
                row.update(point=k,command=list(map(float,xy)))
                print("已停稳，侧面观察固定指尖。")
                enter(row)
                rows.append(row)
                ph.save(folder/"marks.json",rows)
                report(folder,rows)
                if k=="G":
                    model=fit(rows)
                    ph.save(folder/"profile.json",model)
                    print("已拟合并冻结，接下来验证新点")
        finally:
            if arm.torque_touched:
                arm.disable()
                torque=[bus.read(i,"Torque_Enable") for i in range(1,7)]
                print("退出扭矩",torque)
                if any(torque):
                    raise RuntimeError("仍有扭矩，请检查设备")


def enter(row):
    while True:
        line=input("宽 长（厘米），如 23.75 21.25，q 退出 > ").strip()
        if line.lower()=="q":
            raise SystemExit
        try:
            actual=ruler(line)
        except ValueError:
            print("请输入两个厘米数")
            continue
        choice=input(f"读数 {line}，手离开后回车保存，u 重输，q 退出 > ").strip().lower()
        if choice=="q":
            raise SystemExit
        if choice:
            continue
        row.update(actual=actual.tolist(),error=float(np.linalg.norm(actual-GRID[row["point"]])))
        return


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scan",action="store_true",help="先采九点，再验证")
    parser.add_argument("--points",default="JKML",help="验证顺序，限 JKLM")
    parser.add_argument("--repeat",type=int,default=1)
    parser.add_argument("--profile",type=Path,default=BASE/"reference.json")
    args=parser.parse_args()
    if not args.points or set(args.points)-set("JKLM") or args.repeat<1 or not sys.stdin.isatty():
        parser.error("请在交互终端指定 JKLM 中的点及正整数次数")
    try:
        run(args)
    except (KeyboardInterrupt,EOFError,RuntimeError,ValueError,OSError) as e:
        sys.exit(f"已停止 {e}")
