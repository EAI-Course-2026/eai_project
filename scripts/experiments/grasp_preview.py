"""Offline only. Angles in mat frame, millimetres except width/length ruler readings."""
import argparse
import numpy as np
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from scripts.experiments.mat_scan import BASE, GRID_HALF_MM, load_reference, read, ruler, corrected


def preview(model, obj, block, height, gap, yaw, face, margin=3., lift=4.):
    # face: signed projection from the measured fixed corner to the inner pad plane.
    if not np.isfinite([*obj,block,height,gap,yaw,face,margin,lift]).all():
        raise ValueError("需要有限数值")
    if min(block,height,gap,margin)<=0 or not 3<=lift<=5 or lift>=height/2:
        raise ValueError("检查方块尺寸与指尖离地量，夹持面应覆盖重心高度")
    if gap < block+2*margin:
        raise ValueError("净开口不足以给两边留出指定余量")
    theta=np.deg2rad(yaw)
    axis=np.array([np.cos(theta),np.sin(theta)])
    tip=obj-axis*(block/2+margin+face)
    limit = GRID_HALF_MM + 10
    if np.max(abs(tip))>limit:
        raise ValueError(f"固定指尖落在 ±{limit:.0f} mm 验证范围外")
    touch=float(np.r_[1,tip]@model["z"])
    return dict(tip_xy_mm=tip.tolist(),command_xy_mm=corrected(tip,model).tolist(),
                estimated_touch_z_mm=touch,grasp_z_mm=touch+lift,approach_z_mm=touch+lift+40,
                fixed_clearance_mm=margin,moving_clearance_mm=gap-block-margin,
                pad_height_above_tip_at_block_center_mm=height/2-lift)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--center",nargs=2,required=True,help="切割垫宽 长 cm")
    for name,help_text in [("block","沿开合方向的方块宽度 mm"),("height","方块高度 mm"),
                           ("gap","预张开净宽 mm"),("yaw","固定指指向活动指，向右 0°，向远 90°"),
                           ("face","固定尖角到内夹持面的有符号投影 mm，向活动指为正")]:
        ap.add_argument("--"+name,required=True,type=float,help=help_text)
    ap.add_argument("--margin",default=3.,type=float)
    ap.add_argument("--lift",default=4.,type=float)
    ap.add_argument("--profile",type=Path,help="可选 workstation profile TOML")
    ap.add_argument("--reference",type=Path,help="可选局部接触补偿 JSON")
    args=vars(ap.parse_args())
    profile_path=args.pop("profile")
    reference_path=args.pop("reference")
    try:
        result=preview(load_reference(profile_path,reference_path),ruler(" ".join(args.pop("center"))),**args)
    except ValueError as exc:
        ap.error(str(exc))
    print("仅离线预览。假设工具竖直、所标尖角最低、夹持面沿指宽居中。")
    for k,v in result.items():
        print(k,np.round(v,2))
