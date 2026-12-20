# 工作台配置与坐标系

本页记录工作台标定资产的登记状态、坐标约定和读取接口。文件格式与目录职责见[工作台标定资产说明](../calibration/workstation/README.md)，方法背景见[SO-101 工作台标定指南](experiments/rua_calibration.md)。

## 当前已确认事实（2026-12-19）

- 只有 B 臂底座下有固定垫板，高度 **17 mm**；垫板一直存在且与机械臂固定，旧 `mat-B` 数据属于同一安装版本。
- A 臂无 17 mm 垫板，按底座底面在桌面高度登记。
- 切割垫为 B2 垫铺在桌面上，操作者确认厚度约 **1.5–2.0 mm**（不到 2 mm）；`mat` 坐标系原点在切割垫顶面。
- ChArUco 板放在切割垫上。现有 `mat.json` 直接由垫面网格锚点解算 `camera_T_mat`，板厚不影响该外参；以后若用 ChArUco 板面解位姿，需补记板厚。
- **2026-12-19 原点更正**：旧脚本把原点记成直尺读数宽 22 cm、长 21 cm；操作者现场确认真正原点为**宽 20 cm、长 15 cm**。坐标轴方向不变；新坐标 = 旧坐标 + `(+60, -20) mm`，旧原点在新坐标系中为 `(+60, -20) mm`。
- B 的 URDF `base_link` 原点到底座底面的距离 `d_b` 尚未核对，暂按 0 登记；不得把 17 mm 直接写进 `base_link` 的 Z。

## 坐标树

```text
table 桌面 z=0（世界系，Z 向上）
├── mat 切割垫顶面（原点在垫面，Z 向上；与 table/base 的 XY 关系待配准）
├── base_A_bottom z=0
│   └── base_A (base_link)
└── base_B_bottom z=+17 mm
    └── base_B (base_link, z=+17 mm+d_b)
        ├── gripper_frame_link → TCP
        └── 顶视相机外参由 mat_T_cam_top 提供
```

变换统一按 `destination_T_source` 记录，长度用米；17 mm 进入安装变换 `table_T_base_B_bottom`，具体公式为：

```text
T_table_base_B = T_table_base_B_bottom · T_base_B_bottom_base_B
z(base_B) = 0.017 + d_b
```

如果目标点在桌面上，它的 `base_B` 系高度约为 `-(0.017 + d_b)`；切割垫顶面相对底座底面为 `0.017 - t_mat`。这些高度都从 `workspace_*.json` 的安装参数推导，不在调用方写死。

## 现有资产登记

| 资产 | 位置 | 状态 | 说明 |
| --- | --- | --- | --- |
| B 臂关节/零位 | `local/arm-calibration/arm_02.json`、`.zero.json` | active（本机） | `.zero.json` 混放 `fixed_finger_tip_mm`，后续拆到 tool 资产 |
| 固定起点 | `local/ready/ready-v2.json` | active（本机） | 已绑定 A/B 标定摘要 |
| 顶视内参 | `calibration/vision/cameras/top_icspring_b/intrinsics.json` | candidate | 由 35 视图 `train/candidate.json` 规范化（另 8 视图交错角点验证 RMS 0.61 px）；训练 RMS 0.54 px，最大单视图 0.84 px |
| 顶视旧内参 | `local_artifacts/experiments/mat-B/top/1797532012359230000/first/candidate.json` | superseded | 旧候选，不加载 |
| 顶视平面外参 | `calibration/vision/rigs/b_top_v1/extrinsics.json` | candidate | `mat_T_cam_top`，11 个留出点 RMS 0.983 mm、最大 1.730 mm；已按新 mat 原点平移 `+60/-20 mm` 重表达 |
| 顶视旧配准 | `local_artifacts/experiments/mat-B/top/registration.json` | superseded | 临时单应，已被 ChArUco/平面解替代 |
| 接触补偿 | `local_artifacts/experiments/mat-B/reference.json` | active（有限域） | 固定姿态/开度/局部 40×40 mm 的经验补偿，不是外参；已按新原点重表达，但拟合区域仍是旧原点周围，新原点处属外推，精用前需重扫 |
| 腕视内参/手眼 | `calibration/vision/cameras/wrist_general_01/intrinsics.json`、`rigs/b_wrist_v1/hand_eye.json` | candidate | 2026-12-20 实机 7×5 ChArUco 重标：`CALIB_FIX_K3` 内参训练 RMS 0.53 px / 留出 0.44 px；手眼（Tsai，17 训练 + 4 留出）训练 3D RMSE 21.1 mm（Z 10.6 mm）、留出 22.5 mm（Z 11.9 mm），受无扭矩 SCS215 FK 底噪（~19 mm）限制，仅作观察与相对视觉伺服，不开放基座 XYZ 测量 |
| 固定指尖 | `local_artifacts/experiments/phone-tcp/fixed-tip-B/.../report.json` | candidate | 留出 RMS 18.8 mm，未达精确定位标准 |
| 夹爪开度 | `local_artifacts/experiments/gripper-gap-B/.../lookup.json` | candidate | 含开/合迟滞，待并入 tool 文件 |
| 桌面/安装几何 | `calibration/workstation/workspace_main.json` | provisional | 记录 A=0、B=17 mm、表面定义；已含局部 4×4 cm 的 `base_B_T_mat`（训练 RMS 2.60 mm、留出 RMS 1.65 mm），仅局部有效 |

`local_artifacts/` 下原始文件和候选保持不动，只在登记表中标记状态；需要加载时先按工作台 schema 规范化并写明适用范围。

## 读取示例

```python
from eai_robot.calibration.workstation import load_workstation

station = load_workstation()  # 读取 example 并合并可选的 workstation.local.toml
point_mat = station.to_surface((320, 240), "top", "mat", height_m=0.020)
pixel = station.to_pixel(point_mat, "top", frame="mat")
```

当前 `workspace_main.json` 已包含 4×4 cm 局部区域的 provisional `base_B_T_mat`，因此 `to_world()` 在该局部区域内可用；超出该范围不要外推。`to_surface()` 到 `mat` 仍可直接使用顶视外参。整体状态仍为 `provisional`，直到全工作区覆盖和资产信息复核完成。

## 后续测量项

1. 量切割垫厚度并记录量具；核对 B 垫板厚度/平整度和 A 底座状态。
2. 核对 URDF `base_link` 原点相对底座底面的 `d_b`，用电接触或已知高度块独立验证，不用旧 FK Z 反推 17 mm。
3. 已完成一轮 4×4 cm 九点+四点留出的局部 `T_base_B_mat`；如需覆盖全工作区，再采更大范围对应点。
4. 复核顶视资产身份与采集/显示旋转约定，再决定是否把 `provisional` 记录提升为 `active`。
5. `mat_scan.py` 已按宽 20/长 15 新原点更新 `ruler()`，并把 `CENTER` 设为 2026-12-19 在新原点零扭矩采到的姿态 `[512, 545, 617, 762, 236, 465]`；`route()` 改为相对 `CENTER` 生成，保持该姿态的腕滚转与夹爪开度。网格已扩大为 5 cm 步距的 3×3（±50 mm），留出点 J/K/L/M 为 ±25 mm；离线检查目标和路径在标定范围内通过，尚未带电执行。
