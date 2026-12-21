# 工作台标定资产

本目录保存已审核的共享工作台几何记录；机器端口、相机设备名、索引和未审核候选不进入这里。原始采样和失败历史继续放 `local_artifacts/experiments/`，当前机器活动配置放 `local/workstation/` 或忽略的 `configs/workstation.local.toml`。

## 文件

| 文件 | 作用 |
| --- | --- |
| `workspace_<id>.json` | 桌面/切割垫表面、各机械臂安装高度、板到基座或相机外参的固定变换 |
| `../vision/cameras/<camera_id>/intrinsics.json` | 相机内参，沿用现有内参读取器 |
| `../vision/rigs/<rig_id>/extrinsics.json` | 相机到工作台某坐标系的固定外参 |
| `../vision/rigs/<rig_id>/hand_eye.json` | 腕部相机到 `gripper_frame_link` 的手眼变换 |

`workspace_<id>.json` 要求 `schema_version = 1`、`units = "m"`、`transform_convention = "destination_T_source"`。所有矩阵是 4×4 齐次变换，`destination_T_source` 把 `source` 系的点变到 `destination` 系，单位米。坐标系统一右手系、Z 向上；相机光学系按 OpenCV 约定（X 向右、Y 向下、Z 向前）。每份文件带 `status`、来源、质量和有效范围；状态为 `provisional` / `candidate` / `active` / `superseded`，只有明确的 `active` 可被运行时默认选用。

## workspace 字段

- `frame_descriptions`：坐标系名称到语义的说明；必须包含 `table`。
- `surfaces`：可被 `to_surface()` 使用的表面名，每项指定一个 `frame`；该 frame 原点在表面顶面，Z 向上，`height_m` 沿该 frame 的 +Z 计。
- `mounts`：每台机械臂分别登记：
  - `base_bottom_frame`、`base_link_frame`；
  - `base_bottom_above_table_m`：底座底面相对桌面的高度（A 为 0，B 为 0.017）；
  - `table_offset_xy_m`、`table_yaw_rad`（尚未测量时暂为 0）；
  - `base_bottom_to_base_link_m`、`base_bottom_to_base_link_rpy_rad`：URDF `base_link` 原点相对底座底面的偏移，B 当前暂按 0 并标 `provisional`，待核对 `d_b`。
- `transforms`：其他固定刚体变换数组，每项为 `destination`、`source`、`transform`（4×4）。例如板到基座配准完成后写 `base_B_T_mat`。

## 当前记录

`workspace_main.json` 是 2026-12-19 的暂定记录：B 固定 17 mm 垫板且一直存在，A 无垫板，切割垫铺在桌面且厚度估测 1.5–2.0 mm（未用量具实测）。已含 E 周围 4×4 cm 网格拟合的局部 `base_B_T_mat`（训练 RMS 2.60 mm、留出 RMS 1.65 mm，仅局部有效），整体状态仍为 `provisional`；`d_b`、切割垫厚度、全工作区覆盖和顶视资产身份仍待复核。

## 读取接口

`eai_robot.calibration.workstation.load_workstation()` 读取 `configs/workstation.example.toml` 并在存在时合并 `configs/workstation.local.toml`。它不打开串口或相机，提供：

- `frame_transform(destination, source)`：组合坐标系路径；
- `to_surface(pixel, camera, surface, height_m=...)`：原始像素射线与指定表面求交；
- `to_world(pixel, camera, surface, height_m=...)`：结果再变到 `table` 世界系；
- `to_pixel(point, camera, frame="table")`：三维点投影回原始像素。

`height_m` 必须显式给出，不能省略；未知表面、越界像素、相机后方点、缺失变换和非刚体矩阵都会拒绝。
