# 控制响应快测：reset / track / load

`scripts/control_check.py` 把 B 臂三类控制基线放进同一套日志和报告格式：

| 子命令 | 回答的问题 | 核心动作 |
|---|---|---|
| `reset` | 当前姿态能否安全回到固定起点 | 调用现有 `ResetSkill` / `pair_ready.return_home`，回固定起点 |
| `track` | 连续目标下能否跟得上 | 从 ready 附近做小幅关节空间正弦/圆轨迹，记录相位、幅值与残差 |
| `load` | 大臂展/边界姿态下能否撑住 | 慢速移动到目标并保持，记录下垂、漂移、振荡和供电 |

纯 NumPy 的轨迹生成、trace 解析和指标计算在
[`runtime/execution/response_check.py`](../src/eai_robot/runtime/execution/response_check.py)；
[`scripts/control_check.py`](../scripts/control_check.py) 只负责交互确认、复用 `HardwareOwner`/`supply_observer`、执行和写盘。

## 输出目录

每次运行新建：

```text
local_artifacts/experiments/control-check/<YYYYMMDD-HHMMSS-ffffff>-<mode>/
  manifest.json   # ready/标定/URDF 摘要、参数、安全阈值
  trace.jsonl     # 每个采样：时间戳、trial/stage、command、measured、raw、supply
  report.json     # 指标、诊断、outcome、扭矩释放结果
```

`reset` 的 `trace.jsonl` 直接沿用 `ResetSkill` 既有 JSONL 格式（`raw`/`sent`/`supply`/事件行）；
`track` 与 `load` 的采样行统一使用归一化标定百分点（前五轴 -100..100，夹爪 0..100），
并把原始计数、`Supply` 快照和写入耗时一起写入。

## 安全行为

- 必须交互终端；预检要求六轴零扭矩、无报警、反馈在标定范围内，输入 `RESET`/`TRACK`/`LOAD` 后才启用扭矩。
- `track` / `load` 要求当前 B 姿态在 ready 2 点以内；先运行 `reset`。
- 复用 `pair_ready.supply_observer`：瞬时电压/负载越界暂停发令并保持最后 `Goal_Position`；
  持续异常报错中止；跟踪误差或单步指令超过硬限值时停止发新目标。
- 不自动降扭矩；运行结束或异常后都要托稳机械臂按 `x` 释放，并回读六轴 `Torque_Enable=0`。
- 所有目标命令在启动前按标定范围检查，并保留与原回位一致的内缩 20 刻度余量。

## 1. reset

```sh
uv run --locked python scripts/control_check.py reset
```

默认使用 `local/ready/ready-v2.json`，需要与原回位相同的带载端点补偿时加 `--compensate-home`。
报告给出：

- 样本数、尝试次数、耗时
- 终点误差（相对固定起点）
- 跟踪误差最大/RMS（逐轴与整体）
- 相邻指令最大步长
- 起始到终点的最大过冲
- 供电暂停次数、最低电压、最大负载

可用 `--ready PATH` 指定其它已登记参考位，`--out-root DIR` 改输出根目录。

## 2. track

```sh
uv run --locked python scripts/control_check.py track
```

默认：15 Hz，`shoulder_lift`/`elbow_flex` 两轴幅值 3 点、90° 相位差，频率 0.1/0.2/0.3 Hz，各 2 个周期。
轨迹含 `ramp_in`/`steady`/`ramp_out`/`settle`，只对 `steady` 段做频率已知的正弦最小二乘拟合。

指标：

- 每轴：相位滞后（正值表示实测落后）、幅值比、跟踪误差 RMS/最大、拟合残差 RMS/最大、
  残差二阶差分 RMS（高频抖动）、反向附近误差 RMS/最大、漂移
- 两轴等幅 90° 相位时：实测轨迹半径 min/mean/max 相对期望值、圆度 min/max、相位差误差
- 时间：实际中位控制频率、采样间隔标准差/最大、最大调度迟到、写命令耗时中位/最大
- 全部样本：指令单步最大变化、供电最低电压/最大负载

可选参数：`--hz`、`--amplitude`、`--frequencies`、`--cycles`、`--axes`、`--phase-deg`、
`--ramp-s`、`--settle-s`、`--max-tracking-error`、`--max-command-step`。默认路径均为小幅、保守值。

## 3. load

默认只保持 ready 2 秒，不自动猜测大臂展姿态。需要其它姿态时显式给相对 ready 的标定百分点偏移：

```sh
uv run --locked python scripts/control_check.py load \
  --target ready \
  --target "left=shoulder_pan:+4" \
  --target "reach=shoulder_lift:-3,elbow_flex:-3"
```

每个目标生成 `move_out` → `hold_settle` → `hold` → `move_back`，除 `hold_settle_s` 外只统计 `hold` 段。
指标：

- `sag_mean_points`：held 段平均误差（实测 - 目标），逐轴及最大绝对值
- `drift_per_s_points`：hold 段误差线性斜率
- `oscillation_ptp_points`：hold 段误差峰峰值
- hold 跟踪误差 RMS/最大、move 段最大跟踪误差
- 供电最低电压/最大负载

目标从 ready 偏移计算后按标定范围留 20 刻度余量，超界或单步超限在启动前拒绝。

## 离线回归

```sh
uv run --locked python -m unittest discover -s tests -p 'test_response_check.py' -v
```

测试覆盖合成轨迹、相位/幅值/圆度/抖动、下垂/漂移/振荡、reset trace 解析、目标解析、
以及与假 `HardwareOwner` 的完整执行循环和按键中止（不访问串口）。当前没有真机验收记录；
第一次真机验证先用 `reset` 在已知安全姿态附近跑通并核对扭矩释放。
