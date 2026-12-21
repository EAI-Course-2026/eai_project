# A 臂遥操 B 臂与录制

按冻结配额采积木和笔时，使用[抓放采集方案 v1](pnp_collection.md)的采集卡、标注和导出命令。

徒手摆动零扭矩的 A。B 跟随关节变化，在自己的工位完成抓放。顶视相机对准 B 的夹爪、物体与容器。其他相机若加入，也应采集 B 执行任务的视角。

## 启动

在仓库根目录同步锁定的控制环境，然后启动。

```sh
uv sync --locked
uv run --locked python scripts/demos.py
```

本机设备登记在 `configs/hardware.local.toml`。确认 `[arms.arm_01]` 对应 A、`[arms.arm_02]` 对应 B，各自的串口和标定正确。退出占用两臂或相机的其他进程。程序默认列出相机供选择，选择 B 工位的顶视相机。可在本机配置记住设备名称、相机模式、任务和场景。

```toml
[teleop]
leader = "arm_01"
follower = "arm_02"
task = "Put the red cube in the blue box"
scene_id = "table-01"
action_hz = 15
# 按实物方向配置当前 A/B 配对需要额外反向的关节。
# invert_joints = ["shoulder_pan"]

[teleop.cameras.top]
# device = "顶视相机的设备名称"
width = 640
height = 480
fps = 60
```

`[teleop.cameras.top]` 默认按 640×480 请求 60 fps，数据采样为 15 Hz。相机若无法提供该模式，按实际支持的尺寸和帧率更新本机配置。添加其它视角时，为各路使用独立的 `[teleop.cameras.<名称>]`。关节遥操和 RGB 采集无需 A 侧相机或手眼标定。

每路可设置 `rotation = 0/90/180/270`，表示写盘前顺时针旋转的角度，默认 0°。
`width` 和 `height` 填相机的原始采集分辨率，旋转 90° 或 270° 后写盘宽高互换。
同屏预览窗口里的旋转快捷键只影响该窗口。更改录制朝向后，用新的 `--session` 目录保持数据一致。

正式双视角采集使用独立会话。启动时核对顶视与腕部的设备名、写盘尺寸和方向，再用 `v` 看录制器自己的画面。

```sh
uv run --locked python scripts/demos.py preflight --devices --dual-camera
uv run --locked python scripts/demos.py record --dual-camera --session outputs/demos/ab-pnp-dual-formal
```

## 接线检查

```sh
uv run --locked python scripts/demos.py preflight
uv run --locked python scripts/demos.py preflight --devices
```

第一条只检查两份标定和登记的串口节点，设备未接时也可运行。第二条在接齐后用只读连接检查两臂保持零扭矩，并从 B 工位相机取十个采样点，报告读取是否超过采样周期。它不生成示范，也不发送动作。

单查 A 输入时，先正常退出其他控制器，然后运行 `uv run --locked python scripts/demos.py probe-leader`。脚本检查 A 六轴零扭矩，连续 15 秒显示肩抬、肘和夹爪的原始计数及归一化输入，同时显示 A 的 1 号舵机电压。手动轻摆关节，观察两组数值是否同步变化。可用 `--seconds 30` 延长，或按 Ctrl+C 提前结束。

如果某路暂时重复上一帧，录制会在当前周期内等新帧。到下一拍仍未收到时跳过当前采样位，下一拍重试。等帧期间仍可按 `s` 停止。原始帧序和 `control_slot` 可用于回查漏拍。

## 单键操作

| 状态 | 按键 |
|---|---|
| 已连接，B 尚未上扭矩 | `v` 核对 B 的实际取景。托稳 B、清空工作区后按 `e` 启用。 `q` 直接退出 |
| B 保持，等待对齐 | 手动把 A 摆到 B 对应的姿态和夹爪开度，保持不动并按 `a` 登记 |
| 已对齐，B 保持姿态 | `t` 试跟随，结束时显示耗时。 `r` 开始一条。 `a` 重新对齐。 `q` 结束会话 |
| 跟随中 | `s` 停止发送新目标。每条最长 60 秒 |
| 本条已停止 | `v` 看起、中、末三处画面。 `k` 确认任务成功并保留，`d` 移到可恢复的废弃区。两者都回到就绪 |
| 会话结束或跟随失败 | 托稳 B，按 `x` 释放扭矩并退出 |

打开预览后回到终端，单键立即生效。正常暂停会让 B 保持最后下发的目标。强制结束进程可能触发扭矩释放，现场要能支撑 B 并独立切断电源。跟随故障会停止发送新目标，当前录制标为不完整。故障处理后重新启动。

启动录制、结束一条以及保留或废弃后，终端显示当前录制目录和划分的累计进度。已录制总数包含已保存、已放弃和待处理记录。校验未通过或退出时未确认的条目留在待处理，试跟随不计入录制。重启后从磁盘恢复计数，也可用 `list` 查看两个划分的进度。

首次接线时先按 `t`，逐轴小幅验证方向和夹爪开合。`a` 用四次采样检查姿态稳定，登记两臂各自的当前参考。物理姿态是否对应由操作者确认。此后 `t` 和 `r` 共用这次参考，A 的关节位移按标定方向映射给 B，夹爪按开度变化映射。若暂停时 A 挪走，重启前把 A 移回与当前 B 对应的位置，或先手动摆好并重新按 `a`。跟随时前五轴直接下发最新的映射目标，夹爪使用下文的闭合与保持逻辑。映射目标超出 B 的标定区间时，日志注明被裁到边界的关节。B 的动作由驱动写入并回读验证。A 读取异常会退出跟随。确认 B 能稳定跟随并在自己的工位接触物体后再录正式示范。

## 夹爪跟随

闭合时，B 的夹爪目标最多比编码器位置多闭合 8 格。目标与反馈相差至少 5 格且约 0.2 秒内没有推进超过 2 格时，控制器转为保持，目标设为比当前反馈多闭合约 2 格。A 明显回开后，B 以当前开度为起点松开。再次合拢时恢复开度跟随。位置差和持续时间是接触判据，实际夹持力需要通过物体测试确认。

试跟随和录制的日志同时记录 A 的输入、B 的目标与反馈、夹爪状态、舵机负载读数和电压。先空夹确认正常开合，再用软物体确认夹住后继续捏 A 不会持续追紧、回开 A 时 B 能松开。

## 跟随速度检查

`t` 停止后报告 A 采样开始到 B 下发前、下发和寄存器回读、以及读完 B 反馈的 P95 耗时。行程裁剪量表示映射目标与标定内指令的差，写后即时反馈差用于观察响应。两者用归一化单位。每次试跟随把逐轴输入、目标和反馈写到会话的 `diagnostics/follow-*.jsonl`，中途停止或报错时也保留已采集的记录。

默认 15 Hz。想比较更新频率时，可以在 20 Hz 做一次空场对比。先验证该频率的只读采样，再按 `a`、`t` 看带动力跟随效果。采样时刻以本条开始时间为基准。若处理赶不上周期，跳过已经错过的采样位，下一拍读取 A 的当前位置。日志中的 `control_slot` 跳号可查到漏拍。

```sh
uv run --locked python scripts/demos.py preflight --devices --hz 20
uv run --locked python scripts/demos.py record --hz 20 --session outputs/demos/ab-20hz
```

不同采样频率用不同会话目录。对比试验中只按 `t`，确认跟随和时序后再录制。

## 检查与导出

录制默认保存至 `outputs/demos/a-b-direct/`。早期录制目录可用 `--session outputs/demos/ab-pnp` 读取。每帧保存 B 的 RGB 和关节状态、下发给 B 的目标及后续反馈。A 的状态带时间戳保留用于诊断。训练动作标签取自 B 已发送的目标。

用不同实际摆放录评估示范，例如运行 `uv run --locked python scripts/demos.py record --split evaluation --scene-id table-eval`。同一摆放的示范应留在同一个集合中。

```sh
uv run --locked python scripts/demos.py list
uv run --locked python scripts/demos.py check
uv run --locked --project environments/training python scripts/demos.py build
```

`discard ID` 可事后废弃，`restore ID` 可恢复。导出会拒绝活动集合中损坏、未保留或划分重叠的记录。输出目录已有数据时可用 `build --name dataset-r02` 另开版本。导出留在本机。更多训练入口见[策略指南](README.md)。

若保留时报告时序间隔超过两个周期，`check` 会离线复现报错，显示超限的帧编号和实测间隔。对应条目的 `frames.jsonl` 可用 `control_slot` 核对跳过的采样位。

## 策略部署

ACT 和 SmolVLA 默认使用 `configs/policy/b.hardware.local.json`，其中串口与标定必须和 `arms.arm_02` 一致。确认相机编号及方向对应 B。部署需要匹配 B 标定的模型清单和 `b-pilot-limits.local.json`。旧 A 工位的模型、动作上限和数据保留原有摘要。采集组 A/B 是任务组名，与机械臂角色无关。

放笔 D-box 任务使用 `scripts/deployment/pen_act.py` 和 `scripts/deployment/policy_deploy.py act ... --task pen`：

- `pen_act.py prepare-dataset --dataset <导出目录>` 校验 D-box 元数据并只用 train 回合重写 `meta/stats.json`。
- `pen_act.py limits --dataset <导出目录> --output <limits.json>` 按 train 帧的 `max |action - state|` 生成该任务的 pilot step limits。
- `pen_act.py manifest --dataset <导出目录> --checkpoint <pretrained_model> --output <manifest.json>` 冻结带 SCS215 单位、B 侧标定摘要和 `max_chunk_steps=chunk_size` 的 ACT manifest。
- `pen_act.py sample --dataset <导出目录> --output <sample.npz>` 从留出 evaluation 回合取中间帧，供 `policy_deploy.py act check/run --task pen` 离线预检与闭环评测使用。
