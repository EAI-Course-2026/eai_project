# B 臂遥操 A 臂与录制

徒手摆动零扭矩的 B。A 跟随关节变化，在自己的工位完成抓放。顶视相机对准 A 的夹爪、物体与容器。其他相机若加入，也应采集 A 执行任务的视角。

## 启动

在仓库根目录同步锁定的控制环境，然后启动。

```sh
uv sync --locked
uv run --locked python scripts/demos.py
```

本机设备登记在 `configs/hardware.local.toml`。确认 `[arms.arm_01]` 对应 A、`[arms.arm_02]` 对应 B，各自的串口和标定正确。退出占用两臂或相机的其他进程。程序默认列出相机供选择，选择 A 工位的顶视相机。可在本机配置记住设备名称、相机模式、任务和场景。

```toml
[teleop]
task = "Put the red cube in the blue box"
scene_id = "table-01"
action_hz = 15

[teleop.cameras.top]
# device = "顶视相机的设备名称"
width = 640
height = 480
fps = 60
```

`[teleop.cameras.top]` 默认按 640×480 请求 60 fps，数据采样为 15 Hz。相机若无法提供该模式，按实际支持的尺寸和帧率更新本机配置。添加其它视角时，为各路使用独立的 `[teleop.cameras.<名称>]`。关节遥操和 RGB 采集无需 B 侧相机或手眼标定。

## 接线检查

```sh
uv run --locked python scripts/demos.py preflight
uv run --locked python scripts/demos.py preflight --devices
```

第一条只检查两份标定和登记的串口节点，设备未接时也可运行。第二条在接齐后用只读连接检查两臂保持零扭矩，并从 A 工位相机取十个采样点，报告读取是否超过采样周期。它不生成示范，也不发送动作。

## 单键操作

| 状态 | 按键 |
|---|---|
| 已连接，A 尚未上扭矩 | `v` 核对 A 的实际取景。托稳 A、清空工作区后按 `e` 启用。 `q` 直接退出 |
| 就绪，A 保持姿态 | `t` 试跟随，不写示范。 `r` 开始一条。 `q` 结束会话 |
| 跟随中 | `s` 停止发送新目标。每条最长 60 秒 |
| 本条已停止 | `v` 看起、中、末三处画面。 `k` 确认任务成功并保留，`d` 移到可恢复的废弃区。两者都回到就绪 |
| 会话结束或跟随失败 | 托稳 A，按 `x` 释放扭矩并退出 |

打开预览后回到终端，单键立即生效。正常暂停会让 A 保持最后下发的目标。强制结束进程可能触发扭矩释放，现场要能支撑 A 并独立切断电源。跟随故障会停止发送新目标，当前录制标为不完整。故障处理后重新启动。

首次接线时先按 `t`，逐轴小幅验证方向和夹爪开合。每轮开始读取 A、B 当下姿态，按标定方向把 B 的关节位移换算为 A 的目标，夹爪用开度比例。开始前让 A、B 的夹爪都处于对应的开度。程序检查 A 单步变化、反馈、报警和期限，B 读取异常会终止跟随。确认 A 能稳定跟随并在自己的工位接触物体后再录正式示范。

## 检查与导出

录制默认保存至 `outputs/demos/ab-pnp/`。每帧保存 A 的 RGB 和关节状态、下发给 A 的目标及后续反馈。B 的状态带时间戳保留用于诊断。训练动作标签取自 A 已发送的目标。

用不同实际摆放录评估示范，例如运行 `uv run --locked python scripts/demos.py record --split evaluation --scene-id table-eval`。同一摆放的示范应留在同一个集合中。

```sh
uv run --locked python scripts/demos.py list
uv run --locked python scripts/demos.py check
uv run --locked --project environments/training python scripts/demos.py build
```

`discard ID` 可事后废弃，`restore ID` 可恢复。导出会拒绝活动集合中损坏、未保留或划分重叠的记录。输出目录已有数据时可用 `build --name dataset-r02` 另开版本。导出留在本机。更多训练入口见[策略指南](README.md)。
