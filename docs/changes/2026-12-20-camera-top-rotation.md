# 顶视相机方向（2026-12-20）

操作者与 Agent 的顶视画面使用底座在下、前方在上的方向。Camera Broker 发布已旋转的图像及其 `rotation`，`./robot watch` 直接显示发布帧。SDK、CLI 与 MCP 跨视图传递像素时，用帧的旋转角换算至标定像素；CLI 与 MCP 在没有帧状态时读取 Broker 的配置。

| 流程 | 方向配置 |
| --- | --- |
| Camera Broker | `[camera_broker].top_rotation`，缺省沿用 `[teleop.cameras.top].rotation` |
| 遥操与示教 | `[teleop.cameras.top].rotation` |
| 相机标定 | 标定文件记录的原始像素坐标 |
| 独立预览 | `[[camera_preview.views]]` 顶视的 `rotation` |
| 策略部署 | 模型训练数据对应的方向，由部署配置的 `cameras.top.rotation` 指定 |

在 `configs/hardware.local.toml` 设置 Broker 的顶视方向，并保留遥操与示教各自使用的配置。此工位的 Broker 顶视方向为 180°。

```toml
[camera_broker]
top_rotation = 180
```

修改后重启 Camera Broker。对照数据来源配置策略方向。例如，抽查原始轨迹与派生的 180° 顶视版本，顶视帧正好相差 180°，腕视、状态和动作一致。已有数据沿用各自的方向。

离线覆盖 Broker 与示教方向独立、旁观使用发布帧和 0°／90°／180°／270° 像素转换。2026-12-20 的真机只读坐标换算记录见 [Robot SDK](../robot_sdk.md)。本次合版后的现场图像和策略输入待复验。
