# eai_robot 源码导航

从要修改的行为找实现。根目录保留 `robot`。macOS Finder 双击启动器放在 [`scripts/launchers/`](../scripts/launchers/README.md)。脚本分组与替代命令见[迁移表](../scripts/README.md)。
`eai-robot`（兼容 `eai-course`）的子命令由 [cli.py](eai_robot/cli.py) 延迟加载。

| 问题 | 实现 |
|---|---|
| 动作字段、模型工件、观测 | [core](eai_robot/core/) |
| 串口、舵机通信与设备装配 | [hardware](eai_robot/hardware/) 与 [LeRobot 插件](../plugins/lerobot_robot_scs215/) |
| 标定读写、采样与拟合 | [calibration](eai_robot/calibration/)：含只读 workstation 配置与坐标变换；共享结果在[仓库根](../calibration/) |
| 关节映射、URDF、FK、IK、几何路径 | [geometry](eai_robot/geometry/) |
| 帧采集、检测、跟踪与图像目标 | [perception](eai_robot/perception/) |
| 姿态计划、笛卡尔目标、视觉控制律 | [control](eai_robot/control/) |
| 设备会话、Broker、关节执行与反馈 | [runtime](eai_robot/runtime/) |
| 只读 SDK | [Robot](eai_robot/robot/) |
| 双臂跟随、固定回位与采集 | [control](eai_robot/control/)、[data](eai_robot/data/) 和 [CLI](eai_robot/interfaces/cli/demos.py) |
| 视觉闭环 | [control/visual_servo](eai_robot/control/visual_servo/) |
| 模型推理、传输和策略执行门禁 | [policies](eai_robot/policies/) |
| 录制、数据集与评估 | [data](eai_robot/data/) |
| Agent 循环、模型通信、机器人能力与提示词 | [harness](eai_robot/harness/) |
| 命令、键盘、网页和 HTTP | [interfaces](eai_robot/interfaces/) |

## 依赖边界

- 入口负责组装。基础能力、运行时与技能不反向导入界面。读取标定结果、计算运动学时不启动设备。
- 视觉检测提供观测，控制律计算动作，技能组织闭环。保留现有混合工作流的文件边界，例如 [ball.py](eai_robot/interfaces/cli/visual_servo/ball.py) 也提供 vision 命令。
- Agent 的模型适配、通用循环、机器人装配分别在 `harness/model_io`、`harness/agents`、`harness/robot`。
- 桌面服务与策略执行仍有各自的设备生命周期。Ready 继续引用策略执行的 HardwareOwner。

旧导入请按[路径迁移表](../docs/source_layout_migration.md)更新。
