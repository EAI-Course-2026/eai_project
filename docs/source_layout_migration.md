# Python 源码路径迁移

下表省略 `eai_robot.`。脚本分组、替代命令与退役项见[迁移表](../scripts/README.md)。使用[源码导航](../src/README.md)定位实现。

| 旧路径 | 当前路径 |
|---|---|
| control.kinematics / control.execution | geometry / runtime.execution |
| vision | perception，保留原有二级模块 |
| applications.arm_broker / camera_broker | runtime.arm_broker / camera_broker |
| applications.desktop | service、camera 在 runtime，其余在 interfaces.desktop |
| applications.teleoperation | keyboard 在 interfaces.input，intent、dispatcher 在 skills.teleoperation，其余在 interfaces.cli |
| applications.tools | demos、demo_collection 在 skills.collection，其余在 interfaces.cli.tools |
| applications.visual_servo | shared_camera 在 runtime，cli、aruco_preview 在 interfaces.cli.visual_servo，其余在 skills.visual_servo |
| applications.agent | cli、configure、speech_cli 在 interfaces.cli.agent，提示词在 harness/prompts，其余在 harness.robot |
| policy.agents / model_io | harness.agents / model_io |
| policy.contracts / observations | core.contracts / observations |
| policy.data / inference | data / policies.inference |
| policy.execution | ready、pair_ready、reset 在 skills.ready，leader_follower、teleoperation 在 skills.teleoperation，runner、safety 在 policies.execution |

旧叶模块按需加载同一个实现，模块级状态和类型身份共享。URDF、提示词、供应商预设和页面资源在源码树有旧路径链接。
`teach_home` 由 runtime.execution.demo 提供，`load_intrinsics` 由 calibration.vision.intrinsics 提供。原命令模块仍导出这两个函数。相机与 Agent 共用 core.snapshot.Snapshot，原 episode 模块保留导出。

## 下一阶段审查

| 模块 | 分类 | 需要验证或处理 |
|---|---|---|
| hardware | 尚未实物验收 | 当前供电下的串口周期、负载与电压统计 |
| calibration | 已有能力 | 标定读写与拟合，复核长期漂移 |
| geometry | 能力缺失 | 任务姿态约束与夹指 TCP |
| control | 能力缺失 | 统一时间参数化、速度及加速度约束 |
| runtime | 逻辑缺陷 | 排查异常卸力、暂停回写、看门狗及多条设备执行路径 |
| perception | 尚未实物验收 | 方块顶视定位与腕部纠偏的跨位置验证 |
| skills | 能力缺失 | 接触判断、夹持与提起验证 |
| policies | 已有能力 | 复核动作块的时序和执行反馈 |
| harness | 已有能力 | 梳理工具发现、任务执行与能力边界 |
