# 架构与 LeRobot 接入状态

动作模仿、外部 LLM 工具调用与视觉语音交互的下一阶段设计见
[多模态 Agent 开发规划](agent_development_plan.md)。该方案保持六个一级能力目录，
区分决策方法与云端／端侧部署位置；文本 API 工具循环与 dry-run 已实现，见[运行指南](agent_runtime.md)。

下一阶段的 VLA 模型部署、观测/动作契约与推理执行方案见
[VLA 部署规划](vla_deployment.md)和[接续 handoff](handoffs/vla_next_session.md)。
`policy/` 与推理运行器现已实现，当前能力和未验收项见
[推理基础设施指南](policy/README.md)；早期规划中的“拟新增”表述应按该实现状态理解。

SCS215 适配维护在独立仓库 `EAI-Course-2026/eai_project`，以可安装插件
`lerobot_robot_scs215` 放在 `plugins/lerobot_robot_scs215/`。直接脚本、网页默认后端、
SO-101 机器人构造器和标准 LeRobot CLI 共用这个插件中的电机总线。

## 项目目标与三层边界

[项目定位](project_scope.md)确定自然语言任务交互、硬件能力边界与任务质量评测。
Agent 已参照 pi 分为 `policy/model_io`、`policy/agents`、`applications/agent`：模型 I/O、通用核心、机器人应用。
模型层统一消息/JSON/SSE/鉴权；核心管理会话、工具、事件和取消；应用声明能力并注入 prompt/技能。
详细依赖、生命周期和本轮 pi 快照见[三层说明](agent_layers.md)。

## 开发方向与推理归属

后续工作按[模型与规则控制、学习感知与决策](development_workstreams.md)两条主线推进，
保留共同 develop 与六个一级能力目录。精度、设备所有权和停止是共同契约。
仓库已有 `policy/inference` 的本地 VLA 与自有远端 HTTP 服务、`vision/perception` 的检测器接口。
现有 `policy/model_io` 负责文本 API、`policy/agents` 负责通用工具循环，`applications/agent` 装配机器人能力、prompt、输入与演练技能。
视觉/语音媒体、Omni 与实物技能会话仍待接入，不能把 dry-run 当作已统一硬件执行。
本地进程、自有远端、第三方托管 API 与外部权重/框架分别管理；
具体接口、错误和配置维度以[推理边界决定](inference_boundaries.md)为准。

## Python 包边界

当前源码收敛为六个一级能力目录，第二级按功能组织，详见
[`src/README.md`](../src/README.md)及[路径迁移对照](source_layout_migration.md)。
`applications/` 包含桌面、遥操作、视觉流程和命令工具；
`control/` 包含运动学、动作规划、在线执行和视觉控制律；
`calibration/` 包含舵机标定与相机/手眼接入；`vision/` 包含检测、跟踪与图案；
`policy/` 包含推理、策略执行与数据；`hardware/` 包含通信和机器人装配。

旧 `arm/`、`poses/`、`motion/`、`kinematics/`、`voice/`、`robots/` 一级包和转发文件已退出源码，
仓库调用方同步迁移。命令名仍为 `eai-course`，课程资料保持在 `docs/course/`。
运行时读取 `calibration/servo/results.py`，不加载标定采样流程；
插件保持独立安装，不反向依赖应用。目录整理没有把所有执行路径合并为同一个控制器。

```text
arm_lerobot.py / 网页 / demo / 姿态工作流
    → ArmController（0..1、归位、插值、反馈停止）
    → LeRobotBackend ──────────────────────┐
                                          │
运动学 FK/IK、键盘、视觉 / 标准 LeRobot CLI    │
    → SCS215SO101Follower（Robot 接口）      │
    → get_observation / send_action ───────┤
                                          ▼
                          SCS215MotorsBus（同一个类）
                              → eai_scs215（SCS 协议）+ pyserial → 舵机

arm_serial.py / 原生诊断选项 → SerialBackend → eai_scs215（同一份协议）→ 舵机
```

`eai_robot.hardware.robots.so101` 提供应用侧构造器，仍使用同一个注册插件，没有第二份通信或机器人实现。
原生后端保留作协议诊断与迁移对照；网页和 demo 默认选择插件。`ArmController` 仍负责
本项目的接管、归位与插值，插件 `Robot` 提供标准观测/动作接口。网页关节与末端控制
由单一硬件线程调度；应用 CLI 与标准 LeRobot CLI 各有进程生命周期。
同一串口同时只运行一个控制进程。

## 框架源码边界

控制环境与 `environments/training` 都安装 PyPI 官方发布版 **LeRobot 0.7.0**
（tag `410c095eacc0011d998a73383eb94abed2715af0`），由各自的 `uv.lock` 固定；只有控制环境
安装 `lerobot_robot_scs215` 插件。课程 fork 0.6.2（`6a07790`）自 2026-11-28 起不再被任何
锁文件引用，不编辑 `.venv/site-packages/lerobot`。仍停在 fork 的旧环境只作回退：
用旧版录出的数据集可被 0.7.0 读取，用 fork 训练的模型清单在 0.7.0 下拒绝加载。
控制环境与 CUDA 训练环境各有独立锁文件。

框架的 `register_third_party_plugins()` 自动导入插件，`RobotConfig` 注册
`scs215_so101_follower`，通用工厂创建插件 Robot。标准 `lerobot-calibrate`、
`lerobot-teleoperate`、`lerobot-record` 因此能调用同一适配层，无需改命令源码。
必须指定 `--robot.type=scs215_so101_follower`；内置 `so101_follower` 走框架自带的
STS3215 驱动，不认识 SCS215。

0.7.0 把 `FeetechMotorsBus` 变成 rustypot 驱动的废弃别名，其型号表没有 SCS215，也没有
可继承的寄存器序列化接口。因此插件自带独立总线 `SCS215MotorsBus`，只依赖 pyserial 和
随插件 wheel 发布的协议包 `eai_scs215`；寄存器访问不经过 rustypot 或任何舵机 SDK。
语义与 fork 版逐项一致：型号 1315、协议 1、1024 刻度、大端字节序、写入前丢弃输入残留、
无应答写以回读确认，归一化与符号编码在 0.6.2 与 0.7.0 两个环境下 624 个数值全部相同。
连接只读验证 ID、型号与 EEPROM 范围，不执行 STS3215 的 PID、模式、4095 刻度或
Homing Offset 初始化。日常控制和扭矩释放不解锁 EEPROM。

## 标定、动作与验收

共享文件仍为 `calibration/scs215_so101.json`，六关节范围仍为 `169..898`、`60..740`、
`196..772`、`67..681`、`47..974`、`239..640`。默认从仓库根目录解析，亦可传
`--robot.calibration_path`。机器人 `id` 标签不会另选个人 HF 缓存标定；显式使用
`calibration_dir` 时按目录与 `id` 选文件。

网页/直接控制使用六个 `0..1`，LeRobot 手臂关节使用 `-100..100`，夹爪使用 `0..100`。
这些是归一化目标，不是角度。最多 3 刻度的反馈漂移只用于接受自然停放位置；初始保持目标
始终限制在真实范围内，超出容差的观测会报错，不会悄悄裁剪为有效训练数据。

默认连接只读。标准 CLI 需要 `--robot.enable_motion=true`，直接 Python 调用
`enable_motion()`。启用前检查扭矩、报警、反馈并预写当前姿态；部分启用失败尝试释放每个
指定关节。退出只释放本次尝试启用过的扭矩，避免只读会话改变外部已有状态。

标准标定可以回读验证旧文件，或手动采样生成软件范围。新范围与 EEPROM 范围取交集，保留
已有方向；需要 `SAVE` 才替换文件，旧 JSON 与元数据备份。不会改 EEPROM 或硬件零点。
更改硬件限位仍使用明确的维护流程。重新标定会使旧 home 的标定绑定失效，需要重新示教，
并复核 FK/IK 物理对齐。

`max_relative_target` 超出时拒绝动作，不静默裁剪。0.7.0 的录制循环同样保存请求动作，
因此成功发送的动作必须与请求一致。位置限位与单步限制不能代替避碰验证。

| 层次 | 当前验收范围 |
|---|---|
| 直接通信、网页归位与停止 | 原有实物验证保留，离线回归继续覆盖 |
| 插件发现、配置、Robot 工厂 | 新进程自动加载与标准 CLI 路由有离线测试 |
| 标定、遥操作、录制 | 标准命令在模拟设备上运行；录制生成真实本地 RGB episode 文件 |
| 实物同步采集、策略回放 | 仍需小规模真实机械臂验收 |
| CUDA 训练与评估 | 仍需团队 GPU 与实物验证 |

示例见[插件指南](lerobot_plugin.md)，环境与迁移见[共享基线](course/README.md)。

## 上位机 FK/IK 与调度

启动仅加载配置、标定与起点文件并创建服务，连接请求才创建后端、ArmController
和硬件对象。串口候选来自系统枚举。当前姿态接管独立于归位/演示入口，先确认保持
目标，再启用扭矩。DeskCartesian 共用 SO-101 URDF、关节映射、NumPy FK、DLS
位置 IK 和直线规划。编码器经映射和 FK 得到 XYZ；XYZ 请求经整条路径预检、
IK 与范围检查生成 raw 目标，由同一个后端执行。夹爪保持原位，可单独点动。

连续输入采用会话与递增序号，300 ms 不续期即暂停保持。暂停保留扭矩，释放关闭
扭矩；硬件故障尝试释放。页面失焦/切换清除方向，需重新开启键盘。目标、编码器 FK
与跟随误差分别显示。第一版只约束位置，朝向可能变化，没有碰撞规划；FK 是模型
估算。详见[操作指南](experiments/scs215_desk.md)和[今日报告](reports/2026-10-02.md)。

## 仓库协作边界

应用与插件在本仓库统一维护；main 为默认集成基线，develop 为永久日常集成分支。**macOS 是唯一支持平台**（Windows/Conda 于 2026-11-28 停用），控制与训练环境由两套依赖锁表达，不复制平台源码分支。分支保护、CODEOWNERS、PR 与合并后检查、验收责任和临时分支清理见[协作规则](../CONTRIBUTING.md)。
