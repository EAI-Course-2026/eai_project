# EAI 项目 · SCS215 / SO101

[![main checks](https://github.com/EAI-Course-2026/eai_project/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/EAI-Course-2026/eai_project/actions/workflows/tests.yml?query=branch%3Amain)
[![develop checks](https://github.com/EAI-Course-2026/eai_project/actions/workflows/tests.yml/badge.svg?branch=develop)](https://github.com/EAI-Course-2026/eai_project/actions/workflows/tests.yml?query=branch%3Adevelop)

这是团队的机械臂应用仓库：维护六关节 SCS215 通信、共享标定、上位机、正逆运动学（FK/IK）、末端控制、视觉与语音能力，以及标准 LeRobot 硬件插件。课程背景和交付文档放在 `docs/course/`。

**长期保留 `main` 和 `develop`。** main 是可复现的集成基线，也是默认分支；develop 承接日常集成。两者均通过 PR 和**一项**托管检查更新；审查按需进行，不设审批人数或 CODEOWNER 门禁。临时功能分支从 develop 创建。**macOS 是唯一支持平台**，Windows 与 Conda 路径已于 2026-11-28 停用；控制与训练环境用两个锁文件区分。完整规则见 [CONTRIBUTING](CONTRIBUTING.md)。

## 项目目标

把现有 SO-101 上位机发展为 **Robot Use Agent**。操作者用文字或语音交代任务，Agent 选择可用的操作技能，设备侧执行，界面展示进度、停止状态和验证结果。几何与视觉伺服、LLM 结构化动作、Code-as-Policy、ACT/SmolVLA 通过同一任务接口接入，沿用各自的动作表示与执行节奏。

先完成单臂固定工位抓放，再扩展场景与策略。绘图验证程序化技能，双臂接力与直接交接验证多设备协调。

[工程路线图](docs/development_workstreams.md) · [技能与执行契约](docs/robot_use_agent_contract.md) · [任务评测与 Episode](docs/robot_use_agent_evaluation.md)

## 当前能做什么

| 能力 | 已有验证记录 | 尚待验收 |
|---|---|---|
| 六关节通信、共享标定、当前姿态接管 | 读取 ID 和型号、人工核对范围并回读 EEPROM、双后端小幅同步动作、上位机普通控制反馈 | 全行程动力、负载、断电后的持久性 |
| 终端键盘末端控制 | 操作者已确认可移动；显示请求 TCP、编码器 FK 与关节误差 | 实际轴向、距离、模型零点的测量 |
| 上位机 FK/IK、单步/连续 XYZ、路径预览 | 离线回归与模拟页面验证 | 新版 GUI 末端实物验收；无碰撞规划，仅约束位置 |
| LeRobot 标定、遥操作、录制 | 插件发现、标准命令行模拟、本地 RGB 数据片段；0.7.0 实物读写、保持/释放与无相机录制 | 真机械臂与摄像头同步录制、回放 |
| 语音命令调度（可替换识别端 + 演练模式） | 7 条固定命令的解析、姿态计划、`stop` 抢占与 27 项离线回归；标准输入可接任意转写生产端；默认演练模式不打开串口 | 真机逐条命令验收、夹爪姿态记录、其他识别提供方接入与真实文本覆盖率 |
| ArUco 中央区域伺服 | 2026-10-18 腕部相机真机 10 次纠偏、27 步反馈确认 | 已有短程前伸日志；完整停靠、精密四角点及任意物体真机跟随待验收 |
| Agent 调用 ArUco 视觉伺服 | 2026-10-25 Windows 上位机语音输入、LLM 工具选择、共享相机、编码器确认回中与语音回复端到端通过 | 合并版 0.7.0 的视觉复验、完整抓放、持续语音双工 |
| 学习策略 | 模拟 RGB 数据完成 ACT CPU/MPS 短训和重载，已有本地与远端推理接口 | NVIDIA/CUDA、真实 RGB 示范及任务策略 rollout |

软件、模拟、GPU 和现场验收的细项见[当前集成基线](docs/milestones.md)。

## 首次安装

使用 **Python 3.12、uv 0.11.7**，安装方法见[环境指南](docs/environments.md)。从仓库根目录执行：

```sh
uv sync --locked
uv run --locked python scripts/check_env.py
uv run --locked python -m unittest discover -s tests -q
```

Windows 与 Conda 的安装入口已于 2026-11-28 停用，仓库只维护 macOS + uv 一条安装路径。

### 环境与计算后端

| 用途 | 项目 / 环境 | PyTorch |
|---|---|---|
| 机械臂、上位机、传统视觉、离线测试 | 根目录 / `.venv` | 原生 2.11.0，支持时可用 MPS |
| 模型训练 | `environments/training/` / 独立 `.venv` | 原生 2.11.0；有 NVIDIA 主机时走该项目的 CUDA 锁 |

训练环境的安装与核验：

```sh
uv sync --locked --project environments/training
uv run --locked --project environments/training python scripts/check_training_env.py
# NVIDIA 主机增加 --require-cuda；日常训练使用同一 --project 参数
```

控制环境与训练环境都锁定 PyPI 官方发布版 LeRobot **0.7.0**，各有独立锁文件；只有控制环境安装本仓库的 `lerobot_robot_scs215` 插件（自带 SCS215 总线与 pyserial 协议，不依赖舵机 SDK）。0.6.2 课程 fork 录出的数据集可被 0.7.0 读取，见 [v0.7.0 训练验证](docs/reports/2026-11-28-lerobot-v070-training-verification.md) 与 [v0.7.0 控制迁移验证](docs/reports/2026-11-28-lerobot-v070-control-migration.md)。应用代码在本仓库维护；安装时会自动获取固定版本的框架依赖，无需另外克隆协作者仓库。替换框架来源需要单独评审；当前不改变其仓库状态。根项目没有 `training` 可选依赖组。

日常命令使用 `uv run --locked`。拉取依赖变更或切换分支后，操作硬件前先运行 `uv sync --locked`。`--no-sync` 仅用于已经同步并核验过的固定环境，详见[命令规则](docs/environments.md#command-policy)。

## 连接自己的电脑

复制 `configs/hardware.example.toml` 为 `configs/hardware.local.toml`，填写 `[serial].port` 和本机 `[camera].index_or_path`。本机文件被 Git 忽略，不提交串口、摄像头编号、个人绝对路径或输出数据。机械臂标定按实体设备共享，换电脑不需要重新标定。见[标定契约](calibration/README.md)。

```sh
# 只读检查六轴 ID、型号、EEPROM 限位和当前位置
uv run --locked python scripts/arm_serial.py inspect
uv run --locked python scripts/arm_lerobot.py inspect
# 打开本地上位机，默认 http://127.0.0.1:8765/
uv run --locked python scripts/arm_desk.py
```

上位机启动时加载配置、标定和服务；点击连接后才创建串口后端和硬件对象。串口列表实时读取自系统，连接操作默认只读。点击「启用控制 · 保持当前姿态」后接管当前位置；普通关节控制与归位、演示入口相互独立，归位是可选动作。末端工作区显示编码器正运动学结果、单步或连续 XYZ 控制，以及整条路径预览；请求目标和反馈分开显示。暂停时保留扭矩；停止或释放时关闭扭矩。释放前先支撑机械臂。同一串口只运行一个控制进程。详细步骤与控制边界见[上位机操作指南](docs/experiments/scs215_desk.md)。

离线运动学与规划命令不需要打开硬件：

```sh
uv run --locked eai-course mapping
uv run --locked eai-course fk
uv run --locked eai-course plan --delta-mm 0 0 10
```

ArUco 视觉伺服可用 `uv run --locked eai-course visual-servo --image PATH_TO_IMAGE --marker-id 0`
演练简单版；`--mode ibvs` 加内参与标记边长可演练四角点控制。
增加 `--target object --roi X Y W H` 可用光流跟踪选定的有纹理物体。
该入口只输出相机运动建议，尚未接入机械臂执行，见
[视觉伺服分步实现](docs/course/aruco_visual_servo.md)。

2026-10-18另通过 `vision --profile configs/visual_servo/aruco_center_mvp.toml --execute`
完成中央区域真机MVP，日志记录10次纠偏；普通检测不加 `--execute`。
这与只读 `visual-servo` 演练入口不同，精密四角点和自动前进尚未验收。
源码已按六个一级能力目录和第二级功能组整理；旧 Python 导入路径需按[迁移对照](docs/source_layout_migration.md)更新。
参数和证据见[本轮报告](docs/reports/2026-10-18-visual-servo-round1.md)，
下一阶段见[精细伺服计划](docs/experiments/visual_servo_precision.md)。
离线复盘使用 `scripts/summarize_visual_servo.py --log LOG --output-dir OUTPUT`，不访问设备。

终端键盘控制使用 `uv run --locked eai-course keyboard --port PORT`，默认请求末端速度 50 mm/s，可用 `--speed-mm-s` 调整。明确确认后才会开始运动，图形上位机必须先断开连接。标准命令 `lerobot-calibrate`、`lerobot-teleoperate`、`lerobot-record` 使用 `--robot.type=scs215_so101_follower`；实际运动还需要设置 `--robot.enable_motion=true`。完整示例见[插件指南](docs/lerobot_plugin.md)。

键盘控制默认在起步和换向时用 0.15 秒加速，可用 `--ramp-s` 调整。运动中复用命令下发前的编码器读数，按跟随误差调整末端速度和关节分配。采样可加 `--trace outputs/keyboard/SESSION.jsonl`，记录按键、目标刻度和反馈。

按住 `C` 闭合夹爪。检测到接触后，状态栏显示 `HOLD` 并保持夹持。按住 `O` 张开并解除保持。夹爪可以和 XYZ 按键同时操作，默认速度为每秒 30% 标定行程。采样时同时记录夹爪的负载与电压。若实物装配的开合方向相反，启动时加 `--gripper-reversed`。

语音命令调度默认处于演练模式，只进行白名单解析、姿态规划和 `stop` 抢占，不打开串口：

```sh
uv run --locked eai-course voice --text "挥手"
uv run --locked eai-course voice --list-commands
```

识别文本通过标准输入逐行传入（每行是一条识别结果）；真机运动需要 `--enable` 并由操作者明确确认，
详见[语音命令调度](docs/course/voice/README.md)。

## 文本 Agent 与 API 配置

Agent 分为 `policy/model_io/`（OpenAI SDK 消息/工具、Chat/Responses、鉴权）、`policy/agents/`（会话/工具核心）和
`applications/agent/`（机器人能力、prompt 与输入装配），当前工具仅做 dry-run：

```sh
uv run --locked eai-course agent-config list
uv run --locked eai-course agent --list-tools
uv run --locked eai-course agent --demo
# 自选服务：配置 base_url/model，用 credential_env 指向 Key 环境变量
uv run --locked eai-course agent --provider-config configs/agent/provider.local.toml --text "演练站立"
```

配置示例、API Key 位置、逐行语音转写接入、实际支持与未验收范围见
[Agent 运行指南](docs/agent_runtime.md)和[多服务 API 配置](docs/agent_providers.md)。离线 demo 是固定 fixture，不是外部模型推理证据。
配置后使用 `eai-course agent-config probe --provider-config FILE --env-file FILE` 实际核验
JSON/SSE、多轮对话与只读工具闭环，见[API 验收](docs/agent_api_acceptance.md)。
语音主线优先云端 ASR/TTS，端侧作为独立可替换路径保留；当前已接入独立配置的百炼云语音薄适配。

上位机左侧「Agent」支持文字与按回合语音输入、云端 ASR/TTS、工具状态和停止。
运行 `uv run --locked --extra speech python scripts/arm_desk.py`，在页面「API 接入」分别配置
聊天、识别和合成服务；密钥仅存当前会话服务端内存，不需要编辑文件。详见
[上位机 Agent 使用手册](docs/desktop_agent.md)、[模型与百炼免费额度建议](docs/agent_models.md)
和[开发交接手册](docs/agent_handoff.md)。
普通启动的机器人技能仍仅演练；显式授权的真机模式只开放 ArUco ID 0 中央区域回中。
语音双工仍待接入；真实服务和真机边界见[云语音报告](docs/reports/2026-10-24-cloud-speech.md)
与[网页真机 Agent 报告](docs/reports/2026-10-25-web-hardware-agent.md)。

## 日常协作

```sh
git switch develop
git pull --ff-only origin develop
git switch -c codex/your-task
# 开发、检查、提交后推送此分支，创建目标为 develop 的 PR
```

当前仓库管理员为 `abraxas914`、`youzhaozhao`、`LiHuaZhenRen`，CODEOWNERS 仅用于按需审查与责任导航。GPU 与实物验收责任按每个 PR 指定，尚无已确认的固定负责人。作者提供证据；审查按需，维护者在必需 CI 通过后可自行合并，不需要 CODEOWNER 或另一人批准。阶段集成用 `develop → main` PR；main 紧急修复合并后必须同步回 develop。不直接推送受保护分支，不强推共享历史。

托管检查只有一项：`Offline tests (macos-latest)`，运行完整离线测试、环境核验和文档/策略一致性检查，约 4 分钟。它不要求分支先追上目标分支，落后的 PR 可直接合并。前端语法检查与 wheel 构建不再由 CI 覆盖，改动这两处时请在本地补跑（见 [CONTRIBUTING](CONTRIBUTING.md)）。功能分支通过拉取请求触发检查；推送至 main 或 develop 后还会再次检查。

仅在合并、无独有提交、任务结束且目标分支 CI 成功后清理临时分支。main、develop 与仍在使用的任务分支保留。远程维护配置记录在 [repository-policy.json](.github/repository-policy.json)，维护者可执行 `python scripts/check_remote.py` 核对实际保护规则（需要已登录 GitHub CLI）。

## 文件导航

文档按当前入口、规划和历史证据分层，先读[文档导航](docs/README.md)。
`docs/` 保存团队知识；[outputs](outputs/README.md) 只承接运行输出，验收后按[工作区规则](docs/workspace.md)归档。

源码各子目录的职责、兼容边界和新增能力的放置规则见
[`src/README.md`](src/README.md)。一级收敛为六个能力目录，第二级按实际功能分组；不同设备执行路径仍保留各自门禁。

ACT、SmolVLA、π0.5 的模型加载、跨机器推理、本地执行门禁与示范数据工具见
[推理基础设施指南](docs/policy/README.md)及[后续工作交接](docs/policy/next_session.md)。
ACT 已在 0.7.0 用模拟 RGB 数据完成 CPU/MPS 短训与重载。SmolVLA 的 MPS 动作块证据来自历史环境。本机任务适配、NVIDIA/CUDA 和自主实物执行待验。

**作业成品统一放在 `deliverables/`。** 第三次作业已提交的成品位于 `deliverables/assignment-03/2026-10-02-r01/`，报告、视频、固定源码和提交 ZIP 放在一起；旧版本放该作业的 `archive/`。目录指南提交 Git，作业正文、附件和 ZIP 保留本机。见[作业目录](deliverables/README.md)与[工作区规则](docs/workspace.md)。

| 路径 | 用途 |
|---|---|
| `src/eai_robot/applications/` | desktop、teleoperation、visual_servo、tools：用户流程与设备会话 |
| `src/eai_robot/calibration/` | servo、vision：舵机标定与相机/手眼接入 |
| `src/eai_robot/control/` | kinematics、planning、execution、visual_servo：计算目标到在线执行 |
| `src/eai_robot/vision/` | detection、tracking、targets：检测、跟踪与目标图案 |
| `src/eai_robot/policy/` | inference、execution、data：策略推理、执行与数据生命周期 |
| `src/eai_robot/hardware/` | drivers、robots：设备通信与机器人装配 |
| `src/eai_robot/cli.py` | eai-course 命令分派，用户命令与参数不变 |
| `docs/course/` | 课程说明、历史材料、作业迁移记录和验收文档 |
| `plugins/lerobot_robot_scs215/` | 可安装总线与 LeRobot Robot 插件 |
| `environments/training/` | 独立训练项目与 CUDA 锁文件 |
| `calibration/`、`configs/` | 共享标定、历史回执和本机配置模板 |
| `tests/`、`scripts/` | 离线回归、环境核验和操作入口 |
| `docs/reports/` | 按日期记录交付、证据、问题与验收范围 |
| `deliverables/` | 按作业、日期与修订号存放提交成品，正文与附件不上传 Git |
| `local_artifacts/` | 本机验收证据、历史快照、诊断和有生命周期的临时工作区 |
| `outputs/` | 程序生成的运行输出；需要长期保留的结果整理到成品或证据目录 |

- [协作与分支生命周期](CONTRIBUTING.md) · [代理工作约定](AGENTS.md)
- [架构](docs/architecture.md) · [硬件](docs/hardware.md) · [环境安装（macOS）](docs/environments.md)
- [策略推理基建](docs/policy/README.md) · [语音命令调度](docs/course/voice/README.md)
- [课程基线](docs/course/README.md) · [35 文件迁移清单](docs/course/COVERAGE.md)
- [2026-10-02 功能报告](docs/reports/2026-10-02.md) · [2026-10-03 仓库与 CI 修复报告](docs/reports/2026-10-03.md)

历史课程资料保留在 `docs/course/source/`，其中的旧安装命令不再作为当前入口。语音识别服务
由用户按设备和偏好选择；本仓库通过通用文本输入边界接收转写并进行白名单命令调度。
`edge_inference_lab` 是一个已验证示例，不是仓库依赖。当前能力与后续提供方接口设计见
[语音命令调度](docs/course/voice/README.md)和[语音架构说明](docs/course/voice/ARCHITECTURE.md)。项目整体开源许可证尚待团队选择；第三方资料
已有声明保持原样，上游贡献需另行准备许可和可复现实物证据。
