<div align="center">

# RUA-101

**复旦大学 2026 年秋季学期具身智能引论课程项目**

*A Hierarchical Robot-Use Harness and Dual-Follower Teleoperation Pipeline on Low-Precision Arms*

[项目主页 ↗](https://eai-course-2026.github.io/eai_project/)　·　[中文交互式技术报告 ↗](https://eai-course-2026.github.io/eai_project/story/)　·　[离线演示](#离线演示)　·　[源码导航](https://github.com/EAI-Course-2026/eai_project/blob/develop/src/README.md)

[![main checks](https://github.com/EAI-Course-2026/eai_project/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/EAI-Course-2026/eai_project/actions/workflows/tests.yml?query=branch%3Amain)
[![develop checks](https://github.com/EAI-Course-2026/eai_project/actions/workflows/tests.yml/badge.svg?branch=develop)](https://github.com/EAI-Course-2026/eai_project/actions/workflows/tests.yml?query=branch%3Adevelop)

</div>

> 把蓝块放进盒子里。

人可以只说出目标，也可以握住一台机械臂，把动作做给另一台看。**RUA-101** 在同一张 SO-101 工作台上探索这两种教机器人的方式。

- **Robot-Use Agent Harness** 让模型在一个任务中反复看图、读取状态、编写 Python 程序并调用机器人接口。模型根据返回结果决定下一步，本地控制器负责把目标转换为关节运动。
- **双从臂遥操管线** 让两台同款从臂分别承担示教和执行角色，无需专用主臂。我们把执行臂的双视角图像、关节状态和实际发送的动作配对，用于训练 ACT 和微调 SmolVLA。

两条路线在一个问题上相遇：**哪些动作值得从示教中学会，哪些决定必须留给模型在现场做？**

## 系统架构

```mermaid
flowchart LR
    U[用户指令] --> M[多模态模型]
    M --> H[Python Harness]
    H --> G[观测与几何工具]
    G -->|图像、坐标与反馈| M
    H --> C[本地运动控制]
    C --> B[执行臂]
    B -->|相机与编码器| G
    A[手动示教臂] --> T[关节映射与跟随]
    T --> C
    T --> D[双视角示教数据]
    B -->|观测与反馈| D
    D --> P[ACT / SmolVLA]
    H -. 技能交接待验证 .-> P
    P -->|独立策略执行| C
```

**以一次抓放为例。** 顶视图给出蓝块的像素位置。已知物体高度后，几何工具可以把像素投影到对应平面，得到基座坐标。控制器检查目标和路径，执行后回读关节位置。最后还要重新观察盒子，才能判断蓝块有没有留在里面。

[交互架构图](https://eai-course-2026.github.io/eai_project/story/#guide) · [六轮抓放教学推演](https://eai-course-2026.github.io/eai_project/story/#walk) · [相机几何示意](https://eai-course-2026.github.io/eai_project/story/#inspect)

## 离线演示

以下命令和源码链接对应 [develop 分支](https://github.com/EAI-Course-2026/eai_project/tree/develop)。在 macOS 上使用 Python 3.12 和 uv 0.11.7，从仓库根目录运行。无需机械臂、摄像头或模型 API 密钥。

```sh
git switch develop
uv sync --locked
uv run --locked eai-robot agent --list-tools
uv run --locked eai-robot agent --demo
```

第一条 Agent 命令列出模型可调用的工具。第二条用脚本化模型在合成顶视图中定位蓝块，计算垫面上方 20 mm 处的坐标，再演练一次 `goto`。在终端中可以看到每轮调用、工具返回和最终的 `completed` 状态。

<details>
<summary>开发环境与离线检查</summary>

控制与训练使用独立的 uv 锁文件，均固定 LeRobot 0.7.0。控制环境额外安装本仓库的硬件插件。

```sh
uv run --locked python scripts/check_env.py
uv run --locked python -m unittest discover -s tests -q
uv run --locked python scripts/check_repository.py
```

训练或评测学习策略时再准备训练环境。

```sh
uv sync --locked --project environments/training
uv run --locked --project environments/training python scripts/check_training_env.py
```

[环境安装指南](https://github.com/EAI-Course-2026/eai_project/blob/develop/docs/environments.md) · [策略训练与推理](https://github.com/EAI-Course-2026/eai_project/blob/develop/docs/policy/README.md)

</details>

## 实验记录

### 示教回放｜保持不动能得几分？

我们采集了 **50 条**红、蓝积木入盒的成功示教，按完整回合划分为 42 条训练、8 条留出。在留出的 158 个窗口中，比较模型预测的六步动作与实际发送的目标。基线 Hold 将当前关节状态原样重复六步。

| 预测器 | 第一步 | 第六步 | 六步均值 | 夹爪变化窗口¹ |
| :--- | ---: | ---: | ---: | ---: |
| Hold | **1.51** | 2.94 | **2.23** | 3.01 |
| ACT · 10,000 步 | 2.14 | **2.51** | 2.32 | **1.79** |
| SmolVLA · 300 步 | 3.52 | 3.82 | 3.58 | 2.58 |

¹ 数值为平均绝对误差，单位是标定行程的百分点，越低越好。前三列统计六轴。最后一列只统计夹爪，选取首末步开度目标相差至少 2 个百分点的 46 个窗口。

短时间内关节变化很小，Hold 在六步均值上领先。到了第六步，或只看夹爪开合明显变化的窗口，ACT 更接近示教。两次模型回放均在 MPS 上离线完成，预测不会改变下一帧画面。

[交互曲线与评测口径](https://eai-course-2026.github.io/eai_project/story/#results) · [数据划分](https://github.com/EAI-Course-2026/eai_project/blob/develop/docs/policy/smolvla_pnp_a.md) · [统计复核脚本](https://github.com/EAI-Course-2026/eai_project/blob/develop/scripts/showcase/evidence.mjs)

### 真机与评测进展

| 问题 | 当前证据 |
| :--- | :--- |
| 双从臂示教能否训出高速局部策略？ | 14 条示范训练的 ACT（10k 步）在 MPS 提前两步预取 100% 命中，示教位 **9/9** 入盒（中位 11.53 s），偏移 3 cm **0/3**。[实测分析](https://eai-course-2026.github.io/eai_project/story/#policy-eval) |
| 把低刚度物理下沉 S0 并提供完整 Harness 能否跑通复杂桌面抓放？ | 固定 DeepSeek-V4.1-Flash（非对称绿块 + 黑胶带干扰物，900 s 硬时限）：纯关节 `Bare Raw I/O` **0/3**，完整 `RUA Full` 正式三点位 **2/3**（P01 501.5 s 单闭干净入盒、P03 单闭入盒但低撤拖盒、P02 门禁超时）；另录得绿块弹转 90° 后零样本改夹 40 mm 长边并自算 `--ratio 0.185` 解欠压入盒实录。[受控对照](https://eai-course-2026.github.io/eai_project/story/#trial) · [轨迹视频](https://eai-course-2026.github.io/eai_project/story/#rollout-gallery) |
| 整套工具能否跨模型、跨物体零样本迁移？ | GPT Astra (Codex CLI) 在标定就绪、无 5 V 供电中断的有效实验中取得 **SR 100%**（**4/4 实际入盒**：绿块 3/3、57 mm 薄壁黑胶带卷内孔对夹 1/1；其中严格零干预双路全录 2/2 均为单闭零重试，分别耗时 396 s 与 293 s）；另 3 局胶带均完成首次闭合抓起离垫，仅在抬升/释前触及 5 V 欠压保护边界。[跨模型与跨物体](https://eai-course-2026.github.io/eai_project/story/#cross-model) |
| S2↔S1 同回合交接、GUI 真机多局对照与 LIBERO 正式批次？ | 各自底座与离线回归已就绪，同回合动态交接、SkyDive GUI 真机多局实测与 LIBERO 正式 50 局仿真未验收（仅完成 8 局仿真冒烟）。 |

## 从哪里开始读代码

| 关注点 | 核心实现 | 使用指南 |
| :--- | :--- | :--- |
| 模型通信、任务会话与 Python 工具 | [Harness](https://github.com/EAI-Course-2026/eai_project/tree/develop/src/eai_robot/harness/) | [Agent 命令行](https://github.com/EAI-Course-2026/eai_project/blob/develop/src/eai_robot/interfaces/cli/agent/cli.py) |
| 顶视、腕视与坐标变换 | [感知](https://github.com/EAI-Course-2026/eai_project/tree/develop/src/eai_robot/perception/) · [标定](https://github.com/EAI-Course-2026/eai_project/tree/develop/src/eai_robot/calibration/) | [工作台坐标系](https://github.com/EAI-Course-2026/eai_project/blob/develop/docs/workstation.md) |
| 运动规划、设备服务与反馈 | [几何](https://github.com/EAI-Course-2026/eai_project/tree/develop/src/eai_robot/geometry/) · [控制](https://github.com/EAI-Course-2026/eai_project/tree/develop/src/eai_robot/control/) · [运行时](https://github.com/EAI-Course-2026/eai_project/tree/develop/src/eai_robot/runtime/) | [Robot SDK](https://github.com/EAI-Course-2026/eai_project/blob/develop/docs/robot_sdk.md) |
| 双从臂遥操与数据导出 | [数据管线](https://github.com/EAI-Course-2026/eai_project/tree/develop/src/eai_robot/data/) | [遥操录制](https://github.com/EAI-Course-2026/eai_project/blob/develop/docs/policy/ab_teleop.md) · [数据契约](https://github.com/EAI-Course-2026/eai_project/blob/develop/docs/policy/pnp_dataset_contract.md) |
| ACT 与 SmolVLA | [策略执行](https://github.com/EAI-Course-2026/eai_project/tree/develop/src/eai_robot/policies/) | [推理指南](https://github.com/EAI-Course-2026/eai_project/blob/develop/docs/policy/README.md) |
| SO-101 与 SCS215 硬件适配 | [LeRobot 插件](https://github.com/EAI-Course-2026/eai_project/tree/develop/plugins/lerobot_robot_scs215/) | [硬件登记](https://github.com/EAI-Course-2026/eai_project/blob/develop/docs/hardware.md) · [插件指南](https://github.com/EAI-Course-2026/eai_project/blob/develop/docs/lerobot_plugin.md) |

连接真机前，先核对本机设备配置、[标定文件](https://github.com/EAI-Course-2026/eai_project/blob/develop/calibration/README.md)和[固定起点](https://github.com/EAI-Course-2026/eai_project/blob/develop/docs/policy/pnp_ready.md)。日常控制通过 `./robot` 复用设备服务，同一串口只由一个进程持有。

---

[文档目录](https://github.com/EAI-Course-2026/eai_project/blob/develop/docs/README.md) · [脚本索引](https://github.com/EAI-Course-2026/eai_project/blob/develop/scripts/README.md) · [工作区约定](https://github.com/EAI-Course-2026/eai_project/blob/develop/docs/workspace.md) · [贡献指南](CONTRIBUTING.md)
