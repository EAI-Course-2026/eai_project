# 环境安装（macOS）

本仓库只支持 **macOS** 上的控制与训练环境。Windows 安装脚本、CUDA-on-Windows 与 Conda 适配已于
2026-11-28 停用，相关入口从本文、README 与 CI 中移除；源码里少数平台兼容分支保留，但不再有维护与验收承诺。
历史记录见 [Conda 适配报告](reports/2026-10-22-conda-adapter.md) 与
[Windows 上位机麦克风验收](reports/2026-10-24-windows-agent-microphone.md)。

控制环境安装 PyPI 官方发布版 LeRobot **0.7.0** 与本仓库的 `lerobot_robot_scs215` 插件，
由根目录 `uv.lock` 固定；`scripts/check_env.py` 要求它来自包索引而不是 Git 检出。
训练环境安装同一个 **0.7.0**，由 `environments/training/uv.lock` 固定。
课程 fork 0.6.2（`6a07790`）不再被任何锁文件引用。
固定 **uv 0.11.7** 与 **Python 3.12**。依赖变更走项目文件、锁文件和 PR。

## 选择环境

| 任务 | uv 项目 / 解释器 | 计算 |
|---|---|---|
| 关节控制、上位机、NumPy FK/IK、黑球跟踪、离线测试 | 根项目 / `.venv/bin/python` | 原生 PyTorch 2.11.0；支持时用 MPS；不要求 NVIDIA CUDA |
| LeRobot 模型训练 | `environments/training` / `environments/training/.venv/bin/python` | 原生 PyTorch 2.11.0；NVIDIA 主机用该项目的 cu128 锁 |

两个项目各有独立锁文件和 `.venv`。训练项目安装 LeRobot 训练工具，不安装应用包，也不安装 SCS215 硬件插件。
根项目的
`training` 可选依赖组已移除，`uv sync --extra training` 不是训练环境安装命令。

## 命令规则

| 场景 | 命令 | 行为 |
|---|---|---|
| 日常控制、诊断、离线测试 | `uv run --locked ...` | 校验锁并同步本项目环境；锁过期会直接报错 |
| 首次安装或依赖/分支变更后 | `uv sync --locked` | 先安装提交记录的基线，再上硬件 |
| 训练命令 | `uv run --locked --project environments/training ...` | 只用独立训练项目及其锁 |
| CI 或已核验的固定硬件会话 | `uv run --no-sync ...` | 复用现有环境，不做同步 |

`--locked` 不会更新锁文件；`--no-sync` 不能证明现有环境与最新项目文件一致。硬件会话前先同步并核验环境，
完成之后再启用运动。扭矩释放类命令可在已核验环境中使用 `--no-sync`，避免安装过程耽误释放。
CI 有意保留 `uv sync --locked` 后接 `uv run --no-sync` 的两段式结构。
参见 [uv 的锁与同步说明](https://docs.astral.sh/uv/concepts/projects/sync/)。

## 首次安装

安装固定版本 uv（本机已有可跳过）：

```sh
curl -LsSf https://astral.sh/uv/0.11.7/install.sh | sh
uv --version
```

进入仓库根目录，安装并核验：

```sh
uv sync --locked
uv run --no-sync python scripts/check_env.py
uv run --no-sync python -m unittest discover -s tests -q
```

在编辑器中选择 `.venv/bin/python`。使用 `uv run` 不需要激活虚拟环境。
`--no-sync` 只在这一步刚完成同步时使用；日常开发按下表用 `--locked`。

## 训练环境

本机没有 NVIDIA GPU 时，只做软件安装核验：

```sh
uv sync --locked --project environments/training
uv run --locked --project environments/training python scripts/check_training_env.py
```

有 NVIDIA 主机时增加 `--require-cuda`，脚本会把小型矩阵乘法放在 `cuda:0` 上执行；CUDA 不可用或运算失败即报错。
它不移动机械臂、不打开相机、不训练模型、不上传数据。

单卡 ACT 训练示例（把 `TEAM/DATASET` 换成真实的 LeRobot 数据集）：

```sh
uv run --locked --project environments/training lerobot-train --dataset.repo_id=TEAM/DATASET --policy.type=act --policy.device=cuda --policy.push_to_hub=false --trackio.enable=false --eval_steps=0 --output_dir=outputs/train/act-first-run
```

只有 GPU 检查通过后再跑这一条。数据集特征、批大小、显存、视频解码和任务参数仍需实测；每次新运行使用新的输出目录。
该示例关闭模型上传、Trackio 和评测，也不触发机器人控制。训练工作在编辑器中选
`environments/training/.venv/bin/python`。LeRobot 0.7.0 的实验记录开关是 `--trackio.enable`，没有 `--wandb.*`。
新建 ACT 模型时会从 `download.pytorch.org` 下载一次 ResNet-18 预训练权重。

Mac 上实验性训练用同一项目，`--policy.device=mps`；MPS 覆盖范围有限，不能当成 CUDA 结果。

## 串口、键盘与预览

改本机配置前先列串口：

```sh
uv run --locked python -m serial.tools.list_ports
cp configs/hardware.example.toml configs/hardware.local.toml
```

把 `[serial].port` 设成检测到的 `/dev/tty.usbmodem*` 或 `/dev/tty.usbserial*`。摄像头编号和串口只写本机配置或命令行参数，
不提交；标定属于实体机械臂，换电脑不需要重做。先做只读检查：

```sh
uv run --locked python scripts/arm_serial.py inspect
uv run --locked eai-course fk --hardware --port /dev/tty.usbmodem000000000001
```

软件安装成功不等于硬件验收。同一串口只允许一个控制进程。

键盘与预览工具需要可交互桌面会话。视觉预览用 Tk/Pillow，因此保留 `opencv-python-headless`；
不要为了 `cv2.imshow` 再装一个冲突的 OpenCV wheel。检查预览依赖：

```sh
uv run --locked python -c "import tkinter; from PIL import Image, ImageTk; print('Preview imports OK')"
uv run --locked python -m tkinter
```

第二条会打开 Tk 演示窗口，关掉后再用 `uv run --locked eai-course vision --preview --camera-index 0` 做纯相机检测，
按需替换相机序号。省略 `--preview` 保持控制台检测；不加 `--execute` 不会打开电机总线。
macOS 需要在系统设置中给终端或编辑器授予「相机」权限，键盘监听还需要「输入监控/辅助功能」；
离线导入和 `--help` 不需要这些权限。

## 故障排查与验收

| 现象 | 检查 |
|---|---|
| uv 版本被拒 | 安装 0.11.7；不要用其他版本重生成锁文件来绕过 |
| `torch.version.cuda` 为 `None` | 选的是控制解释器；改用训练 uv 项目并重新同步其锁 |
| CUDA 可用但检查失败 | 核对 NVIDIA 驱动、解释器与 `nvidia-smi`，重跑 `--require-cuda` |
| Tk 缺失或预览打不开 | 用所选解释器核对 Tk，并在桌面会话中运行；控制台检测仍可用 |
| 串口访问被拒 | 关闭其他机器人进程，核对 `/dev/tty.*` 设备与转接头驱动 |
| FFmpeg 缺失 | 离线控制测试不需要该可执行文件；录制/训练视频数据集前单独核验 |

验收分级进行：软件安装与离线测试 → GPU 张量运算 → 小规模真实数据集训练 → 实机相机/键盘与当前标定检查。
上一级不能替代下一级。

## 已停用的路径

| 入口 | 状态 |
|---|---|
| `scripts/setup_windows.cmd` | 2026-11-28 删除；Windows 不再是支持平台 |
| `scripts/setup_training_windows.cmd` | 2026-11-28 删除；CUDA 训练改由 `environments/training` 锁 + `check_training_env.py --require-cuda` 承担 |
| `scripts/setup_conda.py` | 2026-11-28 删除；不再提供 Conda 适配，只用 uv |
| CI 的 `windows-latest` 与 CUDA 任务 | 2026-11-28 移除；托管检查只剩 `Offline tests (macos-latest)` |
