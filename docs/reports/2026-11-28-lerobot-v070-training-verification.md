# 2026-11-28 LeRobot v0.7.0 训练验证（迁移第一阶段）

本文记录迁移第一阶段的软件与模拟结果：训练环境切到官方 LeRobot 0.7.0，读取 0.6.2 课程 fork 录出的数据集，跑通 CPU 短 ACT 训练和 checkpoint 重载推理。
第二阶段的 SCS215 控制与录制迁移、真机验收不在本文范围。未做外部审查。

## 条件

| 项 | 值 |
|---|---|
| 基线 | `develop` `6abc030`；任务分支 `agent/lerobot-v070-migration` |
| worktree | `local_artifacts/worktrees/lerobot-v070-migration`，独立根 `.venv` 与 `environments/training/.venv` |
| 录制环境 | 主 checkout 根环境：课程 fork 0.6.2，提交 `6a077907c7989635218969ee78f5436f8faec92b`，PyTorch 2.11.0 |
| 训练环境 | PyPI `lerobot 0.7.0`，`environments/training/uv.lock` 固定；PyTorch 2.11.0；无插件、无 feetech SDK、无 rustypot |
| 平台 | macOS arm64，uv 0.11.7，Python 3.12.13 |

## 数据来源：0.6.2 录制，0.7.0 读取

数据由现有模拟录制链路产生，证据等级为**模拟**：`tests/test_lerobot_plugin.py` 的 `SimulatedHardware` 接真实的 `lerobot-record` 循环、工厂和 CLI 解析，遥操端换成按时间变化的六关节动作，摄像头返回 48×48 RGB 图（红方块位置编码两个关节，蓝通道编码夹爪）。不开串口和相机。

| 项 | 值 |
|---|---|
| `meta/info.json` SHA-256 | `ecefa9cc303da82bfe6dcca4e7facde296eb46e9389d1c0d199f6b2bbd09e278` |
| 格式 | `codebase_version` v3.0，`fps` 30，3 个 episode × 90 帧 = 270 帧，`video=false` |
| 特征 | `observation.state`、`action` 各 6 维，键序 `shoulder_pan.pos, shoulder_lift.pos, elbow_flex.pos, wrist_flex.pos, wrist_roll.pos, gripper.pos`；`observation.images.front` 48×48×3 |
| 单位 | SCS215 校准后的归一化值：前五关节 ±40/25/20/30/45，夹爪 10..90 |
| 非零动作 | 270/270 帧 |
| 录制后扭矩状态 | 六个电机均为 0 |

用 0.7.0 训练环境运行 `python scripts/inspect_dataset.py <root>` 读取同一目录：特征、fps、帧数、每 episode 的动作范围和首帧动作与 0.6.2 读取结果逐项一致，图像以 float32 CHW、[0, 1] 返回。

## 训练与推理

```sh
uv run --locked --project environments/training lerobot-train \
  --policy.type=act --dataset.repo_id=local/simulated_scs215_062 --dataset.root=<数据集> \
  --dataset.episodes='[0,1]' --output_dir=<新目录> --policy.device=cpu \
  --policy.push_to_hub=false --trackio.enable=false \
  --batch_size=4 --steps=30 --save_freq=10 --log_freq=10 --num_workers=0 --seed=0
uv run --locked --project environments/training python scripts/verify_checkpoint.py \
  <checkpoint>/checkpoints/000030/pretrained_model <数据集> cpu 2
```

| 检查 | CPU | MPS | NVIDIA/CUDA |
|---|---|---|---|
| 数据读取（软件/模拟） | 通过 | 不适用 | 未跑 |
| 反向传播、有限 loss | 通过：step 10/20/30 的 loss 38.90 / 12.23 / 8.27，梯度范数 736 / 332 / 268 | 通过：10 步，loss 59.24 → 19.61 | 未跑 |
| checkpoint 生成 | 通过：000010/000020/000030 与 `last` | 通过：000005/000010 | 未跑 |
| 重载推理（留出 episode 2） | 通过 | 通过 | 未跑 |
| 推理耗时（含预处理） | 首帧 0.014 s，其后 0.008 s | 首帧 1.40 s，其后 0.007 s | — |

- CPU 训练 30 步约 6 步/秒，每步 0.16 s；整个命令 29 秒（含下载 ResNet-18 预训练权重）。
- 重载用 `strict=True`；234 个保存的张量与在线权重逐个相等。
- action chunk 形状 `[1, 100, 6]`，全部有限；三个不同输入的首步动作互不相同。
- 处理器语义：后处理结果与「原始输出 × std + mean」的最大差为 0.0000，关节顺序等于数据集的 `action.names`。
- 30 步模型的预测只粗略跟随状态（例如状态 -4.25 时预测 1.74），这里只验证链路，不评估成功率。

## 改动

- `environments/training/pyproject.toml` 与 `uv.lock`：`lerobot[training,core_scripts,smolvla,pi]==0.7.0`（PyPI），去掉 `lerobot_robot_scs215` 与 `feetech`。训练路径不导入硬件。
- `scripts/check_training_env.py`：要求 0.7.0 且不是 Git 安装；训练环境里出现控制应用、SCS215 插件或 feetech SDK 即失败。`tests/test_training_env.py` 同步。
- `training_recipe`（`policy/data/datasets.py`）：`--wandb.enable=false` 改为 `--trackio.enable=false`；设备由 `--device` 选择，默认 `cuda`。
- 新增 `scripts/inspect_dataset.py` 与 `scripts/verify_checkpoint.py`，在训练环境运行。
- 文档：README、`docs/environments.md`、`docs/architecture.md`、`docs/course/README.md`、`environments/training/README.md`。

根控制环境的锁、`scripts/check_env.py`、`policy/contracts.py` 的 `FORK_SHA` 和 `check_fork()` 在本阶段不变（第二阶段已改动，见[控制迁移验证](2026-11-28-lerobot-v070-control-migration.md)）。

## 未验证与后续

- 真实 episode：本机没有实录数据，等主工作线录到后用同一脚本补验。
- NVIDIA/CUDA：未跑。CI 只同步根环境，训练锁只在本机验证过。
- SmolVLA 与 π0.5 配方：基座 bundle 记录的是课程 fork，在 0.7.0 上微调未验证，配方输出里已注明。
- 新建 ACT 模型会从 `download.pytorch.org` 下载 ResNet-18 权重，离线主机需要预先放入 PyTorch hub 缓存。
- 第二阶段：SCS215 插件迁到可与 0.7.0 共存的传输层，标准 CLI 的模拟遥操、录制和异常退出回归，再交真机窗口验收。

原始日志与数据留本机：`local_artifacts/validation/lerobot-v070-migration/`。
