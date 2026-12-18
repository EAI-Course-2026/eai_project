# A 组 SmolVLA 微调和推理

A 组含 50 个成功抓放回合。红、蓝各 25 条，每色正前方 13 条、近左 12 条。每个颜色 × 摆位组合留出 2 条，得到 42 条训练和 8 条离线评估。留出数据来自同一真实工位。普通 `task` 版截到积木稳定入盒、夹爪离开，动作标签取 A 臂实际发送的六轴绝对关节目标。

## 数据集和基座

从项目根目录运行。在本机可直接使用已导出的目录；到另一台环境用 Hub 下载。

```bash
REPO=abraxas417/so101-pnp-a-20261202-r01
DATA=outputs/demos/so101-pnp-v1/a-task-20261202-r01
uv sync --locked --project environments/training

# 从私有 Hub 拉取时使用已经登录的 Hugging Face 账号
uv run --locked --project environments/training hf download "$REPO" \
  --repo-type dataset --revision v3.0 --local-dir "$DATA"

# 换机器且本地还没有基座时运行
uv run --locked --project environments/training python scripts/policy.py fetch \
  --model lerobot/smolvla_base --revision d9f33c94a60fb382c90da2164c96845bd955e28 \
  --directory checkpoints/smolvla_base --weights
```

重建本地数据集时，采集器保留原始录像的 `train` 注册；导出指明新拆分。训练和评估的最终 episode ID 以 `meta/eai_provenance.json` 为准。`prepare-dataset` 按训练集重算归一化统计并生成数据卡。首次发布使用私有仓库，脚本在上传前核对可见性，并在上传后回读元数据。

```bash
uv run --locked --project environments/training python scripts/demos.py build \
  --session outputs/demos/so101-pnp-v1 --profile task --holdout-per-stratum 2 \
  --name a-task-20261202-r01 --repo-id "$REPO"
uv run --locked --project environments/training python scripts/deployment/smolvla_pnp.py prepare-dataset --dataset "$DATA"
uv run --locked --project environments/training python scripts/deployment/smolvla_pnp.py publish \
  --dataset "$DATA" --repo-id "$REPO"
```

## 微调

```bash
uv run --locked --project environments/training python scripts/deployment/smolvla_pnp.py train \
  --dataset "$DATA" --repo-id "$REPO" --device mps --smoke \
  --output outputs/train/smolvla-a-smoke

RUN=outputs/train/smolvla-a-r01
uv run --locked --project environments/training python scripts/deployment/smolvla_pnp.py train \
  --dataset "$DATA" --repo-id "$REPO" --device mps --steps 300 --batch-size 2 --output "$RUN"
```

冒烟命令用 2 条训练回合做 1 个更新并保存 checkpoint。正式命令用划分中的 42 条回合，从冻结的 SmolVLA 基座微调。Mac 首轮用 300 步和 batch 2 测实际耗时与显存占用，再决定是否扩大训练预算。视角按顶视、腕部传入，各自在数据和 checkpoint 里沿用原始键。模型训练 chunk 维持基座 50 步，推理每次提供前 6 步。训练目录和具体 checkpoint 留在本机。

## 第二轮训练与对照评测

第二轮从 `000300` 加载模型权重，重新初始化 AdamW 和余弦学习率计划。原计划已经在第 300 步降到 `2.5e-6`。第二轮使用同一数据和划分、batch 4、峰值学习率 `3e-5`、采样种子 43，追加 5,700 次更新。新目录中的步数从 0 计，每 1,000 步和最终步保存一份 checkpoint。曲线使用累计步数。

```bash
DATA=outputs/demos/so101-pnp-v1/a-task-20261202-r01
REPO=abraxas417/so101-pnp-a-20261202-r01
NEXT=outputs/train/smolvla-a-r02-b4
LOG=local_artifacts/tmp/pnp-collection-v1/smolvla-a-r02-b4-6000.log
mkdir -p "$(dirname "$LOG")"

uv run --locked --project environments/training python scripts/deployment/smolvla_pnp.py train \
  --dataset "$DATA" --repo-id "$REPO" \
  --init-checkpoint outputs/train/smolvla-a-r01/checkpoints/000300/pretrained_model \
  --device mps --steps 5700 --batch-size 4 --learning-rate 3e-5 \
  --save-every 1000 --seed 43 --output "$NEXT" > "$LOG" 2>&1
```

曲线脚本依次回放累计 300、1,300、2,300、3,300、4,300、5,300 和 6,000 步的权重。每份权重使用相同的 8 条留出示范、观测起点和推理随机种子。训练结束后运行，或加 `--wait` 等待当前这轮结束。

```bash
uv run --locked --project environments/training python scripts/evaluation/smolvla_pnp_curve.py \
  --run "$NEXT" --train-log "$LOG" --total-steps 6000 \
  --output outputs/policy/smolvla-a-r02-b4-6000-curve
```

`curve.png` 绘制训练 loss、六步整体动作误差、夹爪变化窗口误差和运动方向一致率。`curve.json` 保存汇总值和各 checkpoint 的报告链接。留出回放用于模型选择，真机抓放需单独验收。MPS 上训练与 HTTP 测速分开运行。

## 一键部署与评测

评测任务是**把指定色的单个方块放进 A 组原位的长方盒**。桌面每次只摆一个方块。
两种摆位共用同一条颜色指令，方块位置由相机画面提供。盒内稳定且夹爪脱离即完成。
轮次间由人清空盒子并复位桌面和机械臂。

| 摆放 | 发送给模型的指令 |
| --- | --- |
| 蓝块正前方（数据中记作中间） | `Put the blue cube in the box.` |
| 蓝块近左 | `Put the blue cube in the box.` |
| 红块正前方 | `Put the red cube in the box.` |
| 红块近左 | `Put the red cube in the box.` |

从仓库根目录执行。已有 bundle 可直接进入回放。评测入口会启动本机 HTTP 服务，
为当次运行随机生成 token 并传给客户端，退出时关闭服务。输出使用新目录。

```bash
uv run --locked --project environments/training python scripts/deployment/smolvla_pnp.py prepare-inference \
  --dataset outputs/demos/so101-pnp-v1/a-task-20261202-r01 \
  --checkpoint outputs/train/smolvla-a-r01/checkpoints/last/pretrained_model \
  --output outputs/policy/smolvla-a-r01

uv run --locked --project environments/training python scripts/evaluation/smolvla_pnp_eval.py replay \
  --output outputs/policy/smolvla-a-r01-eval-001
```

### 离线留出回放

读取训练时留出的 8 条原始示范和各自真实指令。每 10 帧回放一次，另加末尾完整动作窗，
以及夹爪开合指令变化幅度最大的两个方向的窗口。每次以当前帧的双相机、关节位置和任务文本
预测从当前帧开始的 6 个关节目标，与随后 6 帧的示范发令比较。全部窗口都落在示范内。
`report.json` 按回合和颜色 × 摆位报告平均绝对误差、逐轴和逐步误差、有效移动方向、
夹爪明显变化时的误差以及 HTTP 时延。误差单位为标定百分点。
对照组在每一步都保持当前关节位置。逐请求状态、示范目标和预测写在 `predictions.jsonl`。

离线误差衡量示范动作复现；物体入盒、释放和成功率在闭环阶段计分。

### 真机只读评测

当前硬件评测只接 B。上面的 A 臂历史模型用于离线回放。下列命令需要先准备标定摘要与 B 一致的数据集、模型和对应的评测配置。退出遥操、上位机和相机预览，核对 B 工位的顶视与腕部相机，将 B 支撑在 A 组起始姿态。
脚本自动从录制配置生成设备配置，为四种场景依次显示摆放和指令，按回车才开始该场景 5 秒的读取。
每轮结束释放串口及相机，下一轮可以摆放方块。控制环境仅读取设备，预测由训练环境的本机 HTTP 服务完成。

```bash
uv run --locked --project environments/training python scripts/evaluation/smolvla_pnp_eval.py shadow \
  --output outputs/policy/smolvla-a-r01-shadow-001
```

每个场景的设备日志保存在 `case-N/`，文本日志含第一步关节目标和推理用时。
汇总 `report.json` 记录每个场景的请求数、P95 和电机写入次数。
已确认摆好的场景可用 `--case blue-front`、`--case blue-left`、`--case red-front`
或 `--case red-left` 单独跑，需指定新的输出目录。
只读 HTTP 请求超时设为 1.5 秒。SmolVLA 的异步播放时序见 [RTC 动作队列离线检查](README.md#lerobot-rtc-动作队列的离线检查)。

### 闭环抓放评测

在真实双相机输入、标定、指令和动作范围验收通过，执行时序经过验收，
且操作者确认停止与支撑条件后，按[有限 rollout 流程](README.md#真实观测与执行)开始动作。
首先每种组合试跑 1 次。试跑通过后，四个组合各做 5 次正式评测，交错顺序，每次清盒并从同一姿态开始。
人工记录摆位、指令、是否抓稳、是否掉落、是否稳定入盒且夹爪已经脱离、耗时和停止原因。
把每组合的成功次数与总次数分别报出，再汇总 20 次的成功率。任何门禁触发都算该次失败并记录原因。
