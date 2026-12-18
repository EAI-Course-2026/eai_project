# SO-101 抓放采集方案 v1

字段、指令、时间线和导出语义由 [SO-101 抓放数据契约 v1](pnp_dataset_contract.md) 定义。本页用于现场摆放、录制和复核。

本轮从空白采集会话开始。A、B、C 用同一个大长方盒，D 用同一支笔，分别放进长方盒和插入纸杯。全组共用顶视、腕部相机和同一机械臂起始姿态。先定好桌面区域、长方盒主位、纸杯主位与相邻位，再录第一条。50 条是每组的首轮示范配额，其中 D 的两种容器合计 50 条。

需要显式摆位的采集卡统一使用机械臂正前方和近左。正前方以已保留的 A-01 红块为参照，在 v1 metadata 中记作 `中间`。第二处是机械臂前方偏左、已确认可稳定抓取的近左位置。两处沿用同一盒位，各自允许小幅摆动。B 和 C 在这片工作区内按卡片改变物体相对布局。

## 采集卡

| 组 | 训练配额与摆放 | 模型指令 | 完成判据 |
| --- | --- | --- | --- |
| A | 50 条。先采红块 25 条，再采蓝块 25 条。每种颜色先采机械臂正前方 13 条，再采近左 12 条 | `Put the red cube in the box.` 或 `Put the blue cube in the box.` | 指定块稳定入盒，夹爪已脱离 |
| B | 50 条。25 对原位复位、换色的示范，其中 10 对红蓝分开、10 对加绿块、5 对红蓝靠近且可直接抓取。换布局时交换左右和远近 | 与 A 共用两条指令 | 指定块稳定入盒、夹爪已脱离，干扰块留在盒外 |
| C | 50 条。盒外 2、3、4 块分别 20、20、10 条，其中分别 4、4、2 条在盒内预放一块。换颜色与摆位，保留完整的连续抓放 | `Put all the cubes on the table into the box.` | 开拍时盒外的积木全部稳定入盒且夹爪脱离。盒内预置块不算新增 |
| D-box | 15 条。机械臂正前方 8 条、近左 7 条，覆盖容易对准和斜放的朝向。与纸杯组共用一部分笔的起始位置和朝向 | `Put the pen in the rectangular box.` | 笔完整进入盒内且夹爪脱离 |
| D-cup | 35 条。20 条杯位固定、笔易抓，10 条仍固定杯位、笔向左右两边斜放，5 条改杯到相邻位、笔回到易抓朝向 | `Insert the pen into the paper cup.` | 一端进入杯内，夹爪脱离后笔留在杯中，杯子直立 |

先验证从桌面夹起的笔能稳定转竖、对准杯口、下插、释放和撤离。纸杯组先录 5–10 条基础布局，合格的计入 20 条。如果部署时杯子固定在杯座，采集和评测共用相同杯座。如果部署时杯子自由摆放，记录杯子明显移位和翻倒。

训练配额共 200 条。留出采集卡另有 A、B、C、D-cup 各 10 条，D-box 6 条。使用区域内实际未录过的微摆位，B 的同一对仍在一个划分。留出示范用于数据检查，策略评测在这些配置或独立设置上闭环运行。

## 录制与命令

从仓库根目录执行。不同组反复使用同一个会话；按组自动读下一张卡。A、B、C、D-box、D-cup 都可单独启动。通用录制使用单独会话。

A 组的卡号用于追溯布局。现场以终端提示的颜色批次和区域为准。前面批次通过后，下一批次的待处理卡才需要处理。

```bash
uv run --locked python scripts/demos.py plan
uv run --locked python scripts/demos.py plan --group D-cup --split evaluation
uv run --locked python scripts/demos.py preflight --devices --dual-camera
uv run --locked python scripts/demos.py record --dual-camera --group B
uv run --locked python scripts/demos.py record --dual-camera --group B --split evaluation
```

在提示的场景摆放好物体后按 `r`。C 组每次开始抓下一块前按 `n`。纸杯组在笔离桌抓稳、笔端对准杯口准备下插时各按一次 `n`。任务完成后按一次 `m`，接着继续遥操把机械臂带回休息位。臂停稳后按 `s`；预览无误按 `k` 保留，重录按 `d`。纸杯组的 `m` 在松爪、笔和杯稳定、夹爪脱离后按。人工复位桌上物体、清空盒子或更换场景安排在 `s` 之后、下次 `r` 之前。

`m` 和 `n` 只打帧标记。臂归位由操作者遥操完成。漏标的成功回合仍可保留，下一张卡会继续推进。导出前用 `annotate` 补齐。中途退出留下待处理回合时，用 `keep` 或 `discard` 处理后继续这组。《[A/B 遥操](ab_teleop.md)》说明上扭矩、对齐、预览和退出。

```bash
SESSION=outputs/demos/so101-pnp-b-v1
uv run --locked python scripts/demos.py list --session "$SESSION"
uv run --locked python scripts/demos.py annotate EPISODE_ID
uv run --locked python scripts/demos.py annotate EPISODE_ID --preview-frame 111 --preview-frame 112
uv run --locked python scripts/demos.py annotate EPISODE_ID --stage-starts 0 112 --task-end 245 \
  --instruction 'Put the red cube in the box.' --instruction 'Put the blue cube in the box.'
uv run --locked python scripts/demos.py check --session "$SESSION"
```

上例的帧号来自一个两块示例，录制时按预览修正，也可以给 C 组填实际搬运顺序。缺少分段时，`--stage-starts` 一次按顺序提供各任务阶段的首帧并包含 0，`--task-end` 是首个归位帧。纠错用 `--recovery 38:62:missed_grasp` 记录动作恢复区间，也可重复传入其他区间。笔组可选填 `--pen-angle-deg`，角度使用同一个桌面坐标基准。

## 导出

`task` 在任务完成处截断；`fineart` 保留归位和子任务语言列。两版都保存项目 metadata，详见[数据契约](pnp_dataset_contract.md#项目-episode-metadata)。

```bash
uv run --locked --project environments/training python scripts/demos.py build \
  --session "$SESSION" --profile task --name task-v1 --repo-id local/so101_pnp_task_v1
uv run --locked --project environments/training python scripts/demos.py build \
  --session "$SESSION" --profile fineart --name fineart-v1 --repo-id local/so101_pnp_fineart_v1
```

先各录一条属于不同布局的训练和评估示范，检查两版导出，再批量采集。FineART 模型的单臂权重适配和真机表现需单独验收。归位版部署使用有归位要求的指令，或由上层单独发出归位命令。

可选的 A/B 组示教与自动归位见[预备位和空爪归位](pnp_ready.md)。默认仍手动归位。
