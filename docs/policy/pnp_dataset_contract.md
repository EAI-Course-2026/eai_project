# SO-101 抓放数据契约 v1

本契约适用于 `plan_id = "so101-pnp-v1"`、`schema_version = 1` 的采集和导出。冻结范围包括字段名、类型、维度、单位、指令、子任务边界和两种导出配置的语义。v1 后续可以追加合格回合、修正标注并发布新的数据修订版。字段、取值规则、输入视角、采样率或动作语义变更时，开新版契约和新采集会话。操作、摆放配额和命令见[采集指南](pnp_collection.md)。

## 任务登记表

`task_family` 标识要学习和评测的行为，`collection_group` 标识采集条件。给端到端策略的 episode 指令使用下列固定英文句子，包括标点。训练和部署使用各自导出配置对应的句子。

| `task_family` | `collection_group` | `task` 版指令 | 任务完成判据 |
| --- | --- | --- | --- |
| `cube_target_to_box` | `A`、`B` | `Put the red cube in the box.` 或 `Put the blue cube in the box.` | 指定颜色的块稳定在长方盒内，夹爪已脱离。在 B 中，干扰物留在盒外 |
| `all_cubes_to_box` | `C` | `Put all the cubes on the table into the box.` | 开拍时盒外的块全部稳定在长方盒内，夹爪已脱离。盒内预置块不计为新增 |
| `pen_to_box` | `D-box` | `Put the pen in the rectangular box.` | 笔完整留在长方盒内，夹爪已脱离 |
| `pen_into_cup` | `D-cup` | `Insert the pen into the paper cup.` | 笔的一端已插入，松爪、撤离后笔留在杯中，杯子直立 |

`fineart` 版去掉句末句号并接 `, then return the arm to its resting position.`。例如 `Insert the pen into the paper cup, then return the arm to its resting position.`。这个规则生成该版全部 5 条 episode 指令。C 的初始块数和 B 的干扰物数量在场景字段里表达。

## LeRobot 导出结构

使用官方 LeRobot 0.7.0，数据格式 `meta/info.json.codebase_version = "v3.0"`，`robot_type = "scs215_so101_follower"`，`fps = 15`。两路相机的写盘输出都是 **640×480 RGB**。下表是 `meta/info.json.features` 的完整项目输入契约，shape 按该文件口径书写。

| 字段 | dtype · shape | 含义 |
| --- | --- | --- |
| `observation.state` | `float32 · [6]` | 执行臂在本帧观测到的六轴位置，取原始记录的 `state` |
| `action` | `float32 · [6]` | 同一个采样周期内实际上发给 执行臂的六轴绝对目标，取原始记录的 `sent` |
| `observation.images.top` | `image · [480, 640, 3]` | 执行臂工位顶视，源名 `top`，RGB、HWC |
| `observation.images.wrist` | `image · [480, 640, 3]` | 执行臂工位腕部，源名 `wrist`，RGB、HWC |
| `timestamp` | `float32 · [1]` | LeRobot 的 episode 内时间，单位秒，`frame_index / 15` |
| `frame_index` | `int64 · [1]` | 本 episode 内 0 起算的连续帧号 |
| `episode_index` | `int64 · [1]` | 本次导出内 0 起算的 episode 编号 |
| `index` | `int64 · [1]` | 本次导出内 0 起算的全局帧索引 |
| `task_index` | `int64 · [1]` | 指向 `meta/tasks.parquet` 的指令编号 |
| `language_persistent` | `language · [1]` | 仅 `fineart`。每帧携带本 episode 的全部子任务起点 |
| `language_events` | `language · [1]` | 仅 `fineart`。v1 每帧固定为 `[]` |

两个六维向量的 `names` 均为 `shoulder_pan.pos`、`shoulder_lift.pos`、`elbow_flex.pos`、`wrist_flex.pos`、`wrist_roll.pos`、`gripper.pos`，顺序固定。单位为 `scs215_calibrated_percent`，前五轴的编码域为 `[-100,100]`，夹爪为 `[0,100]`。运动限位仍由实际标定和控制入口决定。目标、发送值、反馈分别留在原始记录，训练动作以发送值为准。图像的 `names` 是 `["height", "width", "channels"]`，帧图像按 LeRobot 的 `image` 类型存入 Parquet。

`frame_index` 对保留下来的观测连续编号。采集的真实时间和跳拍证据在原始 `frames.jsonl` 的 `captured_at`、`camera_times` 和 `control_slot`，用于检查采集质量。语言时间以导出的 `timestamp` 为准。

`meta/tasks.parquet` 保存 `task_index → task`。每条 episode 的逐帧 `task_index` 相同，LeRobot 加载时可由索引解析出 `task` 文本。索引按每次导出登记，可能随子集和顺序重排，跨导出使用指令文本或 `task_family`。跨导出追溯同一条录制使用 `source_episode_id`。

| 文件 | 用途 |
| --- | --- |
| `data/chunk-*/file-*.parquet` | 逐帧特征、索引和该配置的语言列 |
| `meta/episodes/chunk-*/file-*.parquet` | LeRobot 管理的 episode 长度、任务及切片位置 |
| `meta/info.json`、`meta/stats.json` | 标准特征说明、版本、尺寸和统计 |
| `meta/eai_episodes.jsonl` | 一行一个导出回合，保存项目级任务、场景、结果与标注 |
| `meta/eai_provenance.json` | 保存导出配置、划分、标定摘要和原始日志指纹 |

## 项目 episode metadata

`meta/eai_episodes.jsonl` 使用 UTF-8。下表字段在两个配置均必填。整数为 JSON 整数，帧号及数量为非负。

| 字段 | 类型与固定取值或语义 |
| --- | --- |
| `schema_version`、`plan_id` | int `1`、string `so101-pnp-v1` |
| `source_episode_id` | string，`<原采集会话目录名>/<原录制 ID>` |
| `episode_index` | int，本次导出内部编号，与 LeRobot 一致 |
| `split` | string，`train` 或 `evaluation` |
| `slot` | string，采集卡编号，例如 `B-01`、`D-cup-01`，在组和划分内唯一 |
| `collection_group`、`task_family`、`task` | string，按任务登记表及导出配置 |
| `scene_id` | string，采集卡的场景 ID。B 组一对换色记录共用一个 ID，其余每卡一个。配对与场景整体划入同一 split |
| `scene` | object，下表按组定义 |
| `recorded_frames`、`exported_frames` | int，分别为原始完整录制帧数和此配置实际导出的帧数 |
| `outcome` | object，`success: true`、`task_end_frame_exclusive: int`、`targets_placed: int`。导出只收操作者确认成功的回合。A、B、D 的完成数为 1，C 的完成数为起始盒外块数 |
| `segments` | array，每段为 `{"frames":[start,end],"kind":string,"instruction":string}`。区间使用原始帧号，`kind` 为 `manipulation` 或 `arm_return` |
| `recoveries` | array，每条为 `{"frames":[start,end],"reason":string}`，空数组表示未标记恢复段。原因可写 `missed_grasp`、`dropped_pen`、`rim_contact` 等简短文本 |

`scene` 按采集组取以下字段。表中组内字段均必填，只有 `pen_start_angle_deg` 可省略。

| 适用组 | 字段与值 |
| --- | --- |
| 全部 | `container_id: string`，D-cup 为 `paper_cup`，其余为 `rectangular_box`。`container_pose_id: string`，`primary`，D-cup 换杯位档使用 `adjacent` |
| A | `target_color: string` 为 `red` 或 `blue`。`target_zone: string` 为 `近左`、`近右`、`中间`、`远左`、`远右` |
| B | `target_color: string` 为 `red` 或 `blue`。`pair: int` 为 1 起算的配对号。`layout_pair_id: string` 等于 `scene_id`。`difficulty: string` 为 `spaced`、`green_distractor` 或 `near_distractor`。`distractor_count: int` 依次为 1、2、1 |
| C | `cubes_on_table_at_start: int` 为 2、3 或 4，统计盒外块。`cubes_in_box_at_start: int` 为 0 或 1 |
| D-box、D-cup | `pen_id: string` 为 `pen-01`，`target_zone: string` 使用上面的桌面区域名。`pen_angle_band: string` 在 D-box 取 `easy` 或 `oblique`，在 D-cup 取 `easy`、`oblique_left` 或 `oblique_right`。可选 `pen_start_angle_deg: number`，范围 `[-180,180]`，俯视从桌面的向右方向到笔尖指向的有向角，朝桌面远侧为正 |
| D-cup | `variation: string` 为 `baseline`、`pen_angle` 或 `cup_position`，分别对应基础布局、改变笔朝向、改变杯位 |

桌面区域字段保留上表的 v1 取值词表。当前工作台使用 `中间`（机械臂正前方）和 `近左`，实际布局配额见[采集指南](pnp_collection.md#采集卡)。

原始 episode 的 `collection.json` 保存版本、卡片、划分、场景和未加归位后缀的 `task`。顶层 `instructions` 是采集卡的默认操作阶段指令。`markers` 有 `key`（`n` 或 `m`）和 `frame`（int）；审核用 `annotation` 固定阶段起点 `stage_starts`、对应指令 `instructions`、完成边界 `task_end_frame_exclusive` 和可选的 `recoveries`。原始录制尚未打完标时可以缺少 `markers` 或 `annotation`。导出前需要完整有效的 `annotation`。

`meta/eai_provenance.json` 固定包含 `schema_version: 1`、`export_profile: "task" | "fineart"`、`manifest_fingerprint`、`calibration_sha256`、`state_units`、`action_units`、`split` 和 `episodes`。摘要是十六进制 SHA-256 字符串。这里两个单位字段都取同一标定单位。`split` 包含 `train`、`evaluation` 两个整数数组，用本次导出的 episode 编号引用，互斥并覆盖全部记录。`episodes` 每项为 `{"index":int,"journal_sha256":string,"frames":int}`，其中摘要取原始 `frames.jsonl`，`frames` 取实际导出帧数。训练使用 `split.train`。

## 时间线与语言

所有项目标注使用 0 起算的左闭右开帧区间 `[start,end)`。操作阶段从 0 开始，严格递增，覆盖至任务完成边界。以 `T = task_end_frame_exclusive` 表示首个归位帧，以 `F = recorded_frames` 表示完整录制的帧数。要求 `2 ≤ T < F`。

| 区间 | 内容 |
| --- | --- |
| `[0,T)` | 从执行任务到物体已满足成功条件、夹爪脱离。中途纠错发生在这里 |
| `[T,F)` | 人工遥操机械臂回休息位，到臂停稳。该段 `kind=arm_return`，指令为 `Return the arm to its resting position.` |
| episode 之间 | 操作者摆放物体、清空容器或复原布局。在下一条的 `scene` 记录其开拍状态 |

| 组 | `manipulation` 子任务定义 |
| --- | --- |
| A、B、D-box | 一段，沿用本回合的基础指令 |
| C | 一块一个子任务。按实际抓放次序标首帧。默认句式为 `Put the {ordinal} cube in the box.`，其中 `ordinal` 依次取 `first`、`second`、`third`、`fourth`。如果从录像能无歧义地指认目标，可改用 `Put the {color} cube in the box.`，颜色词为 `red`、`blue`、`green` |
| D-cup | 固定三段。第 0 帧 `Pick up the pen.`；笔离桌且抓稳时 `Turn the pen upright and align one end over the cup opening.`；笔端对准且开始下插时 `Insert the pen and release it.` |

两种导出均保留项目侧完整分段，`task` 只导出 `[0,T)` 且不生成语言列；`fineart` 导出 `[0,F)`。例如一条 C 组录制，首块从 0 开始，第二块从 112 开始，245 开始归位，最后一帧编号 289，则三段分别为 `[0,112)`、`[112,245)`、`[245,290)`。两种导出的 `exported_frames` 分别为 245 和 290。

`fineart` 中每个已标阶段导出一条语言记录。字段固定为 `role: string = "assistant"`、`style: string = "subtask"`、`content: string`（阶段指令）、`timestamp: float`（复制该段首帧的 LeRobot episode 时间戳）、`camera: null`、`tool_calls: null`。整组按开始时间排序并广播给同回合每一帧。有效子任务是当前时刻已开始的最近一段。恢复段另存在项目 metadata，保留该段原来所属的操作目标。

### 完整记录示例

下面是上面两块入盒示例的 `task` 版 episode metadata。示意帧号不作为固定时间长度。

```json
{
  "schema_version": 1,
  "plan_id": "so101-pnp-v1",
  "source_episode_id": "so101-pnp-v1/example-episode",
  "episode_index": 0,
  "split": "train",
  "slot": "C-01",
  "collection_group": "C",
  "task_family": "all_cubes_to_box",
  "task": "Put all the cubes on the table into the box.",
  "scene_id": "so101-pnp-v1-train-C-01",
  "scene": {
    "container_id": "rectangular_box",
    "container_pose_id": "primary",
    "cubes_on_table_at_start": 2,
    "cubes_in_box_at_start": 0
  },
  "recorded_frames": 290,
  "exported_frames": 245,
  "outcome": {"success": true, "task_end_frame_exclusive": 245, "targets_placed": 2},
  "segments": [
    {"frames": [0, 112], "kind": "manipulation", "instruction": "Put the red cube in the box."},
    {"frames": [112, 245], "kind": "manipulation", "instruction": "Put the blue cube in the box."},
    {"frames": [245, 290], "kind": "arm_return", "instruction": "Return the arm to its resting position."}
  ],
  "recoveries": []
}
```

## 预采验收与变更

正式铺开前，用一条训练布局和一条独立评估布局检查真实的两路视角、任务边界和归位。两种导出使用同一批源录制时，可以通过 `source_episode_id` 逐条对照。检查两版 feature 集合、指令解析、长度、帧号和 `fineart` 的首帧时间戳。之后每次导出运行采集指南里的 `check` 和对应 `build`。已导出的数据修订可保留；下一次导出用新目录。任何兼容性变更另开契约版本。
