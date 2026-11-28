# LeRobot v0.7.0 控制迁移验证（第二阶段）

本文记录迁移第二阶段的软件与模拟结果：根控制环境与 SCS215 插件切到官方 LeRobot 0.7.0，标准 CLI 的
遥操、录制、异常退出与软件标定在模拟舵机链上回归。**未打开串口，未启用扭矩，未接相机；真机验收尚未进行。**
未做外部审查。第一阶段（训练环境与数据读取）见 [训练验证](2026-11-28-lerobot-v070-training-verification.md)。

| 项目 | 状态 |
|---|---|
| 基线 | `develop` `6abc030`，第一阶段提交 `4fc59b2` |
| 框架 | 控制环境与训练环境都是 PyPI `lerobot 0.7.0`（tag `410c095eacc0011d998a73383eb94abed2715af0`），无 Git 来源 |
| 舵机访问 | 插件 0.2.0：`eai_scs215` 协议包 + pyserial 3.5；无 feetech SDK，寄存器访问不经过 rustypot |
| 平台 | macOS arm64，Python 3.12.13，PyTorch 2.11.0 |

## 0.7.0 的破坏面

- `FeetechMotorsBus` 变成 59 行的废弃别名，父类是 rustypot 驱动的 `SerialMotorsBus`；没有
  `port_handler`、`packet_handler`、`model_*_table` 与 `_serialize_data`。原插件靠继承这些接口扩展 SCS215。
- rustypot 1.16.0 的二进制只有 STS 与 SMS 型号，没有 SCS215。
- `feetech` extra 改名为 `serial-motors`，不再带 feetech SDK。
- `Robot` 基类不再创建标定目录；插件在保存前自行创建。
- 插件发现仍按 `lerobot_robot_` 前缀导入；CLI 的关键字参数兼容；`record_ranges_of_motion` 在两个版本里都返回
  `(mins, maxes)`，标定流程无需改动。

## 传输方案

- 新增顶层包 `eai_scs215`（随插件 wheel 发布，只依赖传入的串口对象，不导入 lerobot）：组帧、校验、
  状态包解析、读、写、同步写。
- `SCS215MotorsBus` 改为独立类，不再继承框架总线。对外方法名与关键字参数保持不变：
  `connect/ping/read/write/write_verified/sync_write/sync_read/enable_torque/disable_torque`。
- 保留 `bus.port_handler`（`ser`、`is_open`、`clearPort()`、`closePort()`），应用的键盘、反馈、黑球、FK、
  笛卡尔规划和 runner 仍直接使用它。
- `eai_robot/hardware/drivers/scs.py` 变成同一份协议的 re-export；原生诊断路径仍不导入 lerobot，
  `test_plain_backend_never_imports_lerobot_or_sdk` 继续守护。
- 插件 wheel 只声明 `lerobot==0.7.0` 与 `pyserial>=3.5,<4`。

与 fork 版逐项相同的语义：型号 1315、协议 1、1024 刻度、大端双字节、广播 `0xFE`、每帧前清空输入、
无应答写以回读确认、连接只读校验（ID、型号、EEPROM 限位、标定不超限）、部分启用失败释放全部已请求关节、
`sync_read` 明确不支持。

**数值对照**：在 0.6.2 fork 环境（旧插件）与 0.7.0 环境（新插件）分别导出同一张网格——六关节 × 两种驱动
方向 × 41 个原始值与 11 个归一化值，共 624 对输入输出，加 20 个符号-数值编码值。两个 JSON 文件逐字节相同。

## 回归结果

`tests/scs215_sim.py` 提供协议级假舵机链：真实组帧与校验、状态包、静默舵机、拒绝写入、故障字节、
同步写丢失、拔线。测试只替换插件的 `open_serial` 工厂与相机构造，让总线、Robot 和标准 CLI 的真实代码
穿过这层模拟。

| 验收项 | 类别 | 结果 | 证据 |
|---|---|---|---|
| 新进程发现插件并经标准工厂创建 Robot | 软件 | 通过 | `test_fresh_process_discovers_installable_plugin_and_dynamic_factory` |
| 默认连接只读，不改变已有扭矩，不留串口 | 模拟 | 通过 | 写入列表为空；六路扭矩保持；端口关闭 |
| 连接只发身份与限位读取（6 关节 × 5 帧） | 模拟 | 通过 | 无写指令；帧集合等于型号、ID、两个限位 |
| 连接失败四种子场景（静默、错型号、错 ID、坏限位）点名关节并关端口 | 模拟 | 通过 | `RuntimeError('<关节>: …')` |
| 故障字节不重试，直接报错 | 模拟 | 通过 | 该舵机只收到 1 帧 |
| 静默重试后报 `ConnectionError`，消息含关节名 | 模拟 | 通过 | |
| 部分启用失败释放每个已请求关节 | 模拟 | 通过 | 含被舵机忽略的那次写入 |
| 释放遇单个关节失败仍继续并报告 | 模拟 | 通过 | 其余五路扭矩为 0 |
| 释放以回读确认；回读不符则不信任 | 模拟 | 通过 | |
| 超出标定范围的观测报错，不裁剪 | 模拟 | 通过 | |
| 归一化与共享标定一致 | 软件 | 通过 | 端点得 −100 / 100 |
| 相机失败时在使能前关总线 | 模拟 | 通过 | |
| 从不写 EEPROM，无 `sync_read`，目标越界拒绝 | 模拟 | 通过 | |
| 无应答写仍以回读验证 | 模拟 | 通过 | |
| 带应答写丢失舵机时报告，故障字节直接抛出 | 模拟 | 通过 | |
| `lerobot-calibrate` 校验当前文件，零写入 | 模拟 | 通过 | 标准 CLI 入口 |
| `lerobot-teleoperate` 真实循环并释放扭矩 | 模拟 | 通过 | 位置目标写入多于 6 次 |
| 遥操进程中途死亡，扭矩释放、端口关闭 | 模拟 | 通过 | |
| `lerobot-record` 保存本地 episode 与 RGB 帧 | 模拟 | 通过 | `info.json` 形状正确，parquet 落盘 |
| 录制抛错时释放扭矩 | 模拟 | 通过 | |
| 软件标定：备份旧文件、新建目录、取消不改文件 | 软件 | 通过 | 三项 |
| 旧 fork 与新总线、原生 `Bus` 的同步写帧逐字节相同 | 软件 | 通过 | `test_lerobot_and_plain_backend_produce_identical_sync_packet` |
| 旧 fork 读取 0.7.0 录制数据 | 软件 | 通过 | 见下节 |
| 视觉伺服、键盘、上位机、demo、策略执行器离线回归 | 软件 | 通过 | 全套 unittest |
| 插件 wheel 含两个包 | 软件 | 通过 | 本机 `uv build` |
| NVIDIA/CUDA | GPU | 未跑 | — |
| 真机：只读身份 → 单臂启停 → 视觉伺服 → 双臂跟随 → 完整 episode | 真机 | 未跑 | 等窗口 |
| B 臂适配器 | 真机 | 不在本次范围 | 由对方线实现 |

回归共 35 项（`tests/test_lerobot_plugin.py`）；全套 624 项通过，第一阶段是 604 项。

## 0.7.0 录制 → 0.7.0 读取与训练

用模拟舵机链和模拟 leader 走真实 `lerobot-record` 循环（控制环境 0.7.0）录出 3 个 episode，再用训练环境读取并训练：

- 数据：3 个 episode、76 帧、fps 30、48×48 RGB、`robot_type=scs215_so101_follower`，76 帧动作全部非零；
  `meta/info.json` 的 SHA-256 为 `2d20615de7ce159f2cb7ef75cce979d83148067159abecbdd9d30203230a6242`。
- 录制期间：位置目标写入 450 次，扭矩使能 6 路、结束释放 6 路，无 EEPROM 写入，循环结束时端口已关闭
  （写入日志取自同脚本的重复运行）。
- 训练环境 `scripts/inspect_dataset.py`：通过。
- CPU ACT 10 步（`batch_size=2`）：loss 59.64（第 5 步）→ 19.65（第 10 步），全程 14 秒，生成 `000005`、`000010`。
- `scripts/verify_checkpoint.py`：`strict=True` 重载，234 个张量逐个相等；chunk `[1, 100, 6]` 全部有限；
  后处理与「原始输出 × std + mean」的最大差为 0.0000；推理 0.007–0.011 秒。

这一组只说明 0.7.0 自己录制的数据能闭环，不是真机实录。0.7.0 的录制循环与 fork 一样保存**请求**动作，
所以插件「超出 `max_relative_target` 就拒绝、不裁剪」的规则继续成立。

## 框架来源的校验语义

`policy/contracts.py` 现在登记两个固定构建：课程 fork 0.6.2（`FORK_SHA`）与官方 0.7.0（`OFFICIAL_SHA`）。

- 新清单与训练基座 bundle 记录**当前安装的构建**。
- 旧清单（含 `configs/policy/fake.json`）保留 fork 来源，校验照常通过；用 fork 训练的 checkpoint 只在 fork
  环境下加载，0.7.0 下报「made with LeRobot 0.6.2」。没有验证过 0.7.0 能加载 fork 训练的模型，所以不放开。
- `check_fork()` 改名 `check_framework(sha)`；`policy doctor` 要求官方 0.7.0。
- `scripts/check_env.py` 要求 0.7.0 且非 Git 安装，出现 feetech SDK 即失败。

## 改动

- `pyproject.toml`、`uv.lock`：`lerobot[core_scripts,feetech]==0.7.0`，`lerobot_robot_scs215==0.2.0`，移除 Git 来源。
- `plugins/lerobot_robot_scs215`：新增 `src/eai_scs215/`，重写 `bus.py`，`robot.py`/`calibration.py` 两处适配。
- `src/eai_robot/hardware/drivers/scs.py` 变为 re-export。
- `src/eai_robot/policy/`：`contracts.py`、`runtime.py`、`artifacts.py`、`data/datasets.py` 的来源校验。
- `scripts/check_env.py`。
- 测试：新增 `tests/scs215_sim.py`；重写 `test_lerobot_plugin.py`；移植 `test_arm.py`、`test_course_integration.py`。
- 文档：README、`docs/architecture.md`、`docs/environments.md`、`docs/lerobot_plugin.md`、
  `docs/course/README.md`、`docs/course/CALIBRATION.md`、`docs/milestones.md`。

## 检查

| 位置 | 状态 |
|---|---|
| 本地：根环境 `uv sync --locked`、`check_env.py`、624 项 unittest、`check_repository.py` | 通过 |
| 本地：训练环境 `uv sync --locked`、`check_training_env.py`、`test_training_env.py`（9 项） | 通过 |
| PR CI | 见 PR |
| 合并后 CI | 未发生；合并由仓库所有者决定 |

## 真机验收清单（待窗口，本次全部未跑）

1. 只读身份：`lerobot-calibrate` 回车校验；核对型号 1315、ID 1–6、EEPROM 限位。
2. 单臂启停：`enable_motion` 预写当前姿态后上电，断开时六路扭矩回读为 0。
3. 视觉伺服、键盘、上位机各走一遍。
4. 双臂跟随（等 B 臂适配器）。
5. 完整 episode 录制，再用训练环境读取。

任何一步不符，回退到仍停在 0.6.2 fork 的旧环境（主 checkout 未改动的根 `.venv`），并保持本 PR 不合并。

原始日志与数据留本机：`local_artifacts/validation/lerobot-v070-migration/phase2-2026-11-28/`。
