# 交接｜用 dsh Headless 跑 SO-101 六局配对预实验

更新于 2026-12-20 18:29（上海）。目标是把真实官方 Coding Agent 接入现有评测器。用户要求优先打通 dsh，直接沿用两份 CLI 提示词和 `./robot`。保留直接 API 路径作独立基线。当前用户额度不足，先完成不计费工作，付费测试和真机局次按现场可用额度与操作者到位情况推进。

## 运行入口

当前命令、安装、回位与恢复流程见 [DeepSeek 蓝块入盒预实验](../deepseek_pilot.md)。上游 Broker 状态和扭矩需要现场读回。以下保留 2026-12-20 的开发与验收记录。

## 初次交接时的观察（后续进展见验收更新）

| 项目 | 已观察到 | 还需要证明 |
|---|---|---|
| 官方 dsh | 本地 npm @deepseek-ai/dsh 0.3.0-rc.4，headless、workspace-write、approval-policy never、JSON 输出可用。通过自定义 DEEPSEEK_BASE_URL 转发至官方 Messages，实际请求模型 deepseek-flash | 当前版本返回的是别名。记录实际版本证据，不推断永久锁定 1214 |
| 工具与计量 | 默认 headless 曾暴露 24 个工具并多发一次无工具请求。精简补丁实测仅 bash 和 read_image，固定文件任务两次请求、两条 step_end，共 1201 + 1272 = 2473 Token | 未证实桌面 minimal 的持久 Shell 等价性，也未覆盖失败、重试和上下文压缩计量 |
| 真机通路 | 新服务启动后，真实 dsh 在项目根通过 bash 执行 ./robot state，返回 B 臂真实关节和扭矩状态 | 第一次是本地固定工具事件。第二次官方 Flash 只选择命令，转发层精确匹配后构造工具事件，末轮本地确认，未把反馈交回模型。两次都未形成真实多轮闭环 |
| API 参考实现 | 正式 --smoke api 用模拟相机、合成红圆和真实模型，shell → read_image → 正确回答，共 1677 Token。直接 API 关闭 thinking，每响应上限 4096 | 此结果不能代替 dsh 读图、真机移动或抓取 |
| 测试 | 新增 9 项通过，包含临时 Shell、假 Broker、六局调度、恢复与判分。仓库检查通过 | 前一次全库 921 项中 ACT test_prefetch_uses_aligned_actions_or_replans_after_a_miss 两个子例遇到 int 与 Mock 比较错误。这个全库数字早于最后两项新增测试。复跑并区分其他并行改动；无 PR 或合并后 CI |
| 真机 | 用户报告桌面客户端曾通过服务驱动机器人。本轮只有只读 CLI 通路实测 | dsh 连续读图、运动、跨 TTL 续租、停机、六局均未验收。当前真机成绩为空 |

## 文件导航

- [A 组](../../src/eai_robot/harness/prompts/tasks/cli_ablation_minimal.md)、[B 组](../../src/eai_robot/harness/prompts/tasks/cli_ablation_rua.md)、[任务与成功条件](../../src/eai_robot/harness/prompts/tasks/blue_cube_pnp.md)。读取现有 text 代码块，每局只替换租约占位符。不要混入内部 Python Agent 六段提示词、预设抓取脚本、坐标、示范或原始标定。
- [入口](../../robot) → [评测器](../../src/eai_robot/interfaces/cli/deepseek_pilot.py)。重点看 prompt、control、home、preflight、agent_turn、episode、live、report。当前支持独立选择 `--engine dsh|api`，以及 `--live`、`--resume`、`--check`、`--smoke` 和预览。
- [命令门控](../../src/eai_robot/interfaces/cli/pilot_gate.py) 在每局临时工作目录生成同名 ./robot 客户端，Unix socket 传递 argv，宿主持有真实租约并复用 [CLI 的解析和 dispatch](../../src/eai_robot/interfaces/cli/robot.py)。按组校验、独立 things.json、复制 JPEG 和标注至局内。保留动作原有单位、参数、回执和保护。工作目录本身无法隔离任意 Shell。
- [dsh 补丁](../../configs/eval/dsh-minimal.yml)、[现有 dsh 探针](../../src/eai_robot/harness/eval/dsh.py)、[直接 API 参考](../../src/eai_robot/harness/eval/deepseek_api.py)、[回归](../../tests/test_deepseek_pilot.py)、[旧操作说明](../deepseek_pilot.md)。harness 包不能反向 import interfaces，编排与 CLI 门控留在 interfaces。
- 本机忽略目录 `local/dsh-pilot/` 有 npm 安装、package-lock.json、broker_check.py 和 flash_state.py。前者固定命令、无付费；后者会收费。两者只说明协议，不能改成接受任意 Shell 的中继。源码在 node_modules/@deepseek-ai 下，重点看 dsh-headless/src/json-stream.ts、startup.ts、dsh-web-app/presets/minimal.patch.yml、dsh-sandbox-local/src/profiles.ts。此前 Node 24.21.0 能运行简单任务但低于包声明要求，桌面自带 Node 加载 npm 原生模块失败。先核对实际 Node 和依赖，不改已安装框架。凭据只从已配置环境或官方凭据读取，不打印、不复制进工作目录。

## 关键判断

独立 Broker 解决串口和相机占用。当前阻塞发生在命令执行之前。probe_dsh 先调用外层 sandbox-exec，再测试内层 sandbox-exec，实测 sandbox_apply: Operation not permitted，退出 71。它甚至还没调用 ./robot。此前自动审批拒绝去掉外层保护后让模型任意执行 Shell，理由是可读取或外传本机文件。保留最小权限，不采用全权限模式，不用代理绕过审批。

先分开验证三件事。第一，项目根原生 ./robot 能被 dsh 读到，已验证 state。第二，独立工作目录的 ./robot 入口能否保留相同语义、读图和鉴权。第三，能否把 A/B 工具隔离落实到宿主。dsh 的 workspace-write 主要约束写入，不能证明禁止读取其他目录。正式局只有在验证 Agent 不能直接读取仓库、标定、凭据、历史缓存或绕过入口直连 Broker 后开放运动。保留自主编程和 Python/OpenCV。若本机无法同时满足，保留受限验证结果，明确缺口，切勿把 API 结果标成 dsh。

## 原实施计划（历史）

### 1. 离线先完成引擎选择和协议验证

- 提议统一入口增加 `--engine dsh|api`。现有默认行为保持兼容，正式开跑显式选 dsh。将引擎参数从 main 经 live、episode 传给 agent_turn，沿用 run(work, task, deadline, log) 契约。按引擎拆分 preflight 和 Token 聚合，不在一局中静默换引擎。
- 把固定探针与真实任务分离。当前 relay 限制 8 次请求，当前 probe_dsh 校验 result.txt，使用 communicate 等结束才解析。这些只适合探针。真实适配器持续读取 JSONL、并行排空 stderr，及时报告工具失败、授权请求和卡住。不要记录思维链或原始凭据。每局独立进程、DSH_HOME、cwd、缓存、session ID，stdin 关闭，不传 --session-id。超时和取消应清理进程组与残留任务，先关命令入口并处理在途动作。
- 使用固定事件和假 Broker 测试连续 state、look、读图、允许的动作、A 越权、旧局 token、服务重启、超时、断点恢复、请求缺 usage、异常进程退出。未返回完整用量时标记 usage_complete=false，不能拿 0 补齐。记录 provider、engine、实际模型、thinking、dsh 版本、补丁和 prompt 摘要。dsh 用 step_end.usage.totalTokens，直接 API 用 usage.total_tokens，分别保留原始 usage；不要重复累加缓存。
- 先验证单层权限设计。例如独立低权限执行账户或受限执行环境只挂载本局目录与授权入口，宿主只暴露按组校验的命令服务。具体技术取决于本机可用能力和审批。用无敏感内容的哨兵文件做读写隔离测试。验证套件工具入口、Python、OpenCV 和 read_image 都能工作。

### 2. 小额端到端读图，保持扭矩关闭

- 先合成图片，再接真实相机。固定只读允许列表，按 state → look top → read_image → look wrist → read_image → look top → read_image 执行。记录真实工具事件与返回路径、相机角色、run、seq、rotation、时间戳。第二次 top 的 seq 应递增，检查文件在 Agent 视角可读，模型确实收到图像并能描述变化。不要把本地路径字符串当视觉输入。
- 分别测试 B 的 capabilities、find、segment、things、measure、to-world、to-pixel、goto --dry-run。默认本地 OpenCV 可按颜色处理蓝块和白盒，开放词汇需另配服务。测方块顶面用 20 mm，垫面用 0，顶视旋转按帧元数据处理。确认 A 调同类工具被拒且没有 Broker 动作写入。
- 真实模型必须拿到工具反馈再决定后续行为。固定事件、模拟响应和由脚本生成的收尾都单独标注。初次真实探测限制请求数并审计每次 usage。若 dsh 无人值守或用量仍不可靠，按用户偏好保留 API 主基线，dsh 独立对照。

### 3. 租约与实物验收

- 先用假时钟跨越 300 秒，再真机验证调度器 acquire ds-eval、heartbeat、release。现有 control 默认每 min(15, TTL/3) 秒续租，state 不续租。确认同一服务 run 与同一租约越过 300 秒仍有效，旧 token 在下一局被拒。长等待可由宿主执行，不消耗推理额度。禁止抢占已有租约。
- 核对工作区、空爪、相机方向与供电。复用现有 enable 和 home，核对 Ready 实际反馈。先让 dsh 在独立验收任务下通过入口做可达预检，再做净空内的小幅单轴动作、状态复读、双视复拍、夹爪、暂停及回位。记录目标与回读、动作方向、负载、电压、状态和扭矩。避免固定坐标或盲目重复小步。不要将验收动作塞入正式提示词。
- 600 秒到点立即拒绝新动作。检查 Ctrl-C、API 断线、续租失败、硬故障和在途动作。先停发并确认保持，不自动释放扭矩，不自动清故障。复核现有 episode 在 timeout 后会继续 home 的分支，只有已确认可回位、空爪且路径安全时才能回位；状态不明或仍夹物时停批。release 只归还控制权。结束核对扭矩，托稳后由操作者按 x 卸力。

### 4. 六局实测与交付

- 三个起点按 P01 A/B、P02 B/A、P03 A/B。首次登记三个顶视起点，叠加标记只显示给人。每局全新会话，600 秒包含推理和动作，复位与人工时间另计。操作者只摆块、确认结果。配对起点和模型预算不变。
- 每局保存初图、复位前末图、命令与反馈、模型结论、人工判分、用量、耗时、结束原因。完成条件是释放蓝块、夹爪退开、重新顶视确认稳定在白盒内。人工 S/F/I 分别代表成功、失败、无效。保留未判、故障和重复尝试；按引擎与起点分组，禁止跨引擎恢复或配对。只有同起点双方有效才计入配对成功率，另列总尝试数和各类无效原因。
- 完成后提供一条经实测的运行命令、恢复命令、实际报告路径和剩余限制。正式实验规模待六局后讨论，20 局只是曾举例。不要用模拟结果替代物理成功率。

## 2026-12-20 验收更新（已打通真机前置链路，待操作者到位跑六局）

- **已改文件**：`src/eai_robot/harness/eval/dsh.py`（单层 deny-default Seatbelt 包裹官方 `dsh --profile headless --patch configs/eval/dsh-minimal.yml --permission-mode danger-full-access --approval-policy never --json`，私有 Messages 中继保留唯一 `deepseek-flash`、`bash`/`read_image`、实时 JSONL 读取与进程组清理、`model_request`/`completion`/`tool_call`/`tool_result` 记录）、`src/eai_robot/interfaces/cli/deepseek_pilot.py`（`--engine dsh|api`、引擎隔离 `batch.json`/`report.json` 与跨引擎 `--resume` 拒绝、按引擎聚合用量及 `cache_read_tokens`/`cache_write_tokens`、`usage_complete` 严格校验、`confirm_home` 回位前人工确认、进程组停止后再 pause）、`src/eai_robot/interfaces/cli/pilot_gate.py`（修复 `goto --dry-run` 只读预览不需要 episode token / lease）、`tests/dsh_fake.py`、`tests/test_deepseek_pilot.py`、`docs/deepseek_pilot.md`。
- **软件 / 模拟**：
  - `uv run --locked python -m unittest discover -s tests -p test_deepseek_pilot.py -q`：**16/16 通过**（3.981s，真实 `dsh` + 假模型服务端 + 假 Broker：连续 `state`/`look top`/`look wrist`/`read_image`、A 组拒越权、旧 token 拒绝、`stop` 杀进程组、TTL 续租、跨引擎拒恢复、缺失 usage 标 `usage_complete=false`、`broker_offline` 锁门）。
  - 全量 `unittest discover -s tests -q`（941 项）：除并行改动既有的 ACT `test_policy.py::test_prefetch_uses_aligned_actions_or_replans_after_a_miss`（`int > Mock`，2 项 error）及修复前新增 `goto --dry-run` 断言过严（已修并复跑 16/16 通过）外全部通过。
  - `uv run --locked python scripts/check_repository.py`：通过。
  - **PR / 合并后推送 CI**：未提交、未推 PR（保留原工作区）。
- **真机只读门控（0 Token，扭矩关闭）**：
  - `./robot eval deepseek --engine dsh --check`：通过（`top`/`wrist` 640×480 rotation 180、`perception auto(local-opencv)`、`B 臂状态 idle 扭矩 False`）。
  - 真实 `dsh` + 假模型服务端 + 真实 Broker/相机：B 组 `capabilities`/`find`/`segment`/`things`/`measure 20`/`to-world`/`to-pixel`/`goto --dry-run` 全部 `ok=true`；A 组 9 项越权命令全被拒且 Broker 执行数为 0。注：当前场景下本地颜色检测 `find "blue cube"` 命中浅蓝臂支架（`box_px≈[144,236,43,11]`）而非蓝块，属于既有感知现象，未改动。
- **真实 API（`deepseek-flash` via `dsh` 中继）**：
  - `./robot eval deepseek --engine dsh --smoke dsh`：`Red circle`，4 步，6296 Token（`missing_usage=0`）。
  - 真实双视只读连续读图（`local_artifacts/tmp/dsh-acceptance/image-probe-20261220-184506`）：严格按 `state → look top (89899) → read_image → look wrist (39705) → read_image → look top (90047) → read_image` 完成，8 步 28001 Token（`4101+732+23168=28001`），`usage_complete=true`，模型准确描述底座、白盒、蓝块与夹爪。
- **真机租约与动作验收（`arm_02`，空爪）**：
  - 验收目录：`local_artifacts/tmp/dsh-acceptance/arm-acceptance-20261220-184639`。旧 episode token 被拒；`dsh` 依次执行 `state → goto --dry-run (reachable) → step z 10 (实际 +6.90 mm，残差 3.12 mm，settled) → state → look top/wrist + read_image → gripper --open (366→720, load -46) → gripper --close (720→362, load +46) → pause (motion=paused) → home (motion=reached, z=76.74) → state`。14 步 117337 Token（`13206+3267+100864=117337`），`usage_complete=true`，耗时 40.67s，电压 4.7–4.9 V，负载峰值 318，温度 14–16 °C，6 关节 `status=0`。
  - **跨 300 s TTL 续租实测**：同一 `run=b08d9864`、`lease=3`、`ttl=300s`，持续 360.2s（每 60s 采样 6 次 `remaining_s=285.0–285.5s`），电压 4.8 V，峰值负载 270，温度 17→20 °C，归还后 `holder=None`、`torque=True`、`enabled=True`。
- **待操作者执行的六局配对预实验**：
  - 当次记录结束时 `arm_02` 为 `torque=True`、`enabled=True`、`holder=None`（如暂不立即开跑，请先托稳机械臂并在服务终端按 `x` 释放扭矩）。
  - 正式运行命令：
    - `./robot eval deepseek --engine dsh --suite blue-cube-pilot --live`
    - 恢复：`./robot eval deepseek --engine dsh --live --resume outputs/eval/BATCH_ID`
  - **尚未执行**：六局 A/B 配对真机实测（需操作者在 GUI 点击三个起点、摆块、确认回位与判分 S/F/I）。

## 预期命令（已实现）

```sh
./robot eval deepseek --engine dsh --check
./robot eval deepseek --engine dsh --suite blue-cube-pilot --live
./robot eval deepseek --engine dsh --live --resume outputs/eval/BATCH_ID
```

## 验收记录模板

每项写明时间、分支和改动、命令、实际输出摘要、证据位置、结论与阻塞。按软件、模拟、真实 API、真机分开。分别列本地、PR、合并后推送检查。敏感日志、视频、模型、工作台标定与本机配置留在忽略目录。全量回归使用 `uv run --locked python -m unittest discover -s tests -q` 和 `uv run --locked python scripts/check_repository.py`。
