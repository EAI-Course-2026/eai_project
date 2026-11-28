# Robot Use Agent 技能与执行契约

本文定义[路线图](development_workstreams.md)的目标接口。现有工具、HTTP 路由与启动参数查[开发交接](agent_handoff.md)。

```mermaid
flowchart TD
    UI[上位机文字与按回合语音] --> Web[现有上位机后端]
    Web --> Agent[默认 AgentSession]
    Web --> RUA[可选 RUA 编排]
    RUA <--> Adapter[RUA 环境适配器]
    Adapter <--> Tasks[应用层任务服务与路由]
    Agent --> Tasks
    Web -->|本地停止与接管| Runtime
    Tasks --> Skill[技能会话与阶段状态]
    Skill --> Runtime[设备侧观测与运动执行]
    Runtime --> Robot[机械臂与相机]
    Robot --> Runtime
    Runtime --> Verify[任务结果验证]
    Verify --> Tasks
    Tasks --> Web
    Tasks --> Episode[Episode 记录]
    Skill <--> Compute[本机或远端推理]
```

## API 边界与源码归属

| 对象 | 输入和输出 | 实施位置 |
|---|---|---|
| Agent | 文本与经过筛选的上下文 → 结构化任务请求、澄清或拒绝 | 复用 `policy/model_io` 和 `policy/agents`。应用装配任务工具和提示 |
| Skill | 已绑定场景的任务 → 可查询、可取消的会话及验证结果 | `applications/agent` 装配任务服务，先做抓放。OpenAI function tool 用现有 ToolRegistry 和 JSON Schema 接入 |
| Policy / 策略适配器 | 当前观测与任务约束 → 结构化目标、动作块或程序 | VLA 复用 `policy/inference`。LLM 和 CaP 的输出适配靠应用维护；厂商协议仍归 `model_io` |
| Controller | 允许的目标与反馈 → 本地执行和反馈结果 | `control` 的规划、IK 与伺服。策略动作块沿用 `policy/execution` 的时序与安全校验 |
| Driver / 设备 owner | 已校验动作和设备配置 → 发送结果、设备观测 | 一个串口持有一个 owner。上位机先从 `ArmDeskService` 的单线程调度集成；复用 SCS215 插件与共享标定 |

首版部署沿用上位机进程，控制循环在设备侧独占线程运行。远端 VLA 或视觉服务只接收当次有限观测并返回推理结果。仅在部署需要时将设备 owner 抽成单独进程，保持唯一写入入口。headless CLI 独立运行时先断开上位机对该设备的占用。媒体和推理端点由操作者配置，模型只获取部署允许的观测。

## RUA 接入

现有 AgentSession 作为默认实现和对照。RUA 通过可选的环境适配器读取带时间和标定的观测、提交任务、接收执行回执。首版用模拟场景验证接口。RUA 的任务停止转给本地任务服务，操作者的停止与人工接管仍走设备侧独立路径。

正式适配关注 `task_id`、`snapshot_id`、是否执行、确认停止和是否需人工恢复。RUA 的队列取消对应尚未调度的工作，已运行的任务由本地执行器中断并回报。保持上位机、SCS215 插件与本地设备执行层；RUA runtime 采用隔离环境。RUA Body 的接入可在需要更换设备托管方式时另行验证。参见 [RUA 架构](https://github.com/Open-RUA/uni-robot-agent/blob/main/docs/architecture.md)和[真机移植指南](https://github.com/Open-RUA/uni-robot-agent/tree/main/uni_robot_agent/integrations/arx_one#adapting-to-another-robot)。

## 技能发现与路由

技能是任务能力，例如 `pick_and_place`、`draw_path`、`handover`。同一个技能可以有多个带版本的实现。注册描述至少包含任务/实现 ID、输入 schema、所需机械臂和相机、观测有效期、适用场景、标定和工件条件、执行模式、验证器与停止策略。首版可用代码注册，策略工件复用已有 manifest。

| 实现 | 原生输出 | 首次接入范围 |
|---|---|---|
| 几何与视觉伺服 | 几何航点与图像误差修正 | 固定工位用已测航点，IBVS 用在局部对准；物体位置变化后增加定位与闭环 |
| LLM/VLM 结构化动作 | 一次有界命名姿态或相对末端目标 | 先演练目标及拒绝路径；可评估附件中的 Astra 候选或其他提供方，通过本地校验后再考虑实物 |
| ACT / SmolVLA | 按策略契约生成的绝对校准百分比动作块 | 独立推理与控制端门禁，任务适配后注册抓放实现。ACT 作为任务专用模仿基线，SmolVLA 单独验证语言与视觉输入 |
| Code-as-Policy（CaP） | 带类型的有限任务程序或绘图航点 | 由受控解释器逐步执行白名单原语。先支持顺序，再按验证需求加有界分支和重试 |

先根据任务类型、运行模式、能力声明、实物验收范围、标定和工件匹配做确定性路由。P0 默认几何抓放，匹配当前工位和权重的学习实现显式选择用于对照。歧义先澄清。技能运行中若丢失观测、反馈或推理连接，将原因交给任务服务处理；更换实现前须停止、核对物体/夹爪/臂状态并重新取得执行权。

CaP 程序先完整校验原语、类型、资源、帧和最大执行预算。重试仅能从已验证的可恢复检查点开始，取消和状态不明时进入人工介入。解释器只提供受控的任务原语，程序数据无 Python、shell、文件系统或网络执行权限。复用的程序固定版本并附回放、实测适用范围和 Episode 引用。

## 请求、状态与取消

- `start_task` 接受技能、具体对象/容器引用与可选实现偏好。服务端绑定会话、generation、去重键和本机 deadline。上下文含 `scene_id`、标定版本、观测与模式。返回 `task_id` 或结构化拒绝原因。对象引用绑定会话、观测与失效时间。
- `get_task_status` 返回 task、阶段、最近事件序号、失败码、验证证据、运动状态和 Episode 引用。会话只查询其可访问任务。轮询支持重复读取。
- `cancel_task` 幂等，提交本地停止请求并使当前代次待发送动作失效。全局停止按钮沿应用停止通道工作。浏览器和模型供应商之外由设备 owner 处理写前取消与看门狗。
- 任务阶段为 `accepted → preparing → running → verifying`，随后进入 `succeeded / failed / cancelled / needs_intervention`。状态转换有序，任一非终态可收到停止。模型回合结束和物理任务终态各自记录。
- 停止请求回执、控制端停止发命令、反馈确认保持、扭矩释放各有状态。确认停止并完成设备状态对账后才归还写入权。无法确认时进入 `needs_intervention`，阻止后续写入，界面给出本地处理状态。停止完成只能用于判定停止，任务成功由验证器记录。
- 进程重启后通过新鲜状态和授权重新开始。已发动作但无反馈时保留部分记录，旧动作队列失效。后续任务获得新 ID 和新租期。

M0 演练的一次查询可以返回如下数据。页面以同一个 `task_id` 串联状态、取消和 Episode。

```json
{
  "task_id": "task-001",
  "skill": "pick_and_place",
  "implementation": "scripted",
  "mode": "dry_run",
  "phase": "succeeded",
  "event_sequence": 12,
  "motion_state": "idle",
  "hardware_sent": false,
  "verification": {"status": "verified", "source": "fixture"},
  "episode_id": "episode-001"
}
```

启动拒绝应给出可处理的原因，例如 `resource_busy`、`stale_observation`、`ambiguous_target` 或 `capability_unavailable`。运行中错误保留已发动作和最后有效反馈。界面根据模式显示「演练通过」或「现场验证通过」。

## 观测、执行权与动作

统一的是任务状态、资源和执行检查。各适配器保留原生输出，以显式边界转成设备 owner 接受的目标。每条输入带关节顺序、单位/绝对或相对语义、来源、帧和时间。现有网页关节目标使用 `0..1`，LeRobot 手臂和夹爪分别使用 `-100..100` 和 `0..100`；FK/IK 参数和 raw ticks 按已有映射转换。单位、符号或标定摘要不匹配时拒绝。参数查[当前架构](architecture.md)。

1. **观测**。记录角色化相机 ID、硬件/单调时间、图像方向、帧编号、同窗编码器反馈与标定摘要。用本机采集时钟检查年龄与跨源偏差。位姿使用明确方向的变换，例如 `T_base_table` 把桌面坐标变换到基座。遮挡、姿态未知和复位后旧帧触发失效。
2. **资源**。每个臂只接受一个活动写入租期，手动控制也申请。双臂任务一次性申请两个租期，失败则无占用。相机由单一采集 owner 发布新鲜帧供共享读取。子技能在父任务的资源与期限内执行。
3. **写前检查**。核对本机显式授权、租期代次、取消、反馈、扭矩与报警、工作区和目标约束。按实际执行路径检查步长、速度、频率和跟踪误差。用路径预检和现场已测净空限制场景；平台的位置 IK 与关节限位自身无法推导避碰。
4. **控制与恢复**。各实现通过本地 owner 写设备。过期动作、迟到响应、失联与控制超时使队列失效。停稳、保持/释放策略按现有设备行为和现场证据定义，软件停止路径不得依赖云端；物理急停能力需单独验证。
