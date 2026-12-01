# 当前集成基线与验收证据

2026-11-28 的 develop 基线。未来交付顺序在 [Robot Use Agent 路线图](development_workstreams.md)，本页按实际证据记录可复用能力。

| 能力 | 软件 | 模拟 | GPU | 真机 |
|---|---|---|---|---|
| SCS215、LeRobot 0.7.0 | 插件发现、Robot 工厂、标定与反馈守卫 | 标准标定、遥操、RGB 录制与异常释放 | — | 六轴只读、当前姿态保持与释放、小幅指令与无相机录制。肘部单向受阻、小幅回程偏慢，见[控制迁移](reports/2026-11-28-lerobot-v070-control-migration.md) |
| 上位机手动与 FK/IK | 关节控制、XYZ、路径预检、反馈与停止回归 | 模拟页面与控制 | — | 历史上位机关节与终端键盘有动作记录。合并版 GUI 末端轴向、位移和停止复验待做，见[手动控制指南](experiments/scs215_desk.md) |
| 上位机 Agent 与 ArUco | 工具循环、会话、取消，dry-run 与真机路径分开 | ArUco 工具演练、视觉执行和共享帧回归 | — | 2026-10-25 的上位机语音与 ArUco ID 0 回中有端到端记录。0.7.0 合并版 RGB、Agent 视觉与浏览器权限待复验，见[历史真机报告](reports/2026-10-25-web-hardware-agent.md) |
| 学习策略与录制 | 动作契约、门禁、导出；LeRobot 0.7.0 用模拟数据 CPU 短 ACT 训练并严格重载 | 模拟 RGB 数据可被 0.7.0 训练环境读取 | 0.7.0 的 ACT 短训与重载有 MPS 记录，NVIDIA/CUDA 待验 | 当前 0.7.0 无相机录制已运行，真实同步 RGB、对应权重与自主 rollout 待验，见[训练迁移](reports/2026-11-28-lerobot-v070-training-verification.md) |
| 通用操作技能与双臂 | [目标契约](robot_use_agent_contract.md) | 待做 | 待按策略验证 | 抓放、绘制、双臂接力/直接交接待验 |

真实聊天与工具回传、按回合云语音分别有[视觉工具报告](reports/2026-10-24-agent-visual-tools.md)和[云语音报告](reports/2026-10-24-cloud-speech.md)。完整任务、持续语音双工、通用视觉、避碰、全行程与负载分别需要对应的验收。
