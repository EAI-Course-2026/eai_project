# Harness Prompts

参照 `Fast-RUA/harness/prompts/` 的 6 段分层结构组织提示词，`prompts.py` 直接从本目录加载并拼接实时生成的 `03_api`（由 `RobotProxy` 类签名渲染）与 `EmbodimentCard`。

## 目录结构

| 目录 | 职责 |
|---|---|
| `so101/` | SO-101 B 臂真机/演练的 6 段提示词（`01_rules`、`02_world`、`04_seeing.<profile>`、`05_acting.<profile>`、`06_checking`） |
| `libero/` | LIBERO-Object 仿真的 6 段提示词（与 `so101/` 同结构，供 AutoDL 消融实验使用） |
| `tasks/` | 面向具体任务的客观先验（`blue_cube_pnp.md`）与可直接粘贴给外部 Coding Agent（如 DeepSeek Harness.app）的 `./robot` CLI A/B 对照提示词 |

## 公平性原则

- 同一实验的 `minimal` / `geo` / `rua` 组别共用完全相同的 `01_rules.md`、`02_world.md`、`06_checking.md` 与任务说明，仅 `03_api`、`04_seeing.<profile>.md` 与 `05_acting.<profile>.md` 随暴露的工具集变化。
- 不在任务说明中硬编码逐行抓取脚本或固定坐标。
